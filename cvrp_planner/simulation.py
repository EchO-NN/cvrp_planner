"""Own the Isaac process and its scene files for a local workbench."""

import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import sysconfig
from tempfile import mkdtemp, TemporaryDirectory
import threading

from .language import language, msg


def isaac_scripts():
    roots = [Path(__file__).resolve().parents[1] / 'scripts' / 'isaac',
             Path(sysconfig.get_path('data')) / 'share/cvrp_planner/isaac']
    try:
        from ament_index_python.packages import get_package_share_directory
        roots.append(Path(get_package_share_directory('cvrp_planner')) / 'isaac')
    except (ImportError, LookupError):
        pass
    for root in roots:
        if (root / 'run_map_simulation.py').is_file():
            return root
    raise ValueError(msg('Isaac scene scripts are missing. Reinstall the project.'))


def write_nav_map(directory, nav_map):
    raster, metadata = nav_map
    (directory / 'nav-map.pgm').write_bytes(raster)
    (directory / 'nav-map.yaml').write_text(json.dumps(metadata))
    params = Path(__file__).parent / 'params/nav2_isaac_params.yaml'
    shutil.copyfile(params, directory / 'nav2.yaml')


def static_nav_paths(robots, routes, nav_map):
    requests = []
    legs = []
    for robot, route in zip(robots, routes):
        start = robot['position']
        keys = []
        for stop in route['stops']:
            key = f"{robot['name']}/T{stop['task']}"
            requests.append((key, start, stop['target']))
            keys.append(key)
            start = stop['target']
        legs.append(keys)
    with TemporaryDirectory(prefix='cvrp-static-') as temp:
        write_nav_map(Path(temp), nav_map)
        response = subprocess.run(
            [sys.executable, str(isaac_scripts() / 'mission_navigation.py'), temp],
            input=json.dumps(requests), capture_output=True, text=True,
            env=dict(os.environ, CVRP_LANGUAGE=language.get()))
    if response.returncode:
        lines = response.stderr.strip().splitlines()
        detail = lines[-1] if lines else msg('The planner did not start.')
        raise ValueError(msg('Could not generate static Nav2 paths. ') + detail)
    paths = json.loads(response.stdout)
    return [[paths[key] for key in route] for route in legs]


class Simulation:

    def __init__(self):
        self.lock = threading.RLock()
        self.process = self.directory = None
        self.control = {}
        self.robot_names = []
        self.draft = None
        self.task_count = 0
        self.stopped = False

    def _control_file(self):
        path = self.directory / 'control.tmp'
        path.write_text(json.dumps(self.control))
        path.replace(self.directory / 'control.json')

    def start(self, scene, draft, map_png, nav_map):
        with self.lock:
            if self.process and self.process.poll() is None:
                raise ValueError(msg('End the current simulation before starting another.'))
            scripts = isaac_scripts()
            configured = os.environ.get('ISAAC_SIM_ROOT')
            roots = [Path(configured)] if configured else [
                Path.home() / 'isaacsim/_build/linux-x86_64/release',
                Path.home() / 'isaac-sim-standalone-5.1.0-linux-x86_64',
            ]
            if not any(os.access(root / 'python.sh', os.X_OK) for root in roots):
                raise ValueError(msg(
                    'Set ISAAC_SIM_ROOT to the Isaac Sim installation before '
                    'starting the workbench.'))
            if scene['tasks'] and not shutil.which('ffmpeg'):
                raise ValueError(msg('Recording requires FFmpeg with the libx264 encoder.'))
            base = Path(os.environ.get('ROS_HOME', Path.home() / '.ros')) / 'cvrp_planner/scenes'
            base.mkdir(parents=True, exist_ok=True)
            self.directory = Path(mkdtemp(prefix='scene-', dir=base))
            self.process = None
            self.stopped = False
            self.draft = draft
            self.robot_names = [r['name'] for r in scene['robots']]
            self.task_count = len(scene['tasks'])
            (self.directory / 'scene.json').write_text(json.dumps(scene, allow_nan=False))
            (self.directory / 'map.png').write_bytes(map_png)
            if scene['tasks']:
                write_nav_map(self.directory, nav_map)
            has_tasks = bool(scene['tasks'])
            self.control = {'play': has_tasks, 'view': 'map' if has_tasks else None}
            self._control_file()
            try:
                with (self.directory / 'isaac.log').open('w') as log:
                    self.process = subprocess.Popen(
                        ['bash', str(scripts / 'run_isaac.sh'),
                         str(scripts / 'run_map_simulation.py'), str(self.directory)],
                        stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                    )
            except OSError as exc:
                raise ValueError(msg('Could not start Isaac Sim. {exc}', exc=exc)) from exc
            return self.status()

    def status(self):
        with self.lock:
            if self.directory is None:
                return {'phase': 'idle'}
            path = self.directory / 'state.json'
            state = json.loads(path.read_text()) if path.exists() else {
                'phase': 'building', 'message': msg('Starting Isaac Sim and its renderer'),
            }
            active = self.process is not None and self.process.poll() is None
            if self.stopped:
                state['phase'] = 'stopped'
            elif not active and state['phase'] not in ('completed', 'stopped', 'failed'):
                state.update(phase='failed', message=msg('Isaac Sim exited. See the run log.'))
            elif self.control.get('stop') and state['phase'] in ('running', 'paused'):
                state['phase'] = 'encoding'
            return dict(state, run=self.directory.name, names=self.robot_names,
                        tasks=self.task_count, view=self.control['view'],
                        stage=(self.directory / 'warehouse.usd').exists(),
                        active=active)

    def command(self, data):
        with self.lock:
            if not isinstance(data, dict) or not self.directory or (
                data.get('run') != self.directory.name
            ):
                raise ValueError(msg('This simulation has ended or been replaced.'))
            cmd = data.get('command')
            if cmd == 'stop':
                if self.status()['phase'] == 'building' or not self.task_count:
                    self.stop()
                elif self.status()['phase'] in ('running', 'paused'):
                    self.control['stop'] = True
                    self._control_file()
            else:
                if self.status()['phase'] not in ('paused', 'running'):
                    raise ValueError(msg(
                        'This control is unavailable in the current simulation state.'))
                if cmd == 'view':
                    view = data.get('view')
                    if view not in (None, 'aisle', 'map') and (
                        type(view) is not int or not 0 <= view < len(self.robot_names)
                    ):
                        raise ValueError(msg('Invalid camera'))
                    self.control['view'] = view
                elif cmd in ('play', 'pause'):
                    self.control['play'] = cmd == 'play'
                else:
                    raise ValueError(msg('Unknown simulation command'))
                self._control_file()
            return self.status()

    def file(self, run, name):
        with self.lock:
            if re.fullmatch(r'scene-[a-zA-Z0-9_-]+', run) and re.fullmatch(
                r'(?:overview|map|robot-[1-9][0-9]?)\.mp4', name
            ):
                home = Path(os.environ.get('ROS_HOME', Path.home() / '.ros'))
                base = home / 'cvrp_planner/scenes'
                path = base / run / name
                if path.is_file() and path.resolve() == base.resolve() / run / name:
                    return path
                return None
            if (not self.directory or self.directory.name != run
                    or name not in ('frame.jpg', 'live-map.jpg', 'warehouse.usd', 'isaac.log')):
                return None
            path = self.directory / name
            return path if path.is_file() else None

    def stop(self):
        with self.lock:
            if self.process and self.process.poll() is None:
                self.stopped = True
                try:
                    os.killpg(self.process.pid, signal.SIGTERM)
                    self.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait()
                except ProcessLookupError:
                    self.process.wait()
