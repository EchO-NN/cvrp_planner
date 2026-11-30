"""Own the Isaac process and its scene files for a local workbench."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sysconfig
from tempfile import mkdtemp
import threading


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
    raise ValueError('找不到 Isaac 场景脚本，请重新安装项目')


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

    def start(self, scene, draft):
        with self.lock:
            if self.process and self.process.poll() is None:
                raise ValueError('已有仿真在运行，请先结束当前场景')
            scripts = isaac_scripts()
            configured = os.environ.get('ISAAC_SIM_ROOT')
            roots = [Path(configured)] if configured else [
                Path.home() / 'isaacsim/_build/linux-x86_64/release',
                Path.home() / 'isaac-sim-standalone-5.1.0-linux-x86_64',
            ]
            if not any(os.access(root / 'python.sh', os.X_OK) for root in roots):
                raise ValueError('未找到 Isaac Sim，请在启动工作台时设置 ISAAC_SIM_ROOT')
            base = Path(os.environ.get('ROS_HOME', Path.home() / '.ros')) / 'cvrp_planner/scenes'
            base.mkdir(parents=True, exist_ok=True)
            self.directory = Path(mkdtemp(prefix='scene-', dir=base))
            self.process = None
            self.stopped = False
            self.draft = draft
            self.robot_names = [r['name'] for r in scene['robots']]
            self.task_count = len(scene['tasks'])
            (self.directory / 'scene.json').write_text(json.dumps(scene, allow_nan=False))
            self.control = {'play': False, 'view': None}
            self._control_file()
            try:
                with (self.directory / 'isaac.log').open('w') as log:
                    self.process = subprocess.Popen(
                        ['bash', str(scripts / 'run_isaac.sh'),
                         str(scripts / 'run_map_simulation.py'), str(self.directory)],
                        stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                    )
            except OSError as exc:
                raise ValueError(f'无法启动 Isaac Sim：{exc}') from exc
            return self.status()

    def status(self):
        with self.lock:
            if self.directory is None:
                return {'phase': 'idle'}
            path = self.directory / 'state.json'
            state = json.loads(path.read_text()) if path.exists() else {
                'phase': 'building', 'message': '正在启动 Isaac Sim 和渲染器',
            }
            active = self.process is not None and self.process.poll() is None
            if self.stopped:
                state['phase'] = 'stopped'
            elif not active and state['phase'] not in ('completed', 'failed'):
                state.update(phase='failed', message='Isaac 进程已退出，请查看仿真日志')
            return dict(state, run=self.directory.name, names=self.robot_names,
                        tasks=self.task_count, view=self.control['view'],
                        stage=(self.directory / 'warehouse.usd').exists(),
                        active=active)

    def command(self, data):
        with self.lock:
            if not isinstance(data, dict) or not self.directory or (
                data.get('run') != self.directory.name
            ):
                raise ValueError('此仿真已结束或已被替换')
            cmd = data.get('command')
            if cmd == 'stop':
                self.stop()
            else:
                if self.status()['phase'] not in ('paused', 'running'):
                    raise ValueError('当前仿真状态无法执行该操作')
                if cmd == 'view':
                    view = data.get('view')
                    if view not in (None, 'aisle') and (
                        type(view) is not int or not 0 <= view < len(self.robot_names)
                    ):
                        raise ValueError('视角无效')
                    self.control['view'] = view
                elif cmd in ('play', 'pause'):
                    self.control['play'] = cmd == 'play'
                else:
                    raise ValueError('未知的仿真操作')
                self._control_file()
            return self.status()

    def file(self, run, name):
        with self.lock:
            if (not self.directory or self.directory.name != run
                    or name not in ('frame.jpg', 'warehouse.usd', 'isaac.log')):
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
