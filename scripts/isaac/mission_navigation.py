"""Connect the running Isaac scene to its own Nav2 planner server."""

import json
import os
from pathlib import Path
import select
import shutil
import subprocess
import sys

from mission_language import msg


class Navigation:

    def __init__(self, directory):
        self.directory = directory
        self.process = None

    def __enter__(self):
        env = os.environ.copy()
        for key in ('LD_LIBRARY_PATH', 'LD_PRELOAD', 'PYTHONPATH', 'PYTHONHOME',
                    'AMENT_PREFIX_PATH'):
            env.pop(key, None)
        worker = Path(__file__).with_name('nav2_worker.py').resolve()
        setup = Path('/opt/ros/humble/setup.bash')
        launch = f'source {setup} && exec /usr/bin/python3 -u'
        if setup.is_file() and Path('/opt/ros/humble/lib/nav2_planner/planner_server').is_file():
            command = ['bash', '-c', launch + ' "$@"', 'nav2', str(worker), str(self.directory)]
        elif shutil.which('docker'):
            image = env.get('CVRP_NAV2_IMAGE', 'isaac_ros_dev-x86_64:latest')
            command = ['docker', 'run', '--pull=never', '--rm', '--init', '-i', '--network=none',
                       '--user', f'{os.getuid()}:{os.getgid()}', '-e', 'HOME=/tmp',
                       '-e', 'ROS_LOCALHOST_ONLY=1', '-e', 'CVRP_LANGUAGE',
                       '-v', f'{self.directory}:/scene:ro',
                       '-v', f'{worker}:/nav2_worker.py:ro',
                       '-v', f"{worker.with_name('mission_language.py')}:/mission_language.py:ro",
                       '--entrypoint', '/bin/bash', image,
                       '-c', launch + ' /nav2_worker.py /scene']
        else:
            raise RuntimeError(msg(
                'Install Nav2 for ROS 2 Humble or set CVRP_NAV2_IMAGE to a local '
                'Nav2 container image.'))
        env['ROS_LOCALHOST_ONLY'] = '1'
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, env=env)
        try:
            ready = self.read(75)
            if not ready.get('ready'):
                raise RuntimeError(msg('Nav2 initialization failed.'))
            print('Nav2:', ready['planner'], ready['namespace'], file=sys.stderr, flush=True)
        except BaseException:
            self.close()
            raise
        return self

    def read(self, timeout):
        if not select.select([self.process.stdout], [], [], timeout)[0]:
            raise RuntimeError(msg('Nav2 timed out. See the run log.'))
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError(msg(
                'The Nav2 planner exited. Check the ROS installation or container '
                'image and the run log.'))
        reply = json.loads(line)
        if 'error' in reply:
            raise RuntimeError(reply['error'])
        return reply

    def paths(self, requests):
        self.process.stdin.write(json.dumps(requests).encode() + b'\n')
        self.process.stdin.flush()
        return self.read(30 + 5 * len(requests))['paths']

    def close(self):
        if self.process:
            try:
                self.process.stdin.close()
            except BrokenPipeError:
                pass
            try:
                self.process.wait(timeout=6)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()

    def __exit__(self, *_):
        self.close()


if __name__ == '__main__':
    try:
        requests = json.load(sys.stdin)
        with Navigation(Path(sys.argv[1])) as planner:
            print(json.dumps(planner.paths(requests)))
    except (OSError, RuntimeError) as exc:
        sys.exit(str(exc))
