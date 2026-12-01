"""Serve genuine Nav2 ComputePathToPose results for an isolated warehouse mission."""

import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid

from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import ChangeState
from mission_language import msg
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import Path as RosPath
import rclpy
from rclpy.action import ActionClient
import yaml


def resolve(node, future, seconds=25):
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    if not future.done():
        raise RuntimeError(msg('Nav2 response timed out.'))
    return future.result()


def activate(node, name):
    client = node.create_client(ChangeState, name + '/change_state')
    if not client.wait_for_service(timeout_sec=30):
        raise RuntimeError(name + msg(' did not start.'))
    for transition in (1, 3):  # configure, activate
        request = ChangeState.Request()
        request.transition.id = transition
        if not resolve(node, client.call_async(request)).success:
            raise RuntimeError(name + msg(' failed to change lifecycle state.'))


def pose(xy):
    value = PoseStamped()
    value.header.frame_id = 'map'
    value.pose.position.x, value.pose.position.y = map(float, xy)
    value.pose.orientation.w = 1.0
    return value


def publish(obj):
    print(json.dumps(obj, ensure_ascii=False, separators=(',', ':')), flush=True)


def main():
    directory = Path(sys.argv[1])
    # Unique namespace also isolates concurrent missions on a native ROS installation.
    ns = 'cvrp_' + uuid.uuid4().hex[:12]
    base = yaml.safe_load((directory / 'nav2.yaml').read_text())
    planner = base['planner_server']['ros__parameters']
    costmap = base['global_costmap']['global_costmap']['ros__parameters']
    planner['use_sim_time'] = costmap['use_sim_time'] = False
    planner['GridBased'].update(tolerance=0.12, allow_unknown=False)
    costmap['robot_base_frame'] = 'map'  # fixed global costmap; each goal supplies its own start
    costmap['static_layer']['map_topic'] = '/' + ns + '/map'
    config = {ns: {
        'map_server': {'ros__parameters': {'yaml_filename': str(directory/'nav-map.yaml')}},
        'planner_server': base['planner_server'], 'global_costmap': base['global_costmap'],
    }}
    processes = []
    rclpy.init()
    node = rclpy.create_node('mission_paths', namespace=ns)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    try:
        with tempfile.TemporaryDirectory() as temp:
            params = Path(temp)/'params.yaml'
            params.write_text(yaml.safe_dump(config))
            servers = [('nav2_map_server', 'map_server'), ('nav2_planner', 'planner_server')]
            for package, name in servers:
                from ament_index_python.packages import get_package_prefix
                binary = Path(get_package_prefix(package))/'lib'/package/name
                processes.append(subprocess.Popen([
                    str(binary), '--ros-args', '-r', '__ns:=/' + ns,
                    '--params-file', str(params), '--log-level', 'warn',
                ], stdout=sys.stderr, stdin=subprocess.DEVNULL))
                activate(node, name)
            client = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
            if not client.wait_for_server(timeout_sec=10):
                raise RuntimeError(msg('The Nav2 planning action is unavailable.'))
            getter = node.create_client(GetCostmap, 'global_costmap/get_costmap')
            if not getter.wait_for_service(timeout_sec=10):
                raise RuntimeError(msg('The global costmap service is unavailable.'))
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                grid = resolve(node, getter.call_async(GetCostmap.Request())).map
                if grid.metadata.size_x and 0 in grid.data:
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError(msg('Nav2 did not receive a traversable warehouse costmap.'))
            publishers = {}
            publish({'ready': True, 'planner': planner['GridBased']['plugin'], 'namespace': ns})
            for line in sys.stdin:
                paths = {}
                for robot, start, target in json.loads(line):
                    goal = ComputePathToPose.Goal()
                    goal.start, goal.goal = pose(start), pose(target)
                    goal.use_start, goal.planner_id = True, 'GridBased'
                    handle = resolve(node, client.send_goal_async(goal))
                    if not handle.accepted:
                        raise RuntimeError(robot + msg(' had its Nav2 planning request rejected.'))
                    response = resolve(node, handle.get_result_async())
                    path = response.result.path
                    if response.status != 4 or not path.poses or path.header.frame_id != 'map':
                        detail = msg(' has no Nav2 path. Adjust the task position.')
                        raise RuntimeError(robot + detail)
                    if robot not in publishers:
                        publishers[robot] = node.create_publisher(RosPath, robot + '/plan', 1)
                    publishers[robot].publish(path)
                    paths[robot] = [[round(p.pose.position.x, 4), round(p.pose.position.y, 4)]
                                    for p in path.poses]
                publish({'paths': paths})
    except Exception as exc:
        publish({'error': str(exc)})
        raise
    finally:
        for process in reversed(processes):
            process.terminate()
        for process in processes:
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
