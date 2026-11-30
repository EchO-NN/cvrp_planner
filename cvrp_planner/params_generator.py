"""ROS executable for editing a mission in the browser."""

import argparse
from pathlib import Path
import sys
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from .config import DEFAULT_PARAMS, output_dir, read_params, ros_params, Scenario
from .poses import FleetPoses
from .web import serve, Workspace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=DEFAULT_PARAMS)
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--handoff', type=Path)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Node('params_generator')
    try:
        params = ros_params(node, read_params(args.config))
        scenario = Scenario(params)
        handoff = args.handoff or output_dir(params) / 'mission.yaml'
        fleet = FleetPoses(node, scenario, editing=True)
        workspace = Workspace(scenario, handoff, fleet, bool(args.handoff))

        def spin():
            try:
                rclpy.spin(node)
            except ExternalShutdownException:
                pass

        thread = threading.Thread(target=spin, daemon=True)
        thread.start()
        try:
            serve(workspace, args.port)
        finally:
            rclpy.try_shutdown()
            thread.join()
        return 0 if workspace.submitted else 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
