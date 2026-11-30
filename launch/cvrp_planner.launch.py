"""Edit, plan and split a mission using a private output directory for each launch."""

import os
from pathlib import Path
from tempfile import mkdtemp

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def after_success(node, next_node):
    def handle(event, context):
        if event.returncode == 0:
            return [next_node]
        return [EmitEvent(event=Shutdown(reason=f'任务中止，退出码 {event.returncode}'))]

    return RegisterEventHandler(OnProcessExit(target_action=node, on_exit=handle))


def generate_launch_description():
    base = Path(os.environ.get('ROS_HOME', Path.home() / '.ros')) / 'cvrp_planner'
    base.mkdir(parents=True, exist_ok=True)
    directory = mkdtemp(prefix='mission-', dir=base)
    handoff = str(Path(directory) / 'mission.yaml')
    default = str(Path(get_package_share_directory('cvrp_planner')) / 'params' / 'params.yaml')
    editor = Node(
        package='cvrp_planner',
        executable='params_generator',
        name='params_generator',
        output='screen',
        parameters=[{'output_dir': directory}],
        arguments=['--config', LaunchConfiguration('planner_params'), '--port',
                   LaunchConfiguration('web_port'), '--handoff', handoff],
    )
    # Pass the not-yet-created file directly. The launch frontend evaluates it only on execution.
    planner = Node(
        package='cvrp_planner',
        executable='cvrp_node',
        output='screen',
        arguments=['--ros-args', '--params-file', handoff],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )
    split = Node(
        package='cvrp_planner',
        executable='xml_splitter',
        output='screen',
        parameters=[{'output_dir': directory}],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument('web_port', default_value='8765'),
            DeclareLaunchArgument('planner_params', default_value=default),
            LogInfo(msg=f'本次规划输出目录 {directory}'),
            after_success(editor, planner),
            after_success(planner, split),
            editor,
        ]
    )
