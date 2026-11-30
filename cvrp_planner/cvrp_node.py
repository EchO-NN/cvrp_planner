"""ROS 2 planning, solution publication and Nav2 waypoint dispatch."""

from collections import deque
from functools import partial
import json
import time
import xml.dom.minidom
from xml.etree.ElementTree import Element, SubElement, tostring

from action_msgs.msg import GoalStatus
import cv2
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String

from .config import output_dir, ros_params, Scenario
from .planner import plan
from .poses import FleetPoses

try:
    from nav2_msgs.action import FollowWaypoints
except ImportError:
    FollowWaypoints = None


class CVRPPlannerNode(Node):

    def __init__(self):
        super().__init__('cvrp_planner_node')
        self.params = ros_params(self)
        self.scenario = Scenario(self.params)
        self.fleet = FleetPoses(self, self.scenario)
        self.solution_pub = self.create_publisher(String, '/cvrp_solution', 10)
        self.directory = output_dir(self.params)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.frame_id = self.params['frame_id']
        self.nav2_wait_timeout = self.params['nav2_wait_timeout']
        self.action_clients = {}
        self.remaining_waypoints = {}
        self.dwell_timers = {}
        self.pending_dispatches = set()
        self.failed = False
        self.done = False
        self.started = time.monotonic()
        self.timer = self.create_timer(
            0.2, self.maybe_plan, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def finish(self):
        self.done = True

    def maybe_plan(self):
        starts = list(self.fleet.latest)
        if None in starts:
            if time.monotonic() - self.started < self.params['pose_wait_timeout']:
                return
            starts = [p or fallback for p, fallback in zip(starts, self.scenario.starts)]
            if None in starts:
                raise ValueError('等待机器人位姿超时，缺少可用的备用起点')
            self.get_logger().warn('部分机器人位姿超时，缺失的位姿使用配置起点')
        self.timer.cancel()
        draft = self.scenario.draft
        for robot, start in zip(draft['robots'], starts):
            robot['position'] = start
        result = plan(self.scenario.grid, **draft)
        self.get_logger().info(f'总路线 {result["total"]:.2f} m，最长 {result["longest"]:.2f} m')
        payload = []
        for i, route in enumerate(result['routes']):
            payload.append(
                {
                    'vehicle_id': i,
                    'robot_name': route['robot'],
                    'action_name': self.scenario.actions[i],
                    'waypoints': [
                        dict(stop, index=j) for j, stop in enumerate(route['stops'], 1)
                    ],
                }
            )
        self._write_solution_xml(payload)
        self._publish_solution_summary(payload)
        if self.params['visualize']:
            self.save_preview(result)
        if self.params['auto_dispatch']:
            self._dispatch_to_nav2(payload)
        else:
            self.get_logger().info('auto_dispatch=false，规划结果已保存')
            self.finish()

    def save_preview(self, result):
        image = cv2.cvtColor(self.scenario.grid.free * 235, cv2.COLOR_GRAY2BGR)
        for i, route in enumerate(result['routes']):
            pts = np.array(route['path'], dtype=np.int32)
            color = [(75, 125, 15), (180, 90, 50), (55, 105, 225), (180, 65, 145)][i % 4]
            cv2.polylines(image, [pts], False, color, 2, cv2.LINE_AA)
            cv2.circle(image, tuple(pts[0]), 5, color, -1)
            for stop in route['stops']:
                pixel = tuple(map(int, self.scenario.grid.pixel(stop['target'])))
                cv2.circle(image, pixel, 5, color, 2)
        if not cv2.imwrite(str(self.directory / 'cvrp_strategy_preview.png'), image):
            raise OSError('无法写入路线预览 PNG')

    def _write_solution_xml(self, waypoint_payload):
        root = Element('Maypoints')
        for vehicle in waypoint_payload:
            vehicle_elem = SubElement(
                root,
                'Vehicle',
                {
                    'id': str(vehicle['vehicle_id']),
                    'name': vehicle['robot_name'],
                },
            )
            for waypoint in vehicle['waypoints']:
                maypoint = SubElement(vehicle_elem, 'Maypoint')
                position = self._navigation_point(waypoint)
                SubElement(maypoint, 'Name').text = str(waypoint['index'])
                SubElement(maypoint, 'Pos_x').text = f'{position[0]:.5f}'
                SubElement(maypoint, 'Pos_y').text = f'{position[1]:.5f}'
                SubElement(maypoint, 'Dwell_seconds').text = str(waypoint['dwell_seconds'])
                SubElement(maypoint, 'Pos_z').text = '0'
                SubElement(maypoint, 'Ort_x').text = '0'
                SubElement(maypoint, 'Ort_y').text = '0'
                SubElement(maypoint, 'Ort_z').text = f'{waypoint["quat_z"]:.6f}'
                SubElement(maypoint, 'Ort_w').text = f'{waypoint["quat_w"]:.6f}'

        xml_str = xml.dom.minidom.parseString(tostring(root)).toprettyxml(indent='    ')
        output_path = self.directory / 'cvrp_solution.xml'
        with open(output_path, 'w', encoding='utf-8') as file_obj:
            file_obj.write(xml_str)
        self.get_logger().info(f'结果已保存至 {output_path}')

    def _publish_solution_summary(self, waypoint_payload):
        message = String()
        message.data = json.dumps(waypoint_payload, ensure_ascii=False)
        self.solution_pub.publish(message)

    @staticmethod
    def _navigation_point(waypoint):
        return waypoint['target'] if waypoint['dwell_seconds'] else waypoint['approach']

    def _build_pose_stamped(self, waypoint):
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = self.frame_id
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        x, y = self._navigation_point(waypoint)
        pose_stamped.pose.position.x = float(x)
        pose_stamped.pose.position.y = float(y)
        pose_stamped.pose.position.z = 0.0
        pose_stamped.pose.orientation.x = 0.0
        pose_stamped.pose.orientation.y = 0.0
        pose_stamped.pose.orientation.z = float(waypoint['quat_z'])
        pose_stamped.pose.orientation.w = float(waypoint['quat_w'])
        return pose_stamped

    def _dispatch_to_nav2(self, waypoint_payload):
        if FollowWaypoints is None:
            self.failed = True
            self.get_logger().error('当前环境缺少 nav2_msgs，无法调用 FollowWaypoints')
            self.finish()
            return

        self.pending_dispatches = {v['robot_name'] for v in waypoint_payload if v['waypoints']}

        for vehicle in waypoint_payload:
            robot_name = vehicle['robot_name']
            if not vehicle['waypoints']:
                self.get_logger().info(f'{robot_name} 没有分配到任务点，跳过派发')
                continue

            action_name = vehicle['action_name']
            client = ActionClient(self, FollowWaypoints, action_name)
            self.action_clients[robot_name] = client
            self.get_logger().info(f'等待 {robot_name} 的 Nav2 action: {action_name}')
            if not client.wait_for_server(timeout_sec=self.nav2_wait_timeout):
                self.failed = True
                self.pending_dispatches.discard(robot_name)
                self.get_logger().error(
                    f'{robot_name} 的 action server 不可用: {action_name}。'
                    '如果你要跑闭环，请先启动 cvrp_planner/isaac_multi_nav.launch.py '
                    '或 cvrp_planner/isaac_closed_loop.launch.py',
                )
                continue

            self.remaining_waypoints[robot_name] = deque(vehicle['waypoints'])
            self._send_next_batch(robot_name)

        if not self.pending_dispatches:
            self.get_logger().warn(
                '没有任何机器人成功进入执行阶段。当前通常意味着 Nav2 waypoint_follower '
                '还没有启动，或者 follow_waypoints action 名称与配置不一致。',
            )
            self.finish()

    def _send_next_batch(self, robot_name):
        queue = self.remaining_waypoints[robot_name]
        goal = FollowWaypoints.Goal()
        while queue:
            waypoint = queue.popleft()
            goal.poses.append(self._build_pose_stamped(waypoint))
            if waypoint['dwell_seconds']:
                break
        future = self.action_clients[robot_name].send_goal_async(goal)
        future.add_done_callback(partial(self._handle_goal_response, robot_name, waypoint))

    def _handle_goal_response(self, robot_name, waypoint, future):
        try:
            goal_handle = future.result()
        except Exception as exc:  # pragma: no cover - ROS runtime path
            self.failed = True
            self.get_logger().error(f'{robot_name} 发送 FollowWaypoints 失败: {exc}')
            self.pending_dispatches.discard(robot_name)
            self._shutdown_if_finished()
            return

        if not goal_handle.accepted:
            self.failed = True
            self.get_logger().error(f'{robot_name} 的 FollowWaypoints goal 被拒绝')
            self.pending_dispatches.discard(robot_name)
            self._shutdown_if_finished()
            return

        self.get_logger().info(f'{robot_name} 已接受任务，等待执行完成')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            partial(self._handle_goal_result, robot_name, waypoint=waypoint))

    def _handle_goal_result(self, robot_name, future, *, waypoint):
        try:
            response = future.result()
            missed = list(response.result.missed_waypoints)
            if response.status != GoalStatus.STATUS_SUCCEEDED or missed:
                self.failed = True
                self.get_logger().warn(
                    f'{robot_name} 执行未完成，action 状态 {response.status}，遗漏航点 {missed}'
                )
            elif waypoint['dwell_seconds'] > 0:
                seconds = waypoint['dwell_seconds']
                self.get_logger().info(f'{robot_name} 已到达 T{waypoint["task"]}，停留 {seconds} 秒')
                self.dwell_timers[robot_name] = self.create_timer(
                    seconds, partial(self._end_dwell, robot_name), clock=self.get_clock())
                return
            else:
                self.get_logger().info(f'{robot_name} 已完成全部航点')
        except Exception as exc:  # pragma: no cover - ROS runtime path
            self.failed = True
            self.get_logger().error(f'{robot_name} 获取执行结果失败: {exc}')
        self.pending_dispatches.discard(robot_name)
        self._shutdown_if_finished()

    def _end_dwell(self, robot_name):
        timer = self.dwell_timers.pop(robot_name)
        timer.cancel()
        self.destroy_timer(timer)
        if self.remaining_waypoints[robot_name]:
            self._send_next_batch(robot_name)
        else:
            self.get_logger().info(f'{robot_name} 已完成最后一个任务点的停留')
            self.pending_dispatches.discard(robot_name)
            self._shutdown_if_finished()

    def _shutdown_if_finished(self):
        if self.pending_dispatches:
            return
        self.get_logger().info('全部机器人任务流程结束，准备退出')
        self.finish()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CVRPPlannerNode()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.3)
        return int(node.failed or not node.done)
    except KeyboardInterrupt:
        return 130
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
