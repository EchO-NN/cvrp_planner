"""Nav2 can return an empty missed list for an aborted or canceled goal."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.mark.parametrize(
    'status,missed,failed', [(4, [], False), (4, [1], True), (5, [], True), (6, [], True)]
)
def test_follow_waypoints_outcome(status, missed, failed):
    pytest.importorskip('rclpy')
    from cvrp_planner.cvrp_node import CVRPPlannerNode

    node = Mock()
    node.failed = False
    node.pending_dispatches = {'robot_0'}
    response = Future()
    response.set_result(
        SimpleNamespace(status=status, result=SimpleNamespace(missed_waypoints=missed))
    )
    CVRPPlannerNode._handle_goal_result(node, 'robot_0', response, waypoint={'dwell_seconds': 0})
    assert node.failed is failed
    assert not node.pending_dispatches
    node._shutdown_if_finished.assert_called_once()


def test_dispatch_waits_before_next_goal_and_final_completion():
    pytest.importorskip('rclpy')
    from collections import deque
    from cvrp_planner.cvrp_node import CVRPPlannerNode
    from geometry_msgs.msg import PoseStamped

    node = Mock()
    name = 'robot_0'
    node.pending_dispatches = {name}
    node.dwell_timers = {}
    points = [{'task': i, 'dwell_seconds': s} for i, s in enumerate([0, 2.5, 1], 1)]
    node.remaining_waypoints = {name: deque(points)}
    node.action_clients = {name: Mock()}
    node._build_pose_stamped.side_effect = lambda _: PoseStamped()
    node._send_next_batch.side_effect = lambda n: CVRPPlannerNode._send_next_batch(node, n)
    node._end_dwell.side_effect = lambda n: CVRPPlannerNode._end_dwell(node, n)
    response = Future()
    response.set_result(SimpleNamespace(status=4, result=SimpleNamespace(missed_waypoints=[])))
    node._send_next_batch(name)
    send = node.action_clients[name].send_goal_async
    assert len(send.call_args.args[0].poses) == 2
    for i, waypoint in enumerate(points[1:], 1):
        CVRPPlannerNode._handle_goal_result(node, name, response, waypoint=waypoint)
        assert name in node.pending_dispatches and send.call_count == i
        period, callback = node.create_timer.call_args.args
        assert period == waypoint['dwell_seconds']
        assert node.create_timer.call_args.kwargs['clock'] == node.get_clock()
        callback()
    assert send.call_count == 2 and len(send.call_args.args[0].poses) == 1
    assert not node.pending_dispatches and not node.dwell_timers
