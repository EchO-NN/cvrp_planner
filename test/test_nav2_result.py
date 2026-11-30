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
    CVRPPlannerNode._handle_goal_result(node, 'robot_0', response)
    assert node.failed is failed
    assert not node.pending_dispatches
    node._shutdown_if_finished.assert_called_once()
