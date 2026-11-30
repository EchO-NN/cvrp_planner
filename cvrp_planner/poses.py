"""ROS pose subscription adapter shared by the node and the task editor."""

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data


class FleetPoses:

    def __init__(self, node, scenario, *, editing=False):
        self.scenario = scenario
        self.latest = [None] * len(scenario.names)
        if scenario.params['use_robot_starts_as_world_pose'] and all(scenario.starts):
            self.latest = list(scenario.starts)
            return
        kind = {
            'pose_stamped': PoseStamped,
            'odometry': Odometry,
            'pose_with_covariance_stamped': PoseWithCovarianceStamped,
        }[scenario.pose_type]
        for i, topic in enumerate(scenario.topics):
            if not editing and scenario.names[i] in scenario.manual_names:
                self.latest[i] = scenario.starts[i]
            else:
                node.create_subscription(kind, topic, self.callback(i), qos_profile_sensor_data)

    def callback(self, i):
        def receive(msg):
            pose = msg.pose if isinstance(msg, PoseStamped) else msg.pose.pose
            self.latest[i] = self.scenario.world_pose(i, pose.position.x, pose.position.y)

        return receive
