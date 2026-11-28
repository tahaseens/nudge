"""Small standard-message conversions usable by future ROS nodes.

No rclpy dependency, subscriptions, Gazebo APIs, or second controller. Callers
provide ROS message instances. Z, roll, and pitch are intentionally discarded
only by this planar UGV adapter, not by the shared scenario format.
"""

from math import atan2, cos, sin

from .contracts import PlanarCommand, RobotState


def state_from_odometry(message):
    p, q = message.pose.pose.position, message.pose.pose.orientation
    yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return RobotState(p.x, p.y, yaw, message.twist.twist.linear.x, message.twist.twist.angular.z)


def command_from_twist(message):
    return PlanarCommand(message.linear.x, message.angular.z)


def command_to_twist(command, message):
    message.linear.x, message.linear.y, message.linear.z = command.v, 0.0, 0.0
    message.angular.x, message.angular.y, message.angular.z = 0.0, 0.0, command.omega
    return message


def goal_to_pose_stamped(goal, message, frame_id="map"):
    message.header.frame_id = frame_id
    message.pose.position.x, message.pose.position.y, message.pose.position.z = *goal.pose[:2], 0.0
    message.pose.orientation.x = message.pose.orientation.y = 0.0
    message.pose.orientation.z = sin(goal.pose[2] / 2)
    message.pose.orientation.w = cos(goal.pose[2] / 2)
    return message
