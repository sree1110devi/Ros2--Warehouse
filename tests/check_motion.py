"""Publish teleop-equivalent commands and check simulator pose and wheel odometry."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def snapshot(message):
    pose = message.pose.pose
    rotation = pose.orientation
    yaw = math.atan2(
        2 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1 - 2 * (rotation.y**2 + rotation.z**2),
    )
    stamp = message.header.stamp
    return pose.position.x, pose.position.y, yaw, stamp.sec + stamp.nanosec * 1e-9


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class MotionCheck(Node):
    def __init__(self):
        super().__init__('check_stacker_motion')
        self.publisher = self.create_publisher(Twist, '/stacker/cmd_vel', 10)
        self.odom = None
        self.truth = None
        self.create_subscription(Odometry, '/stacker/odom', self.on_odom, 10)
        self.create_subscription(Odometry, '/stacker/sim_pose', self.on_truth, 10)

    def on_odom(self, message):
        self.odom = snapshot(message)

    def on_truth(self, message):
        self.truth = snapshot(message)

    def drive(self, seconds, linear=0.0, angular=0.0):
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        start = self.truth[3]
        latest = self.odom[3]
        deadline = time.monotonic() + max(8.0, seconds * 8)
        while self.truth[3] - start < seconds:
            if time.monotonic() > deadline:
                raise RuntimeError('Simulator pose stopped advancing')
            self.publisher.publish(command)
            tick = time.monotonic() + 0.05
            while time.monotonic() < tick:
                rclpy.spin_once(self, timeout_sec=max(0.0, tick - time.monotonic()))
        if self.odom[3] <= latest or abs(self.odom[3] - self.truth[3]) > 0.25:
            raise RuntimeError('Wheel odometry stopped advancing or lagged the simulation')
        return self.truth


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def main():
    rclpy.init()
    node = MotionCheck()
    try:
        deadline = time.monotonic() + 20
        while not (node.odom and node.truth and node.publisher.get_subscription_count()):
            require(time.monotonic() < deadline, 'Timed out waiting for bridge and simulator topics')
            rclpy.spin_once(node, timeout_sec=0.2)

        start = node.drive(0.8)
        forward = node.drive(2.2, linear=0.25)
        stopped = node.drive(0.8)
        end_hold = node.drive(1.0)
        delta_x = forward[0] - start[0]
        drift = math.dist(stopped[:2], end_hold[:2])
        hold_yaw = abs(angle_difference(end_hold[2], stopped[2]))
        print(f'Forward: dx={delta_x:.3f} m; lateral={forward[1]-start[1]:.3f} m', flush=True)
        print(f'Stop hold: drift={drift:.4f} m; yaw drift={hold_yaw:.4f} rad', flush=True)
        require(delta_x > 0.30 and abs(forward[1] - start[1]) < 0.08, 'Forward motion outside tolerance')
        require(drift < 0.02 and hold_yaw < 0.04, 'Stop hold outside tolerance')

        reverse = node.drive(2.2, linear=-0.25)
        delta_x = reverse[0] - end_hold[0]
        print(f'Reverse: dx={delta_x:.3f} m', flush=True)
        require(delta_x < -0.30, 'Reverse motion outside tolerance')

        pre_turn = node.drive(0.8)
        left = node.drive(2.5, angular=0.55)
        yaw_delta = angle_difference(left[2], pre_turn[2])
        print(f'Left turn: yaw change={yaw_delta:.3f} rad', flush=True)
        require(yaw_delta > 0.25, 'Left turn outside tolerance')
        pre_turn = node.drive(0.9)
        right = node.drive(2.5, angular=-0.55)
        yaw_delta = angle_difference(right[2], pre_turn[2])
        print(f'Right turn: yaw change={yaw_delta:.3f} rad', flush=True)
        require(yaw_delta < -0.25, 'Right turn outside tolerance')
        node.drive(0.9)
        print('PASS: ROS command bridge, fresh wheel odometry, and measured unloaded motion.', flush=True)
    finally:
        for _ in range(5):
            node.publisher.publish(Twist())
            time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
