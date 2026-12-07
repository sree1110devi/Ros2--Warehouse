"""Exercise physical pallet transfer and record simulator telemetry."""
import csv
import math
from pathlib import Path
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from check_motion import MotionCheck, require, snapshot


def measured_pose(message):
    x, y, yaw, stamp = snapshot(message)
    pose = message.pose.pose
    q = pose.orientation
    vertical = 1 - 2 * (q.x**2 + q.y**2)
    tilt = math.acos(max(-1.0, min(1.0, vertical)))
    return x, y, pose.position.z, yaw, tilt, stamp


class PalletCheck(MotionCheck):
    def __init__(self, writer):
        super().__init__()
        self.writer = writer
        self.robot = None
        self.pallet = None
        self.lift = None
        self.stage = None
        self.samples = []
        self.lift_command = 0.0
        self.lift_publisher = self.create_publisher(Float64, '/stacker/lift_cmd', 10)
        self.create_subscription(Odometry, '/pallet/sim_pose', self.on_pallet, 10)
        self.create_subscription(JointState, '/stacker/joints', self.on_joints, 10)
        self.writer.writerow([
            'phase', 'sim_s', 'robot_x_m', 'robot_y_m', 'robot_z_m', 'robot_yaw_rad',
            'pallet_x_m', 'pallet_y_m', 'pallet_z_m', 'pallet_yaw_rad',
            'pallet_tilt_rad', 'lift_m',
        ])

    def on_joints(self, message):
        for name, position in zip(message.name, message.position):
            if name == 'lift_joint' or name.endswith('::lift_joint'):
                stamp = message.header.stamp
                self.lift = (position, stamp.sec + stamp.nanosec * 1e-9)

    def on_pallet(self, message):
        self.pallet = measured_pose(message)

    def on_truth(self, message):
        super().on_truth(message)
        self.robot = measured_pose(message)
        if self.stage and self.pallet and self.lift:
            stamp = self.robot[-1]
            if max(abs(stamp - self.pallet[-1]), abs(stamp - self.lift[1])) < 0.15:
                self.samples.append((self.robot, self.pallet, self.lift[0]))
                self.writer.writerow([
                    self.stage, stamp, *self.robot[:4], *self.pallet[:5], self.lift[0],
                ])

    def phase(self, name, seconds, speed=0.0, lift=None):
        self.stage = name
        self.samples = []
        if lift is not None:
            self.lift_command = lift
        self.lift_publisher.publish(Float64(data=self.lift_command))
        self.drive(seconds, linear=speed)
        require(len(self.samples) >= seconds * 8, f'{name}: insufficient synchronized telemetry')
        return self.samples


def check_transfer(node):
    deadline = time.monotonic() + 25
    while not (
        node.odom and node.truth and node.pallet and node.lift
        and node.publisher.get_subscription_count()
        and node.lift_publisher.get_subscription_count()
    ):
        require(time.monotonic() < deadline, f'Timed out waiting for test topics (lift={node.lift})')
        rclpy.spin_once(node, timeout_sec=0.2)

    _, initial_pallet, _ = node.phase('settle', 1.0)[-1]
    node.phase('insert', 5.1, speed=0.10)
    robot, pallet, _ = node.phase('settle at pickup', 0.65)[-1]
    approach_shift = math.dist(initial_pallet[:2], pallet[:2])
    print(f'Insert: robot x={robot[0]:.3f} m, pallet shift={approach_shift:.4f} m', flush=True)
    require(0.45 < robot[0] < 0.60 and approach_shift < 0.018, 'Insertion pushed the pallet or missed target')

    node.phase('raise', 1.75, lift=0.23)
    hold = node.phase('hold', 1.0)
    robot, pallet, joint = hold[-1]
    rise = pallet[2] - initial_pallet[2]
    fork_top = robot[2] + 0.0665 + joint
    gap = pallet[2] + 0.115 - fork_top
    print(f'Lift: joint={joint:.3f} m, pallet rise={rise:.3f} m, deck-to-fork gap={gap:.4f} m', flush=True)
    require(rise > 0.12 and abs(gap) < 0.025, 'Pallet did not rise onto the forks')
    offset = (pallet[0] - robot[0], pallet[1] - robot[1])

    carry = node.phase('carry', 4.3, speed=0.18)
    carry += node.phase('settle at drop', 0.8)
    min_rise = min(p[2] - initial_pallet[2] for _, p, _ in hold + carry)
    max_slip = max(
        math.dist(offset, (p[0] - r[0], p[1] - r[1])) for r, p, _ in carry
    )
    max_tilt = max(p[4] for _, p, _ in carry)
    delivered_x = carry[-1][1][0] - initial_pallet[0]
    print(
        f'Carry: travel={delivered_x:.3f} m, minimum lift={min_rise:.3f} m, '
        f'max relative shift={max_slip:.3f} m, max tilt={math.degrees(max_tilt):.1f} deg',
        flush=True,
    )
    require(0.65 < delivered_x < 0.88, 'Carry did not reach destination')
    require(min_rise > 0.10 and max_slip < 0.04 and max_tilt < 0.12, 'Pallet lost stable support')

    _, placed, joint = node.phase('lower', 2.0, lift=0.0)[-1]
    require(abs(placed[2] - initial_pallet[2]) < 0.012 and joint < 0.015, 'Pallet did not settle on floor')
    node.phase('withdraw', 6.5, speed=-0.10)
    robot, pallet, _ = node.phase('complete', 1.0)[-1]
    drift = math.dist(placed[:2], pallet[:2])
    clearance = pallet[0] - 0.4 - (robot[0] + 1.0775)
    print(
        f'Set-down: x={pallet[0]:.3f} m, height change={pallet[2]-initial_pallet[2]:.4f} m, '
        f'withdrawal shift={drift:.4f} m, fork clearance={clearance:.3f} m',
        flush=True,
    )
    require(abs(pallet[0] - 2.30) < 0.12 and abs(pallet[1]) < 0.09, 'Pallet outside drop bay')
    require(abs(pallet[2] - initial_pallet[2]) < 0.012, 'Pallet rose or fell during withdrawal')
    require(drift < 0.025 and clearance > 0.07, 'Forks failed to withdraw cleanly')
    print('PASS: the pallet rose, stayed supported in transit, and rested on the floor after withdrawal.', flush=True)


def main():
    path = Path(sys.argv[1] if len(sys.argv) > 1 else 'logs/pallet-telemetry.csv')
    rclpy.init(args=[])
    with path.open('w', newline='') as output:
        node = PalletCheck(csv.writer(output))
        try:
            check_transfer(node)
        finally:
            for _ in range(5):
                node.publisher.publish(Twist())
                time.sleep(0.05)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
