"""Guarded command multiplexing between Nav2, Collision Monitor, and docking."""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node


class Adapter(Node):
    def __init__(self):
        super().__init__('stacker_nav_adapter')
        self.commands = {}
        self.guard = self.create_publisher(Twist, '/stacker/guard_input', 10)
        self.drive = self.create_publisher(Twist, '/stacker/cmd_vel', 10)
        for source in ('nav_cmd', 'dock_cmd', 'guard_output'):
            self.create_subscription(
                Twist, f'/stacker/{source}',
                lambda msg, key=source: self.receive_command(key, msg), 10
            )
        self.create_timer(.05, self.command_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive_command(self, key, message):
        self.commands[key] = (message, time.monotonic())

    def fresh(self, key, age):
        message, t = self.commands.get(key, (None, 0.0))
        return message if time.monotonic() - t < age else None

    def command_tick(self):
        dock_cmd = self.fresh('dock_cmd', .25)
        nav_cmd = self.fresh('nav_cmd', .30)
        guarded = self.fresh('guard_output', .20)

        self.guard.publish(nav_cmd if nav_cmd is not None else Twist())

        if dock_cmd is not None:
            self.drive.publish(dock_cmd)
        elif nav_cmd is not None and guarded is not None:
            self.drive.publish(guarded)
        else:
            self.drive.publish(Twist())


def main():
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
