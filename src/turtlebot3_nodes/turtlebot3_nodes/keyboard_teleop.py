
import sys
import select
import termios
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('keyboard_teleop')

        # ROS Publisher
        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel_key',
            10
        )

        # Startup parameters
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('angular_speed', 1.0)

        self.linear_speed = self.get_parameter(
            'linear_speed'
        ).value

        self.angular_speed = self.get_parameter(
            'angular_speed'
        ).value

        # Current movement
        self.linear = 0.0
        self.angular = 0.0

        # Speed multiplier (10% steps)
        self.speed_factor = 1.0

        # 10 Hz timer
        self.timer = self.create_timer(0.1, self.update)

        self.get_logger().info('Keyboard Teleop gestartet!')
        self.get_logger().info(
            'Pfeiltasten: Fahren | Space: Stop | +/-: Speed | q: Beenden'
        )

    def read_key(self):
        """Read a key without blocking."""
        if not select.select([sys.stdin], [], [], 0.0)[0]:
            return None

        key = sys.stdin.read(1)

        # Arrow keys consist of multiple characters
        if key == '\x1b':
            if select.select([sys.stdin], [], [], 0.01)[0]:
                key += sys.stdin.read(1)

            if select.select([sys.stdin], [], [], 0.01)[0]:
                key += sys.stdin.read(1)

        return key

    def update(self):
        """Read keyboard input and publish velocity."""
        while True:
            key = self.read_key()

            if key is None:
                break

            if key == '\x1b[A':       # Up
                self.linear = self.linear_speed * self.speed_factor
                print(
                    f"Linear: {self.linear:.2f} m/s | "
                    f"Angular: {self.angular:.2f} rad/s"
                )

            elif key == '\x1b[B':     # Down
                self.linear = -self.linear_speed * self.speed_factor
                print(
                    f"Linear: {self.linear:.2f} m/s | "
                    f"Angular: {self.angular:.2f} rad/s"
                )

            elif key == '\x1b[D':     # Left
                self.angular = self.angular_speed * self.speed_factor
                print(
                    f"Linear: {self.linear:.2f} m/s | "
                    f"Angular: {self.angular:.2f} rad/s"
                )

            elif key == '\x1b[C':     # Right
                self.angular = -self.angular_speed * self.speed_factor
                print(
                    f"Linear: {self.linear:.2f} m/s | "
                    f"Angular: {self.angular:.2f} rad/s"
                )

            elif key == ' ':          # Stop
                self.linear = 0.0
                self.angular = 0.0
                print(
                    f"Roboter Stopped"
                )

            elif key in ('+', '='):   # Increase speed
                self.speed_factor = min(2.0, self.speed_factor + 0.1)
                self.get_logger().info(
                    f'Speed: {self.speed_factor * 100:.0f}%'
                )

            elif key == '-':          # Decrease speed
                self.speed_factor = max(0.1, self.speed_factor - 0.1)
                self.get_logger().info(
                    f'Speed: {self.speed_factor * 100:.0f}%'
                )

            elif key.lower() == 'q':  # Quit
                self.stop_robot()
                rclpy.shutdown()
                return

        # Publish Twist message
        msg = Twist()
        msg.linear.x = float(self.linear)
        msg.angular.z = float(self.angular)

        self.publisher.publish(msg)

    def stop_robot(self):
        """Send a final stop command."""
        self.linear = 0.0
        self.angular = 0.0

        msg = Twist()
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    node = None

    try:
        tty.setcbreak(fd)

        node = KeyboardTeleop()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            if rclpy.ok():
                node.stop_robot()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

        termios.tcsetattr(
            fd,
            termios.TCSADRAIN,
            old_settings
        )


if __name__ == '__main__':
    main()
