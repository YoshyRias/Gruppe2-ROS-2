import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import LaserScan


class Motorcontroller(Node):
    def __init__(self):
        super().__init__('motor_controller')
        self.current_cmd = Twist()
        self.current_scan = None
        self.last_cmd_time = None
        self.last_scan_time = None

        self.declare_parameter('output_type', 'twist_stamped')

        self.declare_parameter('max_linear_speed', 0.5)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('watchdog_timeout', 0.5)
        self.declare_parameter('obstacle_distance', 0.5)
        self.declare_parameter('scan_timeout', 1.0)

        self.output_type = self.get_parameter(
            'output_type'
        ).value
        self.max_linear_speed = self.get_parameter(
            'max_linear_speed'
        ).value
        self.max_angular_speed = self.get_parameter(
            'max_angular_speed'
        ).value
        self.watchdog_timeout = self.get_parameter(
            'watchdog_timeout'
        ).value

        self.obstacle_distance = self.get_parameter(
            'obstacle_distance'
        ).value

        self.scan_timeout = self.get_parameter(
            'scan_timeout'
        ).value



        if self.max_linear_speed <= 0:
            raise ValueError('max_linear_speed darf nicht negativ sein.')
        if self.max_angular_speed <= 0:
            raise ValueError('max_angular_speed darf nicht negativ sein.')
        if self.watchdog_timeout <= 0:
            raise ValueError('watchdog_timeout darf nicht negativ sein.')
        if self.obstacle_distance <= 0:
            raise ValueError('obstacle_distance darf nicht negativ sein.')
        if self.scan_timeout <= 0:
            raise ValueError('scan_timeout darf nicht negativ sein.')

        if self.output_type == 'twist':
            msg_type = Twist

        elif self.output_type == 'twist_stamped':
            msg_type = TwistStamped
        else:
            raise ValueError('Es ist nut twist oder twist_stamped erlaubt.')


        self.cmd_vel_subscriber = self.create_subscription(Twist, '/cmd_vel_key', self.cmd_vel_key_callback, 10)

        self.scan_subscriber = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.cmd_vel_publisher = self.create_publisher(msg_type, '/cmd_vel', 10)

        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info('Motorcontroller wurde erfolgreich gestartet.')



    def cmd_vel_key_callback(self, msg):
        self.current_cmd = msg
        self.last_cmd_time = time.monotonic()

    def scan_callback(self, msg):
        self.current_scan = msg
        self.last_scan_time = time.monotonic()

    def limit_speed(self,msg):
        limited = Twist()

        limited.linear.x = max(
            -self.max_linear_speed,
            min(msg.linear.x, self.max_linear_speed)
        )

        limited.angular.z = max(
            -self.max_angular_speed,
            min(msg.angular.z, self.max_angular_speed)
        )

        return limited

    def front_obstacle_detected(self):
        if self.current_scan is None:
            return True
        scan = self.current_scan

        front_ranges = []

        for i, distance in enumerate(scan.ranges):

            angle = (scan.angle_min + i * scan.angle_increment)

            if abs(angle) <= math.radians(30):
                if (
                math.isfinite(distance) and scan.range_min <= distance <= scan.range_max
                ):
                    front_ranges.append(distance)

        if not front_ranges:
            return True


        return min(front_ranges) < self.obstacle_distance


    def timer_callback(self):
        now = time.monotonic()
        if (
            self.last_cmd_scan_time is None
            or now - self.last_cmd_time > self.watchdog_timeout
        ):
            cmd = Twist()
        else:
            cmd = self.limit_speed(self.current_cmd)

        scan_is_fresh = (self.last_scan_time is not None and now - self.last_scan_time <= self.scan_timeout)

        if cmd.linear.x > 0.0:
            if (not scan_is_fresh or self.front_obstacle_detected()):
                cmd.linear.x = 0.0
        if self.output_type == 'twist':
            self.cmd_vel_publisher.publish(cmd)

        else:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now.to_msg()
            msg.twist = cmd
            self.cmd_vel_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = Motorcontroller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()