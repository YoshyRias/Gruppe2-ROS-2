
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class LidarMonitor(Node):

    def __init__(self):
        super().__init__('lidar_monitor')

        # Subscriber
        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.odom_subscriber = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.valid_points = 0
        self.nearest_distance = None
        self.nearest_angle = None
        self.sectors = {
            'Vorne': None,
            'Links': None,
            'Hinten': None,
            'Rechts': None
        }

        self.last_position = None
        self.travelled_distance = 0.0

        self.timer = self.create_timer(0.2, self.display)

        self.get_logger().info('LiDAR Monitor gestartet!')

    def scan_callback(self, msg):

        self.valid_points = 0
        self.nearest_distance = None
        self.nearest_angle = None

        self.sectors = {
            'Vorne': None,
            'Links': None,
            'Hinten': None,
            'Rechts': None
        }

        for i, distance in enumerate(msg.ranges):


            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance > msg.range_max:
                continue

            self.valid_points += 1

            angle = msg.angle_min + i * msg.angle_increment

            # Winkel auf -180 bis +180 Grad normalisieren
            angle = math.atan2(math.sin(angle), math.cos(angle))
            angle_deg = math.degrees(angle)

            # Nächstes Objekt finden
            if (
                self.nearest_distance is None
                or distance < self.nearest_distance
            ):
                self.nearest_distance = distance
                self.nearest_angle = angle_deg

            # Sektoren bestimmen
            if -30 <= angle_deg < 30:
                sector = 'Vorne'
            elif 30 <= angle_deg < 150:
                sector = 'Links'
            elif angle_deg >= 150 or angle_deg < -150:
                sector = 'Hinten'
            else:
                sector = 'Rechts'

            # Kleinsten Abstand im Sektor speichern
            current = self.sectors[sector]

            if current is None or distance < current:
                self.sectors[sector] = distance

    def odom_callback(self, msg):

        position = msg.pose.pose.position

        current_position = (position.x, position.y)

        if self.last_position is not None:

            dx = current_position[0] - self.last_position[0]
            dy = current_position[1] - self.last_position[1]

            distance = math.sqrt(dx**2 + dy**2)

            self.travelled_distance += distance

        self.last_position = current_position

    def display(self):

        # Terminal löschen
        print('\033[2J\033[H', end='')

        print('========== LIDAR MONITOR ==========\n')

        print(f'Gültige Messpunkte: {self.valid_points}')

        print('\n--- Nächstes Objekt ---')

        if self.nearest_distance is not None:
            print(f'Entfernung: {self.nearest_distance:.2f} m')
            print(f'Winkel:     {self.nearest_angle:.1f}°')
        else:
            print('Keine gültigen Messwerte')

        print('\n--- Kleinster Abstand je Sektor ---')

        for name, distance in self.sectors.items():

            if distance is not None:
                print(f'{name:8}: {distance:.2f} m')
            else:
                print(f'{name:8}: Keine Messwerte')

        print('\n--- Roboter ---')
        print(f'Gefahrene Strecke: {self.travelled_distance:.2f} m')

        print('\n===================================')


def main(args=None):

    rclpy.init(args=args)

    node = LidarMonitor()
    rclpy.spin(node)
    node.destroy_node()
    if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
