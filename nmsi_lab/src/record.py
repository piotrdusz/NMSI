#!/usr/bin/env python3
"""Zapisuje do pliku CSV pary (skan lidaru, prędkość) na potrzeby uczenia sieci.

Każdy niezerowy polecenie z /cmd_vel dopisuje jeden wiersz: kolejne pomiary
odległości z ostatniego skanu, a na końcu prędkość liniowa i kątowa.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class Record(Node):
    def __init__(self):
        super().__init__('record')
        self.output_file = self.declare_parameter('output_file', 'dane.csv').value
        self.ranges = None
        self.create_subscription(LaserScan, 'base_scan', self.scan_callback, 10)
        self.create_subscription(Twist, 'cmd_vel', self.twist_callback, 10)
        self.get_logger().info(f'Dane będą dopisywane do pliku: {self.output_file}')

    def scan_callback(self, msg):
        self.ranges = msg.ranges

    def twist_callback(self, msg):
        if self.ranges is None:
            return
        if msg.linear.x == 0.0 and msg.angular.z == 0.0:
            return
        row = [f'{r:.4f}' for r in self.ranges]
        row += [f'{msg.linear.x}', f'{msg.angular.z}']
        with open(self.output_file, 'a') as f:
            f.write(','.join(row) + '\n')


def main():
    rclpy.init()
    node = Record()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
