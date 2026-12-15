#!/usr/bin/env python3
"""Steruje robotem za pomocą nauczonej sieci konwolucyjnej.

Węzeł odbiera skan lidaru, przetwarza go funkcją `preprocessing`, podaje na
wejście sieci i publikuje przewidzianą prędkość (liniową i kątową) na /cmd_vel.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from keras.models import load_model


def preprocessing(ranges):
    """Zamienia skan lidaru (wektor odległości) na wejście sieci.

    Musi robić dokładnie to samo, co przetwarzanie wstępne użyte podczas uczenia
    (ten sam rozmiar obrazu, ta sama skala, ta sama obsługa nieskończoności).

    ranges: np.ndarray o długości 360
    zwraca: np.ndarray o kształcie zgodnym z wejściem modelu, bez wymiaru
            batcha (np. (rozmiar, rozmiar, 1))
    """
    # TODO: zamiana pomiarów lidaru na obraz (patrz README)
    raise NotImplementedError('Uzupełnij funkcję preprocessing')


class RunCnn(Node):
    def __init__(self):
        super().__init__('run_cnn')
        model_path = self.declare_parameter('model_path', 'maze_solver.keras').value
        self.model = load_model(model_path)
        self.model.summary(print_fn=lambda line: self.get_logger().info(line))
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'base_scan', self.scan_callback, 10)

    def scan_callback(self, msg):
        x = preprocessing(np.asarray(msg.ranges, dtype=np.float32))
        out = self.model(x[np.newaxis, ...], training=False).numpy()
        cmd = Twist()
        cmd.linear.x = float(out[0][0])
        cmd.angular.z = float(out[0][1])
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = RunCnn()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
