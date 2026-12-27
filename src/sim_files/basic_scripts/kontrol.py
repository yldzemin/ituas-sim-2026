"""Scriptin ne yaptigini buraya yazin; panelde aciklama olarak gorunur"""
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64

MOTOR = '/model/boat/joint/{}_prop_joint/cmd_thrust'


class Controller(Node):
    def __init__(self):
        super().__init__('controller')
        self.left = self.create_publisher(Float64, MOTOR.format('left'), 10)
        self.right = self.create_publisher(Float64, MOTOR.format('right'), 10)
        self.x = self.y = self.yaw = None     # m, m, radyan (0: dogu, pi/2: kuzey)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(0.1, self.step)

    def on_odom(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        self.x, self.y = p.x, p.y
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def push(self, left, right):
        """Motorlara itki verir (N); eksi deger geri iter"""
        self.left.publish(Float64(data=float(left)))
        self.right.publish(Float64(data=float(right)))

    def step(self):
        """Saniyede 10 kez calisir"""
        if self.x is None:
            self.get_logger().info('Konum bekleniyor, simülasyon açık mı?', throttle_duration_sec=2.0)
            return
        self.get_logger().info(f'x {self.x:.2f} m, y {self.y:.2f} m, yön {math.degrees(self.yaw):.0f}°',
                               throttle_duration_sec=1.0)
        # Kontrolunuzu buraya yazin. Ornek: self.push(5, 5) duz ileri, self.push(-2, 2) sola donus


def main():
    # Ctrl+C'yi rclpy yakalarsa baglantiyi hemen kapatir ve motorlar durdurulamaz
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    controller = Controller()
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:                                  # kod hata verse de calisir
        for _ in range(5):                    # Gazebo son komutu korur; sifir gitmezse tekne durmaz
            controller.push(0, 0)
            time.sleep(0.05)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
