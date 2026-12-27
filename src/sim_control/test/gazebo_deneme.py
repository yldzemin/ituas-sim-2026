"""Gazebo'yu gercekten acan kisa deneme: python3 src/sim_control/test/gazebo_deneme.py  (colcon build sonrasi)

Penceresiz TEKNOFEST parkurunu acar; sensorlerin yayinladigini, teknenin dogru batip komutla ilerledigini ve komut
kesilince durdugunu, acil durdurmanin calistigini dener. Ekran karti olmayan bilgisayarda da calisir (yavas).
"""
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

os.environ.update(ROS_DOMAIN_ID='119', GZ_PARTITION=f'ituas_deneme_{os.getpid()}', ITUAS_FOLDER=tempfile.mkdtemp(prefix='ituas_'))
import rclpy                                                                                   # noqa: E402
from nav_msgs.msg import Odometry                                                              # noqa: E402
from sensor_msgs.msg import Image, Imu, NavSatFix, PointCloud2                                 # noqa: E402
from std_msgs.msg import Float64, Header                                                       # noqa: E402

TOPICS = {'/odom': Odometry, '/imu/data': Imu, '/gps/fix': NavSatFix, '/velodyne_points': PointCloud2,
          '/camera/image_raw': Image, '/ground_station/heartbeat': Header}
PATIENCE = 300.0                              # s, gercek zaman


class Trial:
    def __init__(self):
        self.log = open(os.path.join(os.environ['ITUAS_FOLDER'], 'deneme.log'), 'w+')
        self.process = subprocess.Popen(
            ['ros2', 'launch', 'sim_files', 'start_sim.launch.py', 'gui:=false', 'course:=teknofest', 'set:=world.trees=false'],
            stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        self.node, self.last, self.end = rclpy.create_node('gazebo_deneme'), {}, time.monotonic() + PATIENCE
        for name, kind in TOPICS.items():
            self.node.create_subscription(kind, name, lambda m, name=name: self.last.__setitem__(name, m), 10)
        self.motors = [self.node.create_publisher(Float64, f'/model/boat/joint/{side}_prop_joint/cmd_thrust', 10)
                       for side in ('left', 'right')]

    @property
    def now(self):
        stamp = self.last['/odom'].header.stamp
        return stamp.sec + 1e-9 * stamp.nanosec

    @property
    def speed(self):
        v = self.last['/odom'].twist.twist.linear
        return math.hypot(v.x, v.y)

    def until(self, condition, what):
        while not condition():
            if time.monotonic() > self.end or self.process.poll() is not None:
                raise AssertionError(f'{what} (gelenler: {", ".join(sorted(self.last)) or "yok"})')
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def drive(self, seconds, push=None):
        """Simulasyon saatiyle"""
        end = self.now + seconds

        def step():
            for motor in self.motors if push is not None else ():
                motor.publish(Float64(data=push))
            return self.now >= end
        self.until(step, 'simülasyon ilerlemedi')

    def close(self):
        os.killpg(self.process.pid, signal.SIGINT)
        try:
            self.process.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, signal.SIGKILL)
        rclpy.shutdown()


def check(text, good, value):
    print(f'{"TAMAM" if good else "HATA "}  {text}: {value}', flush=True)
    return good


def main():
    trial, results = Trial(), []
    try:
        trial.until(lambda: len(trial.last) == len(TOPICS), 'bazı topicler hiç gelmedi')
        results.append(check('topicler yayında', True, ', '.join(TOPICS)))
        trial.drive(3.0)
        height = trial.last['/odom'].pose.pose.position.z
        results.append(check('tekne su çizgisinde (0,12-0,24 m)', 0.12 < height < 0.24, f'{height:.3f} m'))
        results.append(check('lidar nokta görüyor', trial.last['/velodyne_points'].width > 50, trial.last['/velodyne_points'].width))
        trial.drive(5.0, 20.0)
        fast = trial.speed
        results.append(check('20 N ile ilerliyor (0,9-1,8 m/s)', 0.9 < fast < 1.8, f'{fast:.2f} m/s'))
        trial.drive(5.0)
        results.append(check('komut kesilince yavaşlıyor', trial.speed < 0.6 * fast, f'{trial.speed:.2f} m/s'))
        subprocess.run(['ros2', 'param', 'set', '/disturbance', 'fault.stop', 'true'], check=True, timeout=60,
                       stdout=subprocess.DEVNULL)
        trial.drive(6.0, 40.0)
        results.append(check('acil durdurma motorları kesiyor', trial.speed < 0.5, f'{trial.speed:.2f} m/s'))
    except (AssertionError, subprocess.SubprocessError) as e:
        results.append(check('deneme', False, e))
    finally:
        trial.close()
        if not all(results):
            trial.log.seek(0)
            print('--- simülasyonun son satırları\n' + ''.join(trial.log.readlines()[-60:]))
    sys.exit(not all(results))


if __name__ == '__main__':
    main()
