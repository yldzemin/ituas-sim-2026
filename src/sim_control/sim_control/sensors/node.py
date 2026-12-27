"""Gazebo'nun kusursuz sensor verisini (/raw/...) alir, secilen bozuculari uygular, asil konularda yayinlar.

Bozucular calisirken panelden ya da ROS parametresiyle acilip kapatilir:
  ros2 param set /sensors lidar.noise.enabled true
  ros2 param set /sensors lidar.noise.sigma 0.05
  ros2 param dump /sensors
Hepsi kapaliyken veri degistirilmeden gecer.
"""
import heapq
import itertools
import math
import signal
import threading
from array import array
from functools import partial

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan, NavSatFix, NavSatStatus, PointCloud2
from std_msgs.msg import Bool, Header

from ..catalog import CATALOG
from ..gazebo import TOPICS, pack, unpack
from ..geometry import EARTH, euler
from .camera import DepthSample, ImageSample
from .effect import World
from .lidar import LidarSample
from .navigation import GpsSample, ImuSample, OdomSample
from .registry import EFFECTS


def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def turn(q, roll, pitch, yaw):
    """Yonelime kucuk hatalar ekler: sapma dunyanin, yalpa ve yunuslama govdenin ekseninde"""
    around = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    tilt = (roll / 2, pitch / 2, 0.0, 1.0)
    r = quaternion_multiply(quaternion_multiply(around, (q.x, q.y, q.z, q.w)), tilt)
    n = math.sqrt(sum(v * v for v in r))
    q.x, q.y, q.z, q.w = (v / n for v in r)


def diagonal(values):
    """Kosegeni verilen kovaryans matrisi, satir satir"""
    return np.diag(np.asarray(values, float)).ravel()


class Channel:
    """Bir sensorun yolu: ham konu -> bozucular -> asil konu"""
    name = topic = ''
    message = None

    def __init__(self, node):
        self.node = node
        rng = node.random(self.name)
        self.effects = [e(node.values, rng) for e in EFFECTS[self.name]]
        self.last, self.release = None, 0.0
        self.publisher = node.create_publisher(self.message, self.topic, 10)
        # Guvenilir abonelik: buyuk goruntuler kayipli baglantida dusuyor
        node.create_subscription(self.message, '/raw' + self.topic, self.receive, 10)

    def receive(self, msg):
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        dt = stamp - self.last if self.last is not None and 0.0 < stamp - self.last < 5.0 else 0.05
        self.last = stamp
        active = [e for e in self.effects if e.enabled]
        if not active:
            self.publish(msg, None)
            return
        sample = self.decode(msg)
        sample.dt = dt
        for effect in active:
            effect.apply(sample, self.node.world)
        if sample.lost:
            return
        self.encode(msg, sample)
        if sample.delay > 0.0:
            # Kablo ve seri hat sirayi bozmaz: sonraki olcum oncekini gecemez
            when = stamp + sample.delay
            self.release = when if self.release > when + 5.0 else max(self.release, when)
            self.node.call_later(self.release, partial(self.publish, msg, sample))
        else:
            self.publish(msg, sample)

    def publish(self, msg, sample):
        """sample: islenmis olcum; acik bozucu yoksa None"""
        self.publisher.publish(msg)

    def decode(self, msg):
        raise NotImplementedError

    def encode(self, msg, sample):
        raise NotImplementedError


class LidarChannel(Channel):
    """Nokta bulutu; ortadaki katmani /scan olarak da yayinlar (velodyne_laserscan'in yaptigi gibi).

    Ham bulut katman x yon duzenindedir ve donmeyen isinlari sonsuz olarak tasir. Cikan bulutta, velodyne
    surucusunun yayininda oldugu gibi, yalnizca donen noktalar vardir."""
    name, topic, message = 'lidar', '/velodyne_points', PointCloud2

    def __init__(self, node):
        super().__init__(node)
        self.scan_publisher = node.create_publisher(LaserScan, '/scan', 10)
        self.rays = None                      # her isinin angles, rise ve yon vektoru

    def receive(self, msg):
        self.node.world.scan = self.decode(msg).nearest(msg.height)      # kamera sisi icin bozulmamis kopya
        super().receive(msg)

    def decode(self, msg):
        low, high, *field = self.node.lidar
        if self.rays is None or self.rays[0].size != msg.width * msg.height:
            left, right, bottom, top = field
            rise, angles = (a.ravel() for a in np.meshgrid(
                np.linspace(bottom, top, msg.height), np.linspace(left, right, msg.width), indexing='ij'))
            flat = np.cos(rise)
            self.rays = angles, rise, np.column_stack((flat * np.cos(angles), flat * np.sin(angles), np.sin(rise)))
        points = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)[:, :12].copy().view(np.float32)
        with np.errstate(over='ignore', invalid='ignore'):
            ranges = np.sqrt((points.astype(np.float64) ** 2).sum(axis=1))
        return LidarSample(ranges=np.where(np.isfinite(ranges), ranges, np.inf), angles=self.rays[0], rise=self.rays[1],
                           low=low, high=high)

    def encode(self, msg, sample):
        pass                                  # iki mesaj birden kuruldugu icin publish'te yapilir

    def publish(self, msg, sample):
        sample = sample or self.decode(msg)
        sample.clean()
        self.scan_publisher.publish(self._scan(msg, sample))
        good = np.isfinite(sample.ranges)
        rows = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)[good]
        rows[:, :12] = (sample.ranges[good, None] * self.rays[2][good]).astype(np.float32).view(np.uint8)
        msg.width, msg.height, msg.is_dense = len(rows), 1, True
        msg.row_step = msg.point_step * msg.width
        msg.data = array('B', rows.tobytes())
        self.publisher.publish(msg)

    def _scan(self, msg, sample):
        """Dogrudan kopruyle gelenle ayni katman: 16'nin dokuzuncusu, +1 derece"""
        middle = slice(msg.height // 2 * msg.width, (msg.height // 2 + 1) * msg.width)
        angles = sample.angles[middle]
        return LaserScan(header=msg.header, angle_min=float(angles[0]), angle_max=float(angles[-1]),
                         angle_increment=float(angles[1] - angles[0]), scan_time=0.1, range_min=sample.low,
                         range_max=sample.high, ranges=sample.ranges[middle].astype(np.float32))


class CameraChannel(Channel):
    name, topic, message = 'camera', '/camera/image_raw', Image

    def decode(self, msg):
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :3 * msg.width]
        return ImageSample(image=image.reshape(msg.height, msg.width, 3), focal=self.node.focal)

    def encode(self, msg, sample):
        msg.step = 3 * msg.width
        msg.data = array('B', np.ascontiguousarray(sample.image).tobytes())


class DepthChannel(Channel):
    name, topic, message = 'depth', '/camera/depth/image_raw', Image

    def decode(self, msg):
        depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        return DepthSample(depth=np.where(np.isfinite(depth), depth, np.nan), focal=self.node.focal)

    def encode(self, msg, sample):
        msg.data = array('B', sample.depth.astype(np.float32).tobytes())


class ImuChannel(Channel):
    name, topic, message = 'imu', '/imu/data', Imu

    def decode(self, msg):
        g, a = msg.angular_velocity, msg.linear_acceleration
        return ImuSample(gyro=np.array([g.x, g.y, g.z]), accel=np.array([a.x, a.y, a.z]))

    def encode(self, msg, sample):
        g, a = msg.angular_velocity, msg.linear_acceleration
        g.x, g.y, g.z = map(float, sample.gyro)
        a.x, a.y, a.z = map(float, sample.accel)
        turn(msg.orientation, *sample.turn)
        msg.orientation_covariance = diagonal(sample.turn_variance)
        msg.angular_velocity_covariance = diagonal(sample.gyro_variance)
        msg.linear_acceleration_covariance = diagonal(sample.accel_variance)


class GpsChannel(Channel):
    name, topic, message = 'gps', '/gps/fix', NavSatFix

    def decode(self, msg):
        return GpsSample()

    def encode(self, msg, sample):
        if not sample.fix:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.latitude = msg.longitude = msg.altitude = math.nan
            return
        east, north, up = sample.offset
        msg.latitude += math.degrees(north / EARTH)
        msg.longitude += math.degrees(east / (EARTH * math.cos(math.radians(msg.latitude))))
        msg.altitude += float(up)
        v = sample.variance
        msg.position_covariance = [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, 2.9 * v]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED


class OdomChannel(Channel):
    name, topic, message = 'odom', '/odom', Odometry

    def receive(self, msg):
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.last is None or stamp < self.last:
            # Gazebo ilk hizi, tekne (0, 0, 0)'dan baslangic yerine bir adimda gelmis gibi hesaplar: yuzlerce m/s
            self.last = stamp
            return
        w, p, r = self.node.world, msg.pose.pose, msg.twist.twist.angular
        w.roll, w.pitch, w.yaw = euler(p.orientation)
        w.height = p.position.z - self.node.water_level
        w.rates = np.array([r.x, r.y, r.z])
        super().receive(msg)

    def decode(self, msg):
        return OdomSample()

    def encode(self, msg, sample):
        p, v = msg.pose.pose, msg.twist.twist.linear
        p.position.x, p.position.y, p.position.z = (
            float(a + b) for a, b in zip((p.position.x, p.position.y, p.position.z), sample.offset))
        v.x, v.y, v.z = (float(a + b) for a, b in zip((v.x, v.y, v.z), sample.velocity))
        turn(p.orientation, 0.0, 0.0, sample.heading)
        msg.pose.covariance = diagonal([sample.variance] * 3 + [0.0, 0.0, sample.heading_variance])
        msg.twist.covariance = diagonal([sample.velocity_variance] * 3 + [0.0] * 3)


class SensorNode(Node):
    def __init__(self):
        super().__init__('sensors')
        self.values = {k: CATALOG[k].default for k in CATALOG.keys('sensors')}
        self.seed = self.declare_parameter('seed', 0).value    # 0: her seferinde farkli
        self.world = World()
        self.water_level, self.focal = 0.0, 465.6
        self.queue, self.order = [], itertools.count()
        self.lock, self.incoming = threading.Lock(), {}
        self.add_on_set_parameters_callback(self.on_parameters)
        self.declare_parameters('', [(k, v, ParameterDescriptor(dynamic_typing=True, description=CATALOG[k].label))
                                     for k, v in self.values.items()])
        # Yuklenen parametre dosyasindaki degerler
        for key in self.values:
            self.values[key] = CATALOG[key].parse(self.get_parameter(key).value)
        self.world.sun = np.array(self.declare_parameter('sun', [0.0, 0.0, 1.0]).value)
        # Teknenin olculeri: launch dosyasi RobotBuilder.sensors()'tan verir
        self.world.lidar = np.array(self.declare_parameter('mount.lidar', self.world.lidar.tolist()).value)
        self.world.camera = np.array(self.declare_parameter('mount.camera', self.world.camera.tolist()).value)
        self.world.full_speed = self.declare_parameter('full_speed', self.world.full_speed).value
        self.lidar = self.declare_parameter(                   # en yakin, en uzak (m); sag, sol, alt, ust sinir (rad)
            'lidar_field', [0.4, 100.0, -math.pi, math.pi, -0.2617994, 0.2617994]).value

        self.channels = [c(self) for c in (LidarChannel, CameraChannel, DepthChannel, ImuChannel, GpsChannel,
                                           OdomChannel)]
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera_info, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)

        self.heartbeat = self.create_publisher(Header, '/ground_station/heartbeat', 10)
        self.autonomous = self.create_publisher(Bool, '/ground_station/autonomous', 10)
        self.create_timer(0.5, self.radio)                     # simulasyon saatiyle

        from gz.msgs10.param_pb2 import Param
        from gz.transport13 import Node as GzNode
        self.gz = GzNode()
        self.settings_publisher = self.gz.advertise(TOPICS['sensors'] + '/settings', Param)
        self.gz.subscribe(Param, TOPICS['sensors'] + '/set', self.on_gazebo_set)
        self.gz.subscribe(Param, TOPICS['physics'] + '/settings', self.on_physics)
        wall = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(0.05, self.apply_incoming, clock=wall)
        self.create_timer(1.0, self.announce, clock=wall)
        self.create_timer(0.004, self.flush, clock=wall)
        self.get_logger().info('sensör kirliliği düğümü hazır: ros2 param dump /sensors')

    def random(self, sensor):
        """Her sensorun ayri rastgele dizisi vardir: birinin hizi degisse de otekilerin gurultusu ayni kalir"""
        return np.random.default_rng([self.seed, *sensor.encode()] if self.seed else None)

    # ------------------------------------------------------------ ayarlar
    def on_parameters(self, params):
        try:
            update = {p.name: CATALOG[p.name].parse(p.value) for p in params if p.name in self.values}
        except ValueError as e:
            return SetParametersResult(successful=False, reason=str(e))
        self.values.update(update)
        return SetParametersResult(successful=True)

    def on_gazebo_set(self, msg):
        with self.lock:
            self.incoming.update(unpack(msg))

    def apply_incoming(self):
        with self.lock:
            update, self.incoming = self.incoming, {}
        known = [Parameter(k, value=v) for k, v in update.items() if k in self.values]
        for result in self.set_parameters(known) if known else ():
            if not result.successful:
                self.get_logger().warning(result.reason)
        if known:
            self.announce()

    def announce(self):
        self.settings_publisher.publish(pack(self.values))

    def on_physics(self, msg):
        if 'water.level' in msg.params:
            self.water_level = msg.params['water.level'].double_value

    def radio(self):
        """Yer istasyonunun yayini; telsiz kopunca kesilir"""
        if self.values['radio.link']:
            self.heartbeat.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id='ground_station'))
            self.autonomous.publish(Bool(data=self.values['radio.autonomous']))

    # ------------------------------------------------------------ gercek durum
    def on_camera_info(self, msg):
        if msg.k[0] > 0.0:
            self.focal = msg.k[0]

    def on_joints(self, msg):
        speeds = [abs(v) for name, v in zip(msg.name, msg.velocity) if 'prop' in name]
        self.world.propeller = max(speeds, default=0.0)

    # ------------------------------------------------------------ gecikme
    def call_later(self, when, action):
        heapq.heappush(self.queue, (when, next(self.order), action))

    def flush(self):
        if not self.queue:
            return
        now = 1e-9 * self.get_clock().now().nanoseconds
        if self.queue[0][0] > now + 10.0:                      # simulasyon basa alindi
            self.queue.clear()
        while self.queue and self.queue[0][0] <= now:
            heapq.heappop(self.queue)[2]()


def main():
    rclpy.init()
    node = SensorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():                        # kapanirken rcl kendi hatasini verebilir
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # launch kapanirken ikinci kez SIGINT gonderir
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
