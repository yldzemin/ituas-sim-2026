"""Örnek otonomi: GPS noktalarını izler, kapıların ortasından geçer, engellerden kaçar, istenen renkteki hedefe değer

TEKNOFEST parkuru icin yazildi, GPS noktasi olan diger parkurlarda yalnizca noktalari izler. Kendi kodunuza baslangic
olsun diye kisa tutuldu. Gercek teknede de bulunan verileri kullanir: /odom, /gps/fix, /velodyne_points, kamera.

  python3 otonom.py --hedef siyah --itki 20
Durdugu yerler: Ctrl+C, /ground_station/autonomous = false, yer istasyonunun 60 s susmasi (Njord kurali).
"""
import argparse
import math
import os
import signal
import time
from collections import deque

import cv2
import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from scipy import ndimage
from sensor_msgs.msg import CameraInfo, Image, NavSatFix, PointCloud2
from std_msgs.msg import Bool, Float64, Header

MOTOR = '/model/boat/joint/{}_prop_joint/cmd_thrust'
FOLDER = os.environ.get('ITUAS_FOLDER') or os.path.expanduser('~/.ros/ituas')
LIDAR, CAMERA = np.array([0.014, -0.009, 0.312]), np.array([0.13, -0.009, 0.249])          # m, base_link'e gore
EARTH = 6378137.0
# OpenCV HSV sinirlari. Sira onemlidir: kirmizi ile turuncu yakindir
COLORS = {'turuncu': ((7, 150, 90), (19, 255, 255)), 'sari': ((22, 150, 90), (35, 255, 255)),
          'kirmizi': ((0, 170, 80), (5, 255, 255)), 'koyu_yesil': ((55, 120, 40), (88, 255, 220)),
          'siyah': ((0, 0, 0), (180, 90, 45))}


def stamp(message):
    return message.header.stamp.sec + 1e-9 * message.header.stamp.nanosec


class Buoy:
    def __init__(self, at, radius):
        self.at, self.radius, self.seen, self.votes = np.array(at), radius, 1, {}

    @property
    def color(self):
        name = max(self.votes, key=self.votes.get, default=None)
        return name if name and self.votes[name] >= 3 else None


class BuoyMap:
    """Lidarin gordugu samandiralar, dunyadaki yerleriyle; renkleri kamera oylariyla belli olur"""
    CELL, REACH, SAME = 0.25, 25.0, 1.2       # m: izgara, en uzak samandira, iki goruntunun ayni samandira sayildigi uzaklik

    def __init__(self):
        self.buoys, self.shore = [], np.empty((0, 2))          # samandiralar; kiyi ve iskele gibi buyuk cisimler

    def update(self, points):
        """points: dunya eksenli (n, 2), teknenin cevresinde. Yeni goruneni ekler, eskinin yerini duzeltir"""
        if not len(points):
            return []
        cells = np.unique(np.floor(points / self.CELL).astype(int), axis=0)
        points = (cells + 0.5) * self.CELL
        low = cells.min(0)
        grid = np.zeros(cells.max(0) - low + 1, bool)
        grid[tuple((cells - low).T)] = True
        labels, _ = ndimage.label(grid, np.ones((3, 3)))
        mine = labels[tuple((cells - low).T)]
        found, shore = [], []
        for k in np.unique(mine):
            group = points[mine == k]
            middle, size = (group.min(0) + group.max(0)) / 2, np.ptp(group, axis=0).max() + self.CELL
            if size > 1.4:
                shore.append(np.unique(np.floor(group / 0.5), axis=0) * 0.5)
                continue
            old = min(self.buoys, key=lambda b: math.dist(b.at, middle), default=None)
            if old is None or math.dist(old.at, middle) > self.SAME:
                old = Buoy(middle, size / 2)
                self.buoys.append(old)
            else:
                old.at, old.radius, old.seen = old.at + 0.3 * (middle - old.at), max(old.radius, size / 2), old.seen + 1
            found.append(old)
        self.shore = np.concatenate(shore) if shore else np.empty((0, 2))
        return found

    def of(self, color):
        return [b for b in self.buoys if b.color == color]


class Pilot(Node):
    PERIOD = 0.1                              # s
    NEAR = 3.0                                # m, GPS noktasina bu kadar yaklasinca siradakine gecilir
    GATE = 7.5, 13.0                          # m, bir kapinin en az ve en cok genisligi
    SIDE = 1.1                                # m, teknenin yarisi ve pay: engelin kenarina bundan fazla yaklasilmaz
    SILENCE = 60.0                            # s
    # Hedef gorunmuyorsa: (son noktadan ileri m, orada bakilacak yonler). Kamera iki yana 34,5 derece gorur
    SEARCH = (0.0, (45, -45)), (7.0, (45, -45)), (14.0, (45, 90, -45, -90))
    LOOK = 1.0, 10.0                          # s: o yonde durma suresi (renk oylari icin); yone donulemezse vazgecme suresi

    def __init__(self, target, push):
        super().__init__('otonom')
        self.target, self.power = target, push
        self.left, self.right = (self.create_publisher(Float64, MOTOR.format(s), 10) for s in ('left', 'right'))
        self.at = self.turning = self.rotation = None          # yer (m); donus hizi (rad/s); govde -> dunya
        self.yaw = self.height = self.forward = 0.0
        self.speed = np.zeros(2)              # m/s, govde ekseninde (ileri, sol)
        self.past = deque(maxlen=100)         # (an, yer, yukseklik, donus): bulut gec gelse de o anki yer bilinsin
        self.shift = None                     # GPS'in yerel ekseni ile /odom arasindaki fark, m
        self.map, self.picture, self.focal = BuoyMap(), None, None
        self.route, self.step = self.read_route(), 0           # GPS noktalari; siradakinin sirasi
        self.pair = None                      # hedeflenen kapinin iki samandirasi
        self.search = self.chosen = None      # hedefi arama adimlari: ('git', yer) ya da ('bak', yon); bulunan hedef
        self.facing = self.began = self.settled = None         # yerinde donulecek yon; bakmaya baslama ve yone varma ani
        self.manual, self.heard, self.done = False, None, False
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)            # yetisemezse eskisini atlar
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(NavSatFix, '/gps/fix', self.on_gps, 10)
        self.create_subscription(PointCloud2, '/velodyne_points', self.on_cloud, latest)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, latest)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Bool, '/ground_station/autonomous', self.on_mode, 10)
        self.create_subscription(Header, '/ground_station/heartbeat', self.on_heartbeat, 10)
        self.create_timer(self.PERIOD, self.drive)

    # ------------------------------------------------------------ veriler
    @staticmethod
    def read_route():
        """[(ad, enlem, boylam)]; simulasyon her baslatmada yazar"""
        path = os.path.join(FOLDER, 'parkur_noktalari.yaml')
        if not os.path.exists(path):
            raise SystemExit('Bu parkurun GPS noktası yok. Önce GPS noktalı bir parkurla simülasyonu başlatın.')
        with open(path, encoding='utf-8') as f:
            return [(name, p['enlem'], p['boylam']) for name, p in yaml.safe_load(f).items()]

    def local(self, latitude, longitude):
        """Enlem ve boylam -> ilk noktaya gore metre (dogu, kuzey)"""
        _, lat, lon = self.route[0]
        return np.radians([longitude - lon, latitude - lat]) * EARTH * [math.cos(math.radians(lat)), 1.0]

    def on_odom(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        x, y, z, w = q.x, q.y, q.z, q.w
        self.rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        self.at, self.height = np.array([p.x, p.y]), p.z
        self.past.append((stamp(message), self.at, self.height, self.rotation))
        self.yaw, self.turning = math.atan2(self.rotation[1, 0], self.rotation[0, 0]), message.twist.twist.angular.z
        self.speed = np.array([message.twist.twist.linear.x, message.twist.twist.linear.y])

    def on_gps(self, message):
        if message.status.status < 0 or self.at is None:
            return
        off = self.at - self.local(message.latitude, message.longitude)
        self.shift = off if self.shift is None else self.shift + 0.05 * (off - self.shift)

    def on_info(self, message):
        self.focal = message.k[0], message.k[2], message.k[5]

    def on_image(self, message):
        pixels = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)[:, :3 * message.width]
        self.picture = cv2.cvtColor(pixels.reshape(message.height, message.width, 3), cv2.COLOR_RGB2HSV)

    def on_mode(self, message):
        self.manual = not message.data

    def on_heartbeat(self, _):
        self.heard = self.now()

    def now(self):
        return 1e-9 * self.get_clock().now().nanoseconds

    def on_cloud(self, message):
        if not self.past:
            return
        when = stamp(message)
        _, at, height, rotation = min(self.past, key=lambda p: abs(p[0] - when))
        raw = np.frombuffer(message.data, np.uint8).reshape(-1, message.point_step)[:, :12]
        body = np.frombuffer(raw.tobytes(), np.float32).reshape(-1, 3) + LIDAR
        world = body @ rotation.T             # yalpa ve yunuslama cikarilinca yukseklikler sudan olculur
        away, high = np.hypot(world[:, 0], world[:, 1]), world[:, 2] + height
        keep = (away > 1.0) & (away < BuoyMap.REACH) & (high > -0.1) & (high < 1.2)
        for buoy in self.map.update(world[keep, :2] + at):
            color = self.look(buoy)
            if color:
                buoy.votes[color] = buoy.votes.get(color, 0) + 1

    def look(self, buoy):
        """Samandiranin goruntudeki rengi; gorunmuyorsa None"""
        if self.picture is None or self.focal is None:
            return None
        x, y, z = self.rotation.T @ np.array([*(buoy.at - self.at), 0.2 - self.height]) - CAMERA
        if not 0.5 < x < 18.0:
            return None
        f, cx, cy = self.focal
        u, v, half = int(cx - f * y / x), int(cy - f * z / x), int(max(4, 0.25 * f / x))
        patch = self.picture[max(0, v - half):v + half, max(0, u - half):u + half]
        if u < half or u > self.picture.shape[1] - half or patch.size < 60:
            return None
        counts = {name: np.count_nonzero(cv2.inRange(patch, *map(np.array, limits))) for name, limits in COLORS.items()}
        best = max(counts, key=counts.get)
        return best if counts[best] > 0.12 * patch.shape[0] * patch.shape[1] else None

    # ------------------------------------------------------------ karar
    def aim(self):
        """Gidilecek yer; gorev bittiyse None"""
        places = [self.local(lat, lon) + self.shift for _, lat, lon in self.route]
        while self.step < len(places) and math.dist(places[self.step], self.at) < self.NEAR:
            self.get_logger().info(f'{self.route[self.step][0]} noktasına ulaşıldı')
            self.step += 1
        if self.step < len(places):
            return self.gate(places[self.step])
        return self.finish(places)

    def gate(self, goal):
        """Noktaya giderken onundeki kapinin ortasi; kapi gorunmuyorsa noktanin kendisi"""
        way = (goal - self.at) / max(math.dist(goal, self.at), 1e-6)
        best = None
        near = [b for b in self.map.of('turuncu') if math.dist(b.at, self.at) < 18.0]
        for i, a in enumerate(near):
            for b in near[:i]:
                middle, wide = (a.at + b.at) / 2, math.dist(a.at, b.at)
                ahead = float((middle - self.at) @ way)
                aside = abs(way[0] * (middle - self.at)[1] - way[1] * (middle - self.at)[0])
                square = abs(way[0] * (a.at - b.at)[1] - way[1] * (a.at - b.at)[0]) / wide       # 1: yola tam dik
                kept = self.pair is not None and a in self.pair and b in self.pair
                # Secilen kapi kolay birakilmaz: hedef iki kapi arasinda gidip gelirse tekne ortadaki samandiraya gider
                if self.GATE[0] < wide < self.GATE[1] and square > (0.6 if kept else 0.75) \
                        and (1.0 if kept else 2.0) < ahead < math.dist(goal, self.at) + 1.0 \
                        and aside < 1.5 + 0.8 * ahead:         # cok yandaysa iki ayri kapinin samandiralaridir
                    rank = ahead - (2.0 if kept else 0.0)
                    if best is None or rank < best[0]:
                        best = rank, middle, (a, b)
        self.pair = None if best is None else best[2]
        return goal if best is None else best[1]

    def finish(self, places):
        """Son noktadan sonra: istenen renkteki hedef. Gorulene kadar durup iki yana bakarak ilerlenir"""
        if self.target is None or len(places) < 2:
            return None
        target = min(self.map.of(self.target), key=lambda b: math.dist(b.at, self.at), default=None)
        if target is None:
            return self.seek(*places[-2:])
        if math.dist(target.at, self.at) < 1.15:               # pruva 0,7 m onde, hedefin yaricapi 0,32 m
            return None
        self.chosen = target
        return target.at

    def seek(self, before, last):
        """Hedefi arama: gidilecek yer; yerinde bakilacaksa teknenin yeri ve facing; her yere bakildiysa None"""
        if self.search is None:
            self.get_logger().info('Hedef görünmüyor, aranıyor')
            ahead_yaw = math.atan2(*(last - before)[::-1])     # rotanin yonu: burun o an baska yere bakiyor olabilir
            way = np.array([math.cos(ahead_yaw), math.sin(ahead_yaw)])
            self.search = deque()
            for ahead, looks in self.SEARCH:
                self.search.append(('git', last + ahead * way))
                self.search.extend(('bak', ahead_yaw + math.radians(a)) for a in looks)
        while self.search:
            kind, value = self.search[0]
            if kind == 'git' and math.dist(value, self.at) > self.NEAR:
                return value
            if kind == 'bak' and not self.looked(value):
                self.facing = value
                return self.at
            self.search.popleft()
        return None

    def looked(self, heading):
        """Bu yone donup yeterince bakildi mi?"""
        now, (stay, patience) = self.now(), self.LOOK
        self.began = now if self.began is None else self.began
        if abs(math.remainder(heading - self.yaw, math.tau)) > 0.15:
            self.settled = None
        elif self.settled is None:
            self.settled = now
        if now - self.began < patience and (self.settled is None or now - self.settled < stay):
            return False
        self.began = self.settled = None
        return True

    def clear(self, heading, reach):
        """Bu yonde en yakin engele kadar gidilebilecek yol, m"""
        way = np.array([math.cos(heading), math.sin(heading)])
        things = [(b.at, b.radius) for b in self.map.buoys if b.seen > 2 and b is not self.chosen]
        spots = np.array([a for a, _ in things] + list(self.map.shore)).reshape(-1, 2) - self.at
        sizes = np.array([r for _, r in things] + [0.3] * len(self.map.shore))
        along, across = spots @ way, np.abs(spots[:, 1] * way[0] - spots[:, 0] * way[1])
        # Payin icine girilmisse yalnizca engele dogru olan yonler kapalidir, yandan uzaklasilabilir
        wide = np.minimum(self.SIDE + sizes, 0.95 * np.hypot(along, across))
        hit = (along > 0.0) & (along < reach) & (across < wide)
        return float(along[hit].min()) if hit.any() else reach

    def brake(self, speed):
        """Teknenin gercekten gittigi yonde engel varsa itkiyi azaltir, durmaya yer kalmiyorsa geri iter. Itki kesilince
        tekne metrelerce kayar"""
        fast = float(np.hypot(*self.speed))
        ways = [self.yaw] + ([self.yaw + math.atan2(self.speed[1], self.speed[0])] if fast > 0.4 else [])
        room = min(self.clear(way, 6.0) for way in ways) - 1.0          # pruva 0,7 m onde
        if self.speed[0] > 0.3 and room < 1.2 * self.speed[0]:
            return -0.6 * self.power
        return speed * float(np.clip(room / 2.5, 0.0, 1.0))

    def drive(self):
        if self.at is None or self.shift is None:
            self.get_logger().info('Konum bekleniyor, simülasyon açık mı?', throttle_duration_sec=2.0)
            return
        if self.manual:                       # elle surus: motorlara karisma
            self.forward = 0.0
            return
        silent = self.heard is not None and self.now() - self.heard > self.SILENCE
        self.facing = None
        goal = None if silent else self.aim()
        if goal is None:
            self.push(0.0, 0.0)
            self.done = not silent
            return
        if self.facing is not None:           # yerinde don
            self.steer(math.remainder(self.facing - self.yaw, math.tau), 0.0)
            return
        away = math.dist(goal, self.at)
        # Kapinin ardina da bakilir: hemen arkasindaki engelden kacmak icin gec kalinmasin
        wanted, reach = math.atan2(*(goal - self.at)[::-1]), 9.0 if self.chosen is None else min(9.0, away)
        best = None
        for turn in np.radians(np.arange(-90, 91, 6)):
            free = self.clear(wanted + turn, reach)
            swing = abs(math.remainder(wanted + turn - self.yaw, math.tau))
            cost = abs(turn) + 0.3 * swing + 4.0 * (1.0 - free / reach)
            if best is None or cost < best[0]:
                best = cost, wanted + turn, free
        _, heading, free = best
        error = math.remainder(heading - self.yaw, math.tau)
        self.steer(error, self.brake(self.power * max(0.0, math.cos(error)) ** 2 * min(1.0, 0.35 + free / 8.0)))

    def steer(self, error, speed):
        """error: donulecek aci, rad; speed: ileri itki, N"""
        self.forward += np.clip(speed - self.forward, -3.0, 1.0)              # saniyede en cok 10 N artar
        turn = np.clip(16.0 * error - 9.0 * self.turning, -14.0, 14.0)
        self.push(self.forward - turn, self.forward + turn)

    def push(self, left, right):
        """N, motor basina; eksi geri iter"""
        self.left.publish(Float64(data=float(left)))
        self.right.publish(Float64(data=float(right)))


def main():
    parser = argparse.ArgumentParser(description='Örnek otonomi')
    parser.add_argument('--hedef', default='kirmizi', choices=('kirmizi', 'koyu_yesil', 'siyah', 'yok'))
    parser.add_argument('--itki', type=float, default=20.0, help='motor başına ileri itki, N')
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C'de once motorlar durdurulsun
    pilot = Pilot(None if args.hedef == 'yok' else args.hedef, args.itki)
    try:
        while not pilot.done:
            rclpy.spin_once(pilot)
        pilot.get_logger().info('Görev bitti')
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)            # ikinci Ctrl+C durdurmayi yarida kesmesin
        for _ in range(5):
            pilot.push(0.0, 0.0)
            time.sleep(0.05)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
