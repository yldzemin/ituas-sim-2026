"""Yayindaki topicleri ROS 2 kaydina (rosbag2, mcap) yazar: ros2 run sim_control record

Kayit, adini sistem saatinden alan bir klasordur ve bicimi standarttir: panelin Kayitlar sayfasi, ros2 bag,
PlotJuggler ve Foxglove acabilir. Simulasyona bagli degildir, gercek teknede de calisir.
"""
import argparse
import fcntl
import glob
import os
import shutil
import signal
import sys
import threading
import time

from rclpy.serialization import deserialize_message, serialize_message
from rclpy.utilities import remove_ros_args
from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
from rosbag2_py._storage import QoS
from sensor_msgs.msg import CompressedImage, Image

from . import images, launcher
from .ros_topics import LISTENERS, TopicMonitor

IMAGE, JPEG, CLOUD = 'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage', 'sensor_msgs/msg/PointCloud2'
COPIES = ('compressedDepth', 'theora', 'zstd')                 # image_transport'un ayni goruntuyu yayinladigi diger adlar


class Recorder(TopicMonitor):
    """Butun topicleri tek dosyaya yazar.

    camera: goruntuler JPEG olarak, ROS'taki alisilmis adiyla (.../compressed) yazilir; ham hali dakikada 800 MB tutar.
    clouds: derinlik goruntusu ve nokta bulutu. Yer kaplamasin diye /raw/... goruntuleri hicbir zaman yazilmaz.
    """
    NODE, DEPTH = LISTENERS[1], 100
    RESERVE = 1e9                             # bayt, diskte dokunulmayan yer

    def __init__(self, folder, camera=True, clouds=False):
        super().__init__()
        self.listening, self.camera, self.clouds = True, camera, clouds
        self.path, self.problem = self._new_folder(folder), ''
        self.kinds, self.count, self.refused = {}, 0, set()    # yazilan topiclerin turu; mesaj; istenmeyen goruntuler
        self.offset = time.time_ns() - time.monotonic_ns()     # sistem saati kayit surerken ayarlansa da zaman atlamaz
        self.writer = SequentialWriter()
        self.writer.open(StorageOptions(uri=self.path, storage_id='mcap', max_cache_size=50_000_000,
                                        storage_preset_profile='zstd_fast'), ConverterOptions('', ''))
        self.lock_file = open(glob.glob(os.path.join(glob.escape(self.path), '*'))[0], 'rb')
        fcntl.flock(self.lock_file, fcntl.LOCK_SH)             # Recording.active buna bakar; surec olurse kendiliginden acilir
        self.settled = False                  # simulasyonun ayarlari kayda kopyalandi mi

    @staticmethod
    def _new_folder(parent):
        os.makedirs(parent, exist_ok=True)
        name = path = os.path.join(parent, time.strftime('%Y-%m-%d_%H-%M-%S'))
        extra = 2
        while os.path.exists(path):
            path, extra = f'{name}_{extra}', extra + 1
        return path

    def finish(self):
        """Dosyayi tamamlar; hic mesaj gelmediyse geride bos kayit birakmaz"""
        self.close()
        self.writer.close()
        self.lock_file.close()
        if not self.count:
            shutil.rmtree(self.path)

    def check(self):
        """Arada bir cagrilir. Kaydi bitirmeyi gerektiren sorunu verir"""
        self.settled = self.settled or launcher.copy_settings(self.path)      # simulasyon kayittan sonra acilmis olabilir
        if self.full():
            return "diskte 1 GB'tan az yer kaldı"
        return self.problem

    def full(self):
        return shutil.disk_usage(self.path).free < self.RESERVE

    # ------------------------------------------------------------ is parcacigi
    def _wanted(self, found):
        return {name for name, (kind, _, _) in found.items() if name not in self.refused and self._keeps(name, kind, found)}

    def _keeps(self, name, kind, found):
        folder, _, last = name.rpartition('/')
        if found.get(folder, ('',))[0] == IMAGE and last in COPIES:
            return False
        if kind == IMAGE:
            return (self.camera or self.clouds) and not name.startswith('/raw/') and f'{name}/compressed' not in found
        return {JPEG: self.camera, CLOUD: self.clouds}.get(kind, True)

    def _receive(self, topic, raw):
        stamp, name, kind = self.offset + time.monotonic_ns(), topic.name, topic.type
        try:
            if kind == IMAGE:
                name, kind, raw = self._picture(name, raw)
            if raw is not None:
                self._write(name, kind, raw, stamp, topic.latched)
        except Exception as e:                # surec bunu gorup kaydi duzgunce kapatir
            self.problem = self.problem or f'{name} yazılamadı: {e}'

    def _picture(self, name, raw):
        message = deserialize_message(raw, Image)
        pixels = images.rgb(message)
        if pixels is not None and self.camera:
            small = CompressedImage(header=message.header, format=f'{message.encoding}; jpeg compressed bgr8',
                                    data=images.jpeg(pixels))
            return f'{name}/compressed', JPEG, serialize_message(small)
        if pixels is None and self.clouds:
            return name, IMAGE, raw
        self.refused.add(name)                # kodlamasi ancak ilk mesajda belli olur
        return name, IMAGE, None

    def _write(self, name, kind, raw, stamp, latched):
        if name not in self.kinds:
            qos = QoS(100).reliable()         # ros2 bag play ayni turde yayinlasin
            qos = qos.transient_local() if latched else qos.durability_volatile()
            self.writer.create_topic(TopicMetadata(id=len(self.kinds), name=name, type=kind, serialization_format='cdr',
                                                   offered_qos_profiles=[qos]))
            self.kinds[name] = kind
        if self.kinds[name] == kind:
            self.writer.write(name, raw, stamp)
            self.count += 1


def main():
    parser = argparse.ArgumentParser(prog='ros2 run sim_control record',
                                     description='Yayındaki topicleri kaydeder. Ctrl+C ile biter.')
    parser.add_argument('-o', '--folder', default=launcher.RECORDINGS, help='kayıtların klasörü (varsayılan: %(default)s)')
    parser.add_argument('--no-camera', action='store_true', help='kamera görüntüsünü yazma')
    parser.add_argument('--clouds', action='store_true', help='derinlik görüntüsünü ve nokta bulutunu da yaz')
    parser.add_argument('--with-parent', action='store_true', help='başlatan program kapanınca kaydı bitir')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    stop, parent = threading.Event(), os.getppid()
    for code in (signal.SIGINT, signal.SIGTERM):
        signal.signal(code, lambda *_: stop.set())
    try:
        recorder = Recorder(os.path.abspath(os.path.expanduser(args.folder)), not args.no_camera, args.clouds)
    except (OSError, RuntimeError) as e:
        sys.exit(f'Kayıt başlatılamadı: {e}')
    recorder.open()
    print(f'Kayıt başladı: {recorder.path}', flush=True)
    began, problem = time.monotonic(), ''
    while not problem and not stop.wait(0.5) and not (args.with_parent and os.getppid() != parent):
        problem = recorder.check()
    for code in (signal.SIGINT, signal.SIGTERM):               # Ctrl+C terminalden ve ros2 launch'tan iki kez gelir
        signal.signal(code, signal.SIG_IGN)
    recorder.finish()
    took = f'{int(time.monotonic() - began) // 60} dk {int(time.monotonic() - began) % 60} sn'
    print(f'Kayıt bitti: {took}, {recorder.count} mesaj' if recorder.count else
          f'Hiç mesaj gelmedi, kayıt silindi{f" ({recorder.error})" if recorder.error else ""}', flush=True)
    if problem:
        sys.exit(f'Kayıt yarıda kesildi: {problem}')


if __name__ == '__main__':
    main()
