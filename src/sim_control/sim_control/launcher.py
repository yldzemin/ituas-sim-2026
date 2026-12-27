"""Baska programlari kendi oturumlarinda baslatir ve geride surec birakmadan kapatir"""
import glob
import os
import shutil
import signal
import subprocess
import sys
import time

FOLDER = os.environ.get('ITUAS_FOLDER') or os.path.expanduser('~/.ros/ituas')               # toplu denemede ayri klasor
LAST_CONFIG = os.path.join(FOLDER, 'son_ayarlar.yaml')
LOG = os.path.join(FOLDER, 'simulasyon.log')
OLD_LOGS = 'gunlukler', 20                    # onceki gunluklerin LOG yanindaki klasoru; en cok kaci saklanir
RECORDINGS = os.path.join(FOLDER, 'kayitlar')
SETTINGS = 'ayarlar.yaml'                     # kayit klasorunde, simulasyonun ayarlari


def running_settings(pid):
    """Launch dosyasinin, calistigi surece simulasyonun ayarlarini tuttugu dosya"""
    return os.path.join(FOLDER, f'calisan_{pid}.yaml')


def current_settings():
    """Calisan simulasyonun ayar dosyasi, yoksa None. Birden coksa en son acilan"""
    alive = [(os.path.getmtime(path), path) for path in _launches().values()]
    return max(alive)[1] if alive else None


def _launches():
    """Acik simulasyonlar: {surec numarasi: ayar dosyasi}"""
    alive = {}
    for path in glob.glob(running_settings('*')):
        pid = int(path.rpartition('_')[2][:-5])
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                if b'launch' in f.read():
                    alive[pid] = path
        except OSError:                       # simulasyon zorla kapatilmis, dosyasi geride kalmis
            pass
    return alive


def neighbour():
    """Ayni ROS ve Gazebo aginda acik baska bir simulasyon var mi"""
    names = b'ROS_DOMAIN_ID', b'GZ_PARTITION'
    mine = [os.environb.get(n, b'') for n in names]
    for pid in _launches():
        try:
            with open(f'/proc/{pid}/environ', 'rb') as f:
                theirs = dict(line.partition(b'=')[::2] for line in f.read().split(b'\0'))
        except OSError:                       # baskasinin ya da tam bu sirada kapandi
            continue
        if pid != os.getpid() and [theirs.get(n, b'') for n in names] == mine:
            return True
    return False


def keep_log():
    """Son gunlugu yeni baslatma silmesin diye tarihiyle saklar"""
    folder, count = os.path.join(os.path.dirname(LOG), OLD_LOGS[0]), OLD_LOGS[1]
    if os.path.exists(LOG) and os.path.getsize(LOG):
        os.makedirs(folder, exist_ok=True)
        os.replace(LOG, os.path.join(folder, time.strftime('%Y-%m-%d_%H-%M-%S.log', time.localtime(os.path.getmtime(LOG)))))
        for name in sorted(n for n in os.listdir(folder) if n.endswith('.log'))[:-count]:
            os.remove(os.path.join(folder, name))


def copy_settings(folder):
    """Calisan simulasyonun ayarlarini kayit klasorune kopyalar; calisan yoksa False"""
    path = current_settings()
    try:
        shutil.copyfile(path or '', os.path.join(folder, SETTINGS))
    except OSError:                           # calisan yok ya da tam bu sirada kapandi
        return False
    return True


class Session:
    """Kendi oturumunda calisan program. Once Ctrl+C gonderilir, kapanmazsa oturumdaki herkes zorla kapatilir"""
    PATIENCE = 12.0                           # s, kendiliginden kapanmasi icin beklenen sure

    def __init__(self):
        self.process, self._asked, self._dirty = None, None, False

    def _begin(self, process):
        self.process, self._asked, self._dirty = process, None, True

    @property
    def running(self):
        return self.process is not None and self.process.poll() is None

    @property
    def asked(self):
        """Kapanmasini biz mi istedik"""
        return self._asked is not None

    @property
    def stopping(self):
        return self.running and self.asked

    @property
    def failed(self):
        """Biz istemeden mi kapandi"""
        return self.process is not None and not self.running and not self.asked

    def stop(self):
        if self.running and not self.asked:
            self._asked = time.monotonic()
            try:
                os.killpg(self.process.pid, signal.SIGINT)
            except ProcessLookupError:        # daha yeni baslamis, kendi grubunu kuramamis
                self.process.send_signal(signal.SIGINT)

    def poll(self):
        """Arada bir cagrilir: kapanmayan ya da kapanistan sonra geride kalan surecleri zorla kapatir"""
        if self._dirty and (not self.running or self.stopping and time.monotonic() - self._asked > self.PATIENCE):
            self._dirty = self.running
            for pid in self._members():
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

    def wait(self):
        """Kapanana kadar bekler"""
        while self.running:
            self.poll()
            time.sleep(0.05)
        self.poll()

    def _members(self):
        """Oturumdaki surecler. Gazebo kendi surec grubunu acar, grup sinyali ona ulasmaz"""
        found = []
        for name in os.listdir('/proc'):
            try:
                if name.isdigit() and os.getsid(int(name)) == self.process.pid:
                    found.append(int(name))
            except OSError:                   # bu arada kapanmis
                pass
        return found


class SimulationProcess(Session):
    COMMAND = ('ros2', 'launch', 'sim_files', 'start_sim.launch.py')

    def start(self, config):
        config.save(LAST_CONFIG, 'Panelden en son başlatılan simülasyon')
        keep_log()
        with open(LOG, 'w') as log:
            # Kendi oturumunda calisir: panel kapansa da simulasyon istenirse acik kalabilir
            self._begin(subprocess.Popen([*self.COMMAND, 'config:=' + LAST_CONFIG], stdout=log,
                                         stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True))

    @staticmethod
    def log_tail(lines=200):
        try:
            with open(LOG, errors='replace') as f:
                return ''.join(f.readlines()[-lines:])
        except OSError:
            return ''


class RecorderProcess(Session):
    """Topicleri kaydeden ayri surec: panel takilsa da veri kaybolmaz"""
    OUTPUT = os.path.join(FOLDER, 'kayit.log')

    def __init__(self):
        super().__init__()
        self.began, self.took = 0.0, 0.0      # baslama ani; biten kaydin suresi, s

    def start(self, folder, camera, clouds):
        os.makedirs(FOLDER, exist_ok=True)
        options = ['--with-parent', '-o', folder] + ([] if camera else ['--no-camera']) + (['--clouds'] if clouds else [])
        with open(self.OUTPUT, 'w') as log:
            self._begin(subprocess.Popen([sys.executable, '-m', 'sim_control.recorder', *options], stdout=log,
                                         stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True))
        self.began = time.monotonic()

    def poll(self):
        super().poll()
        if self.running:
            self.took = time.monotonic() - self.began

    def said(self):
        """Kaydedicinin yazdiklari"""
        try:
            with open(self.OUTPUT, encoding='utf-8', errors='replace') as f:
                return f.read().splitlines()
        except OSError:
            return []

    def path(self):
        """Yazilan kaydin klasoru; henuz acilmadiysa bos"""
        return next((line.partition(': ')[2] for line in self.said() if line.startswith('Kayıt başladı: ')), '')
