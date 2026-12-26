"""Baska programlari kendi oturumlarinda baslatir ve geride surec birakmadan kapatir"""
import os
import signal
import subprocess
import time

FOLDER = os.path.expanduser('~/.ros/ituas')
LAST_CONFIG = os.path.join(FOLDER, 'son_ayarlar.yaml')
LOG = os.path.join(FOLDER, 'simulasyon.log')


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
