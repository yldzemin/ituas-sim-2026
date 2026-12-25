"""Simulasyonu ayri bir surec olarak baslatir ve kapatir"""
import os
import signal
import subprocess
import time

FOLDER = os.path.expanduser('~/.ros/ituas')
LAST_CONFIG = os.path.join(FOLDER, 'son_ayarlar.yaml')
LOG = os.path.join(FOLDER, 'simulasyon.log')


class SimulationProcess:
    COMMAND = ('ros2', 'launch', 'sim_files', 'start_sim.launch.py')
    PATIENCE = 12.0                           # s, kendiliginden kapanmasi icin beklenen sure

    def __init__(self):
        self.process, self._asked, self._dirty = None, None, False

    @property
    def running(self):
        return self.process is not None and self.process.poll() is None

    @property
    def stopping(self):
        return self.running and self._asked is not None

    @property
    def failed(self):
        """Biz istemeden mi kapandi"""
        return self.process is not None and self.process.poll() is not None and self._asked is None

    def start(self, config):
        config.save(LAST_CONFIG, 'Panelden en son başlatılan simülasyon')
        self._asked = None
        with open(LOG, 'w') as log:
            # Kendi oturumunda calisir: panel kapansa da simulasyon istenirse acik kalabilir
            self.process = subprocess.Popen(
                [*self.COMMAND, 'config:=' + LAST_CONFIG],
                stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
        self._dirty = True

    def stop(self):
        if self.running and self._asked is None:
            self._asked = time.monotonic()
            os.killpg(self.process.pid, signal.SIGINT)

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
        """Simulasyonun oturumundaki surecler. Gazebo kendi surec grubunu acar, grup sinyali ona ulasmaz"""
        found = []
        for name in os.listdir('/proc'):
            try:
                if name.isdigit() and os.getsid(int(name)) == self.process.pid:
                    found.append(int(name))
            except OSError:                   # bu arada kapanmis
                pass
        return found

    @staticmethod
    def log_tail(lines=200):
        try:
            with open(LOG, errors='replace') as f:
                return ''.join(f.readlines()[-lines:])
        except OSError:
            return ''
