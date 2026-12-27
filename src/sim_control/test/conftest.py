"""Testler: colcon test --packages-select sim_control   ya da   python3 -m pytest src/sim_control/test"""
import atexit
import os
import shutil
import sys
import tempfile
import time
import traceback

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCES = os.path.dirname(os.path.dirname(HERE))              # .../src
sys.path.insert(0, os.path.dirname(HERE))                     # derlemeden de calissin
os.environ['ROS_DOMAIN_ID'] = str(1 + os.getpid() % 100)      # acik bir simulasyonun topicleri karismasin
os.environ['GZ_PARTITION'] = f'ituas_test_{os.getpid()}'
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
os.environ['HOME'] = tempfile.mkdtemp(prefix='ituas_test_')    # kullanicinin ayarlarina ve duzenine dokunmasin
atexit.register(shutil.rmtree, os.environ['HOME'], ignore_errors=True)


@pytest.fixture(scope='session')
def qt():
    widgets = pytest.importorskip('PyQt5.QtWidgets')
    return widgets.QApplication.instance() or widgets.QApplication([])


@pytest.fixture
def no_errors(monkeypatch, capfd):
    """Qt'nin cagirdigi koddaki hata testi durdurmaz, yalnizca yazilir; yazilanlara sonda bakilir"""
    monkeypatch.setattr(sys, 'excepthook', lambda *error: traceback.print_exception(*error))
    yield
    assert 'Error' not in capfd.readouterr().err


def until(condition, seconds=10.0, step=lambda: time.sleep(0.05)):
    """condition dogru olana kadar step'i yineler; sonucunu verir"""
    end = time.monotonic() + seconds
    while not condition() and time.monotonic() < end:
        step()
    return condition()


def write_log(path, messages):
    """Gercek bir ROS 2 kaydi yazar. messages: (an, topic, mesaj)"""
    from rclpy.serialization import serialize_message
    from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
    writer, known = SequentialWriter(), set()
    writer.open(StorageOptions(uri=str(path), storage_id='mcap'), ConverterOptions('', ''))
    for stamp, name, message in messages:
        if name not in known:
            kind = f'{type(message).__module__.split(".")[0]}/msg/{type(message).__name__}'
            writer.create_topic(TopicMetadata(id=len(known), name=name, type=kind, serialization_format='cdr'))
            known.add(name)
        writer.write(name, serialize_message(message), 1_800_000_000_000_000_000 + round(stamp * 1e9))
    writer.close()
    return str(path)


class FakeReader:
    def __init__(self, monitor, name):
        self.name, self.monitor, self.waiting = name, monitor, []

    def take(self):
        waiting, self.waiting = self.waiting, []
        return waiting

    def close(self):
        self.monitor.readers.remove(self)


class FakeMonitor:
    """TopicMonitor'un ROS'suz hali: say() ile yayin yapilir, panelin yayinladiklari sent'te birikir"""
    error, listening, live, flowing, epoch = '', False, True, True, 0
    now = since = staticmethod(time.monotonic)

    def __init__(self, messages=()):
        self.last, self.readers, self.sent = {}, [], []
        for name, message in dict(messages).items():
            self.say(name, message)

    def say(self, name, message):
        self.last[name] = time.monotonic(), message
        for reader in self.readers:
            if reader.name == name:
                reader.waiting.append(self.last[name])

    def topics(self):
        from sim_control.ros_topics import TopicStatus
        return [TopicStatus(name, f'{type(m).__module__.split(".")[0]}/msg/{type(m).__name__}', True, ('robot',), (),
                            10.0, 100.0, 0.0) for name, (_, m) in sorted(self.last.items())]

    def reader(self, name, whole=False):
        reader = FakeReader(self, name)
        reader.waiting += [self.last[name]] if name in self.last else []
        self.readers.append(reader)
        return reader

    def advertise(self, name, kind):
        pass

    def publish(self, name, message):
        self.sent.append((name, message))

    def open(self):
        pass

    def close(self):
        pass
