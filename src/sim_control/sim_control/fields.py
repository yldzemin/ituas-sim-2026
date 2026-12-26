"""Bir ROS mesajini duz alan listesine cevirir. Panel bunu agac ve grafik olarak gosterir"""
import math
from typing import NamedTuple, Optional

import numpy as np

from .geometry import euler

NUMBERS, MESSAGES = 8, 20                     # bundan uzun sayi dizileri ozetlenir, mesaj dizileri kesilir

# Birimi mesajin taniminda kesin olan alanlar; altindaki butun sayilar icin gecerlidir
UNITS = {
    ('geometry_msgs/Twist', 'linear'): 'm/s', ('geometry_msgs/Twist', 'angular'): 'rad/s',
    ('geometry_msgs/Accel', 'linear'): 'm/s²', ('geometry_msgs/Accel', 'angular'): 'rad/s²',
    ('geometry_msgs/Wrench', 'force'): 'N', ('geometry_msgs/Wrench', 'torque'): 'N·m',
    ('geometry_msgs/Pose', 'position'): 'm', ('geometry_msgs/Transform', 'translation'): 'm',
    ('sensor_msgs/Imu', 'angular_velocity'): 'rad/s', ('sensor_msgs/Imu', 'linear_acceleration'): 'm/s²',
    ('sensor_msgs/NavSatFix', 'latitude'): '°', ('sensor_msgs/NavSatFix', 'longitude'): '°',
    ('sensor_msgs/NavSatFix', 'altitude'): 'm', ('sensor_msgs/LaserScan', 'angle_min'): 'rad',
    ('sensor_msgs/LaserScan', 'angle_max'): 'rad', ('sensor_msgs/LaserScan', 'angle_increment'): 'rad',
    ('sensor_msgs/LaserScan', 'time_increment'): 's', ('sensor_msgs/LaserScan', 'scan_time'): 's',
    ('sensor_msgs/LaserScan', 'range_min'): 'm', ('sensor_msgs/LaserScan', 'range_max'): 'm',
    ('sensor_msgs/LaserScan', 'ranges'): 'm',
}


class Field(NamedTuple):
    text: str
    number: Optional[float] = None            # grafige konabiliyorsa degeri
    unit: str = ''


def read(message):
    """{('pose', 'pose', 'position', 'x'): Field(...), ...}, mesajdaki sirayla"""
    out = {}
    _walk(out, (), message, '')
    if () in out:                             # mesajin kendisi tek deger (Time)
        out[('değer',)] = out.pop(())
    return out


def digits(value, unit=''):
    if isinstance(value, int):
        return str(value)
    if 1e-9 < abs(value) < 5e-5:
        return f'{value:.1e}'
    if abs(value) >= 1e7:
        return f'{value:.6g}'
    return f'{value:.7f}' if unit == '°' else f'{value:.4f}'         # enlem ve boylamda 7 hane 1 cm'dir


def _walk(out, path, value, unit):
    if hasattr(value, 'get_fields_and_field_types'):
        kind = f'{type(value).__module__.split(".")[0]}/{type(value).__name__}'
        if kind in SPECIAL:
            SPECIAL[kind](out, path, value)
            return
        for name in value.get_fields_and_field_types():
            _walk(out, path + (name,), getattr(value, name), UNITS.get((kind, name), unit))
    elif isinstance(value, bool):
        out[path] = Field('evet' if value else 'hayır', float(value))
    elif isinstance(value, (int, float)):
        out[path] = _number(value, unit)
    elif isinstance(value, str):
        line = ' '.join(value[:400].split())
        out[path] = Field(line if len(value) <= 200 else f'{line[:200]}… ({len(value)} karakter)')
    elif isinstance(value, bytes):
        out[path] = Field(value.hex(' '))
    else:
        _array(out, path, value, unit)


def _number(value, unit):
    return Field(digits(value, unit) + (unit if unit == '°' else f' {unit}' if unit else ''), float(value), unit)


def _array(out, path, values, unit):
    if len(values) and hasattr(values[0], 'get_fields_and_field_types'):
        for i, value in enumerate(values[:MESSAGES]):
            _walk(out, path + (f'[{i}]',), value, unit)
        if len(values) > MESSAGES:
            out[path + ('…',)] = Field(f'{len(values) - MESSAGES} tane daha')
    elif len(values) == 0:
        out[path] = Field('boş')
    elif isinstance(values[0], (str, bytes)):
        out[path] = Field(f'{len(values)} metin: ' + ', '.join(str(v) for v in values[:MESSAGES]))
    elif getattr(values, 'typecode', '') in ('b', 'B'):
        out[path] = Field(f'{len(values)} bayt')
    elif len(values) <= NUMBERS:
        for i, value in enumerate(values.tolist() if hasattr(values, 'tolist') else values):
            _walk(out, path + (f'[{i}]',), value, unit)
    else:
        numbers = np.asarray(values, np.float64)
        finite = numbers[np.isfinite(numbers)]
        text = f'{numbers.size} değer'
        if finite.size:
            text += f', {digits(float(finite.min()))} … {digits(float(finite.max()))} {unit}'.rstrip()
        if finite.size < numbers.size:
            text += f', {numbers.size - finite.size} tanesi geçersiz'
        out[path] = Field(text)


def _time(out, path, value):
    seconds = value.sec + 1e-9 * value.nanosec
    out[path] = Field(f'{seconds:.3f} s', seconds, 's')


def _quaternion(out, path, q):
    # Yon ayri dursun: 0-360 derecelik olcegi, birkac derecelik egimin grafigini ezer
    for name, angle in zip((('eğim', 'yalpa'), ('eğim', 'baş-kıç'), ('yön',)), euler(q)):
        out[path + name] = Field(f'{math.degrees(angle):.2f}°', math.degrees(angle), '°')
    for name in ('x', 'y', 'z', 'w'):
        out[path + (name,)] = _number(getattr(q, name), '')


def _joints(out, path, message):
    _walk(out, path + ('header',), message.header, '')
    for kind in ('position', 'velocity', 'effort'):
        for name, value in zip(message.name, getattr(message, kind)):
            out[path + (kind, name)] = _number(value, '')


def _frames(out, path, message):
    """Ayri mesajlarda gelen cerceveler birbirinin yerine gecmesin diye siraya degil ada gore"""
    for t in message.transforms:
        _walk(out, path + (f'{t.header.frame_id} → {t.child_frame_id}',), t.transform, '')


SPECIAL = {
    'builtin_interfaces/Time': _time, 'builtin_interfaces/Duration': _time, 'geometry_msgs/Quaternion': _quaternion,
    'sensor_msgs/JointState': _joints, 'tf2_msgs/TFMessage': _frames,
}
