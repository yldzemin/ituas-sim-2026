"""Konum ve donus hesaplari"""
import math

import numpy as np

EARTH = 6378137.0                             # m, WGS84 yaricapi
FLATNESS = 6.69437999014e-3                   # WGS84 dis merkezliginin karesi


def gps(origin, x, y):
    """Orijinden x m dogu, y m kuzeydeki noktanin enlem ve boylami (birkac km icinde gecerli)"""
    lat, lon = origin
    w = 1 - FLATNESS * math.sin(math.radians(lat)) ** 2
    return (lat + math.degrees(y / (EARTH * (1 - FLATNESS) / w ** 1.5)),
            lon + math.degrees(x / (EARTH / math.sqrt(w) * math.cos(math.radians(lat)))))


def euler(q):
    """Quaternion -> (yalpa, baskic, yon), radyan"""
    return (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2)),
            math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))),
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))


def rotation(q):
    """Quaternion -> 3x3 donus matrisi. Birim uzunlukta degilse duzeltir, sifirsa donus yok sayar"""
    x, y, z, w = q.x, q.y, q.z, q.w
    length = x * x + y * y + z * z + w * w
    s = 2.0 / length if length > 1e-12 else 0.0
    return np.array([[1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
                     [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
                     [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]])


def turned(roll, pitch, yaw):
    """URDF'teki rpy -> 3x3 donus matrisi"""
    (a, b, c), (d, e, f) = np.cos((roll, pitch, yaw)), np.sin((roll, pitch, yaw))
    return np.array([[c * b, c * e * d - f * a, c * e * a + f * d],
                     [f * b, f * e * d + c * a, f * e * a - c * d],
                     [-e, b * d, b * a]])


def placed(position, turn=None, scale=None):
    """4x4 matris: once olcekler, sonra dondurur, sonra position'a tasir"""
    out = np.eye(4)
    if turn is not None:
        out[:3, :3] = turn
    if scale is not None:
        out[:3, :3] = out[:3, :3] * scale
    out[:3, 3] = position
    return out


def pose_matrix(pose, scale=None):
    """geometry_msgs/Pose -> 4x4 matris"""
    p = pose.position
    return placed((p.x, p.y, p.z), rotation(pose.orientation), scale)


def moved(matrix, points):
    """(n, 3) noktalari 4x4 matrisle tasir"""
    return points @ matrix[:3, :3].T + matrix[:3, 3]
