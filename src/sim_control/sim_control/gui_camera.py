"""Gazebo penceresinin kamerasini teknenin arkasina goturur: ros2 run sim_control gui_camera x y yaw"""
import math
import sys
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.gui_camera_pb2 import GUICamera
from gz.transport13 import Node

SERVICE = '/gui/move_to/pose'


def look(x, y, yaw, distance=5.0, height=2.6, pitch=0.42, timeout=60.0):
    """Pencere acilana kadar bekler; basarirsa True"""
    request = GUICamera()
    p, q = request.pose.position, request.pose.orientation
    p.x, p.y, p.z = x - distance * math.cos(yaw), y - distance * math.sin(yaw), height
    sp, cp, sy, cy = math.sin(pitch / 2), math.cos(pitch / 2), math.sin(yaw / 2), math.cos(yaw / 2)
    q.w, q.x, q.y, q.z = cp * cy, -sp * sy, sp * cy, cp * sy
    node, end = Node(), time.monotonic() + timeout
    while time.monotonic() < end:
        if SERVICE in node.service_list():
            ok, reply = node.request(SERVICE, request, GUICamera, Boolean, 2000)
            if ok and reply.data:
                return True
        time.sleep(0.5)
    return False


def main():
    x, y, yaw = (float(a) for a in sys.argv[1:4])
    if not look(x, y, yaw):
        print('Gazebo penceresi bulunamadı, kamera çevrilmedi', file=sys.stderr)


if __name__ == '__main__':
    main()
