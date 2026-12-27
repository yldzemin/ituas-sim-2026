"""Gazebo dosyalarinin yapi taslari"""
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass


@dataclass(frozen=True)
class Pose:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    @classmethod
    def degrees(cls, x, y, yaw=0.0):
        return cls(x, y, math.radians(yaw))

    def __mul__(self, other):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose(self.x + c * other.x - s * other.y, self.y + s * other.x + c * other.y, self.yaw + other.yaw)

    def local(self, x, y):
        """Dunyadaki noktanin bu eksenlerdeki yeri"""
        c, s, dx, dy = math.cos(self.yaw), math.sin(self.yaw), x - self.x, y - self.y
        return c * dx + s * dy, c * dy - s * dx

    def text(self, z=0.0):
        return f'{self.x:.4f} {self.y:.4f} {z:.4f} 0 0 {self.yaw:.6f}'


def xml(text):
    return ET.fromstring(text)


def screen(r, g, b):
    """Ekranda gorunen renk (0-255) -> Gazebo'nun bekledigi dogrusal renk (0-1). Cevrilmezse soluk cizilir"""
    return tuple(c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in (r / 255, g / 255, b / 255))


def material(color, shine=0.0):
    """color: dogrusal renk (0-1)"""
    rgb = ' '.join(f'{c:.3f}' for c in color)
    return f'''<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>
      <specular>{shine} {shine} {shine} 1</specular></material>'''


def picture(file):
    """Resimli, mat yuzey. file: worlds/models altindaki PNG"""
    return f'''<material><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal>
      <albedo_map>model://{file}</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr></material>'''


def box(name, pose, z, size, color):
    """Yerinden kimildamayan kutu; z: merkezin yuksekligi"""
    shape = f'<geometry><box><size>{" ".join(str(s) for s in size)}</size></box></geometry>'
    return xml(f'''<model name="{name}"><static>true</static><pose>{pose.text(z)}</pose>
      <link name="link"><collision name="c">{shape}</collision>
        <visual name="v">{shape}{material(color)}</visual></link></model>''')
