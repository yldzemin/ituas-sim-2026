"""URDF'teki gorunur parcalar: hangi cercevede, nerede, hangi renkte (Qt gerekmez)"""
import xml.etree.ElementTree as ET
from typing import NamedTuple

import numpy as np

from . import meshes
from .geometry import placed, turned


class Part(NamedTuple):
    frame: str
    matrix: np.ndarray                        # parcanin frame'e gore yeri ve olcegi
    vertices: np.ndarray                      # (n, 6), bkz. meshes.py
    color: tuple                              # r, g, b, a; 0-1


def numbers(element, name, default):
    text = element.get(name) if element is not None else None
    return [float(v) for v in text.split()] if text else list(default)


def read_robot(text):
    """robot_description metni -> ([Part], [sorun])"""
    try:
        root = ET.fromstring(text)
    except ET.ParseError as e:
        return [], [f'URDF okunamadı: {e}']
    shared = {m.get('name'): numbers(m.find('color'), 'rgba', ()) for m in root.findall('material')}
    parts, problems = [], []
    for link in root.findall('link'):
        for visual in link.findall('visual'):
            origin, material, shape = visual.find('origin'), visual.find('material'), visual.find('geometry/*')
            if shape is None:
                continue
            color = numbers(material.find('color'), 'rgba', ()) or shared.get(material.get('name')) if material is not None else ()
            try:
                vertices, scale = _geometry(shape)
            except ValueError as e:
                problems.append(str(e))
                continue
            place = placed(numbers(origin, 'xyz', (0, 0, 0)), turned(*numbers(origin, 'rpy', (0, 0, 0))), scale)
            parts.append(Part(link.get('name'), place, vertices, tuple(color or (0.7, 0.7, 0.7, 1.0))))
    return parts, problems


def _geometry(shape):
    """(koseler, olcek)"""
    if shape.tag == 'mesh':
        return meshes.load(shape.get('filename', '')), numbers(shape, 'scale', (1, 1, 1))
    if shape.tag == 'box':
        return meshes.BOX, numbers(shape, 'size', (1, 1, 1))
    diameter = 2 * float(shape.get('radius', 0.5))
    if shape.tag == 'cylinder':
        return meshes.CYLINDER, [diameter, diameter, float(shape.get('length', 1))]
    if shape.tag == 'sphere':
        return meshes.SPHERE, [diameter] * 3
    raise ValueError(f'"{shape.tag}" şekli gösterilemiyor')
