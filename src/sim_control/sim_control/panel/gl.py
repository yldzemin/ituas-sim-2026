"""OpenGL ile ekran disina 3B cizim. Ek paket gerekmez: siniflar PyQt5'ten, islevler sistemin libGL'inden gelir"""
import ctypes
import math

import numpy as np
from PyQt5.QtGui import (QColor, QMatrix4x4, QOffscreenSurface, QOpenGLBuffer, QOpenGLContext, QOpenGLFramebufferObject,
                         QOpenGLFramebufferObjectFormat, QOpenGLShader, QOpenGLShaderProgram, QOpenGLTexture,
                         QSurfaceFormat, QVector4D)

POINTS, LINES, STRIP, TRIANGLES, PICTURE = 'points', 'lines', 'strip', 'triangles', 'picture'
MODES = {POINTS: 0x0000, LINES: 0x0001, STRIP: 0x0003, TRIANGLES: 0x0004, PICTURE: 0x0004}     # glDrawArrays
STAGES = {POINTS: 2, LINES: 0, STRIP: 0, TRIANGLES: 1, PICTURE: 3}                               # golgelendiricideki kol
COLOR_AND_DEPTH, DEPTH_TEST, BLEND, POINT_SPRITE, SHADER_POINT_SIZE = 0x4100, 0x0B71, 0x0BE2, 0x8861, 0x8642
SOURCE_ALPHA, REST = 0x0302, 0x0303
FLOAT, BYTE = 0x1406, 0x1401
VERTEX = np.dtype([('position', 'f4', 3), ('normal', 'f4', 3), ('color', 'u1', 4)])

VERTEX_SHADER = '''#version 120
attribute vec3 position;
attribute vec3 normal;                        // resimde: doku koordinati
attribute vec4 color;
uniform mat4 whole, model;
uniform vec4 tint;
uniform float size;
uniform int stage;
varying vec4 shade;
varying vec2 place;
void main() {
  gl_Position = whole * vec4(position, 1.0);
  gl_PointSize = size;
  float light = 1.0;
  vec3 n = mat3(model) * normal;
  if (stage == 1 && dot(n, n) > 0.0) light = 0.4 + 0.6 * abs(dot(normalize(n), normalize(vec3(0.35, 0.25, 0.9))));
  shade = vec4(color.rgb * tint.rgb * light, color.a * tint.a);
  place = normal.xy;
}'''
FRAGMENT_SHADER = '''#version 120
uniform int stage;
uniform sampler2D picture;
varying vec4 shade;
varying vec2 place;
void main() {
  gl_FragColor = shade;
  if (stage == 2 && length(gl_PointCoord - vec2(0.5)) > 0.5) discard;
  if (stage == 3) gl_FragColor = texture2D(picture, place) * shade;
}'''


class Shape:
    """Cizilecek koseler. Degismedikce ekran karti eldekini kullanir; matrix, color ve size her karede degisebilir

    matrix: kendi cercevesinden dunyaya; color: kose renkleriyle carpilir; size: nokta ya da cizgi kalinligi (piksel)
    """

    def __init__(self, kind, positions=(), normals=None, colors=None, color=(1, 1, 1, 1), size=1.0, matrix=None):
        self.kind, self.color, self.size = kind, color, size
        self.matrix = np.eye(4) if matrix is None else matrix
        self.picture = None                   # QImage, yalnizca PICTURE'da
        self.set(positions, normals, colors)

    def set(self, positions, normals=None, colors=None):
        """colors: (n, 3) ya da (n, 4), 0-255. Buyuk koordinatlar (UTM) titremesin diye ilk kose merkez alinir"""
        positions = np.asarray(positions, float).reshape(-1, 3)
        self.count = len(positions)
        self.origin = positions[0].copy() if self.count else np.zeros(3)
        self.data = np.zeros(self.count, VERTEX)
        self.data['position'] = positions - self.origin
        if normals is not None:
            self.data['normal'] = normals
        self.data['color'] = 255
        if colors is not None:
            colors = np.asarray(colors)
            self.data['color'][:, :colors.shape[1]] = colors
        self.changed = True

    def set_picture(self, image):
        self.picture, self.changed = image, True

    def placed(self):
        out = self.matrix.copy()
        out[:3, 3] += self.matrix[:3, :3] @ self.origin
        return out

    @property
    def clear(self):
        """Arkasi gorunur mu"""
        return self.color[3] < 1.0 or self.kind == PICTURE


def mesh(vertices, **options):
    """meshes.py'deki (n, 6) dizilerden"""
    return Shape(TRIANGLES, vertices[:, :3], vertices[:, 3:], **options)


class Eye:
    """Bakis: focus noktasinin cevresinde donen goz. anchor ve heading, izlenen teknenin yeri ve yonudur"""
    SIGHT = math.radians(45)

    def __init__(self):
        self.focus, self.distance = np.zeros(3), 14.0          # focus anchor'a gore
        self.yaw, self.pitch = math.radians(-125), math.radians(32)
        self.anchor, self.heading, self.flat = np.zeros(3), 0.0, False       # flat: perspektifsiz, tam ustten

    def center(self):
        c, s = math.cos(self.heading), math.sin(self.heading)
        x, y, z = self.focus
        return self.anchor + (c * x - s * y, s * x + c * y, z)

    def _axes(self):
        """(saga, yukari, goze dogru) birim vektorleri"""
        yaw = self.heading + (-math.pi / 2 if self.flat else self.yaw)
        pitch = math.pi / 2 if self.flat else self.pitch
        back = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch)])
        right = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
        return right, np.cross(back, right), back

    def matrix(self, width, height):
        """Dunyadan ekrana (kirpma uzayi) 4x4 matris"""
        right, up, back = self._axes()
        view = np.eye(4)
        view[:3, :3] = right, up, back
        view[:3, 3] = -view[:3, :3] @ (self.center() + self.distance * back)
        near, far = max(0.02, 0.01 * self.distance), 60 * self.distance + 200
        t = math.tan(self.SIGHT / 2)
        shape = np.zeros((4, 4))
        if self.flat:
            half = self.distance * t
            shape[0, 0], shape[1, 1] = height / width / half, 1 / half
            shape[2, 2], shape[2, 3], shape[3, 3] = -1 / far, 0.0, 1.0        # gozun arkasindakiler de gorunur
        else:
            shape[0, 0], shape[1, 1] = height / width / t, 1 / t
            shape[2, 2], shape[2, 3], shape[3, 2] = (far + near) / (near - far), 2 * far * near / (near - far), -1
        return shape @ view

    def project(self, points, width, height):
        """(n, 3) noktalarin ekrandaki yeri; gozun arkasindakiler nan"""
        points = np.asarray(points, float).reshape(-1, 3)
        out = np.column_stack((points, np.ones(len(points)))) @ self.matrix(width, height).T
        w = np.where(out[:, 3] > 1e-6, out[:, 3], np.nan)
        return np.column_stack(((out[:, 0] / w + 1) * width / 2, (1 - out[:, 1] / w) * height / 2))

    def ray(self, x, y, width, height):
        """Ekrandaki noktadan cikan isin: (baslangic, yon)"""
        right, up, back = self._axes()
        t = math.tan(self.SIGHT / 2) * 2 / height
        aside = (x - width / 2) * t * right + (height / 2 - y) * t * up
        eye = self.center() + self.distance * back
        return (eye + self.distance * aside, -back) if self.flat else (eye, aside - back)

    def turn(self, dx, dy):
        self.yaw -= 0.007 * dx
        self.pitch = max(math.radians(-89), min(math.radians(89.5), self.pitch + 0.007 * dy))

    def slide(self, dx, dy, height):
        """Fareyle tutulan nokta fareyle birlikte kayar"""
        right, up, _ = self._axes()
        self.look_at(self.center() + (-dx * right + dy * up) * 2 * self.distance * math.tan(self.SIGHT / 2) / height)

    def zoom(self, factor):
        self.distance = max(0.3, min(5000.0, self.distance * factor))

    def look_at(self, point):
        """Dunyadaki noktayi goruntunun ortasina alir"""
        c, s = math.cos(self.heading), math.sin(self.heading)
        x, y, z = np.asarray(point, float) - self.anchor
        self.focus = np.array([c * x + s * y, c * y - s * x, z])

    def ride(self, anchor, heading, still=False):
        """Bakis anchor ile birlikte tasinir. still: yalnizca izlenen degisti, goruntu oldugu yerde kalir"""
        center, yaw = self.center(), self.yaw + self.heading
        self.anchor, self.heading = np.asarray(anchor, float), heading
        if still:
            self.yaw = yaw - heading
            self.look_at(center)


class Renderer:
    """Sekilleri ekran karti uzerinde cizip QImage olarak verir. OpenGL yoksa kurulurken RuntimeError"""
    SAMPLES = 4

    def __init__(self):
        wanted = QSurfaceFormat()
        wanted.setVersion(2, 1)
        wanted.setProfile(QSurfaceFormat.CompatibilityProfile)
        wanted.setDepthBufferSize(24)
        self.context, self.surface, self.target = QOpenGLContext(), QOffscreenSurface(), None
        self.loaded = {}                      # Shape -> (QOpenGLBuffer, QOpenGLTexture ya da None)
        self.context.setFormat(wanted)
        if not self.context.create():
            raise RuntimeError('OpenGL bağlamı oluşturulamadı')
        self.surface.setFormat(self.context.format())
        self.surface.create()
        if not self.surface.isValid() or not self.context.makeCurrent(self.surface):
            raise RuntimeError('OpenGL yüzeyi oluşturulamadı')
        self.gl = ctypes.CDLL('libGL.so.1')
        self.gl.glClearColor.argtypes = [ctypes.c_float] * 4
        self.gl.glLineWidth.argtypes = [ctypes.c_float]
        self.program = QOpenGLShaderProgram()
        for kind, source in ((QOpenGLShader.Vertex, VERTEX_SHADER), (QOpenGLShader.Fragment, FRAGMENT_SHADER)):
            if not self.program.addShaderFromSourceCode(kind, source):
                raise RuntimeError(self.program.log())
        for i, name in enumerate(VERTEX.names):
            self.program.bindAttributeLocation(name, i)
        if not self.program.link():
            raise RuntimeError(self.program.log())
        self.context.doneCurrent()

    def render(self, width, height, eye, shapes, background, scale=1.0):
        """scale: yuksek cozunurluklu ekranda bir mantiksal pikselin kac piksel oldugu"""
        gl, whole = self.gl, eye.matrix(width, height)
        self.context.makeCurrent(self.surface)
        for shape in set(self.loaded) - set(shapes):           # artik cizilmeyen ekran kartinda yer tutmasin
            self._unload(shape)
        self._resize(max(1, round(width * scale)), max(1, round(height * scale)))
        self.target.bind()
        gl.glViewport(0, 0, self.target.width(), self.target.height())
        gl.glColorMask(1, 1, 1, 1)
        gl.glDepthMask(1)
        gl.glClearColor(*QColor(background).getRgbF())
        gl.glClear(COLOR_AND_DEPTH)
        gl.glColorMask(1, 1, 1, 0)            # saydam sekiller resmin kendisini saydam yapmasin
        for option in (DEPTH_TEST, BLEND, POINT_SPRITE, SHADER_POINT_SIZE):
            gl.glEnable(option)
        gl.glBlendFunc(SOURCE_ALPHA, REST)
        self.program.bind()
        for shape in sorted(shapes, key=lambda s: s.clear):    # saydamlar en son
            if shape.count:
                self._draw(shape, whole, scale)
        self.program.release()
        self.target.release()
        image = self.target.toImage()
        self.context.doneCurrent()
        image.setDevicePixelRatio(scale)
        return image

    def _resize(self, width, height):
        if self.target is None or (self.target.width(), self.target.height()) != (width, height):
            kind = QOpenGLFramebufferObjectFormat()
            kind.setSamples(self.SAMPLES)
            kind.setAttachment(QOpenGLFramebufferObject.CombinedDepthStencil)
            self.target = QOpenGLFramebufferObject(width, height, kind)

    def close(self):
        """Ekran kartindaki her seyi birakir; surec bitmeden cagrilmali"""
        self.context.makeCurrent(self.surface)
        for shape in list(self.loaded):
            self._unload(shape)
        self.target = None
        self.context.doneCurrent()

    def _load(self, shape):
        """Degistiyse ekran kartina yazar: (koseler, doku)"""
        buffer, texture = self.loaded.get(shape, (None, None))
        if buffer is not None and not shape.changed:
            return buffer, texture
        if buffer is None:
            buffer = QOpenGLBuffer(QOpenGLBuffer.VertexBuffer)
            buffer.create()
        buffer.bind()
        buffer.allocate(shape.data.tobytes(), shape.data.nbytes)
        buffer.release()
        if texture is not None:
            texture.destroy()
            texture = None
        if shape.picture is not None:
            texture = QOpenGLTexture(shape.picture, QOpenGLTexture.DontGenerateMipMaps)
            texture.setMinificationFilter(QOpenGLTexture.Linear)
            texture.setMagnificationFilter(QOpenGLTexture.Nearest)
            texture.setWrapMode(QOpenGLTexture.ClampToEdge)
        shape.changed = False
        self.loaded[shape] = buffer, texture
        return buffer, texture

    def _unload(self, shape):
        buffer, texture = self.loaded.pop(shape)
        buffer.destroy()
        if texture is not None:
            texture.destroy()

    def _draw(self, shape, whole, scale):
        gl, program, model = self.gl, self.program, shape.placed()
        buffer, texture = self._load(shape)
        if shape.kind == PICTURE:
            if texture is None:
                return
            texture.bind()
        program.setUniformValue('whole', QMatrix4x4(*(whole @ model).ravel()))
        program.setUniformValue('model', QMatrix4x4(*model.ravel()))
        program.setUniformValue('tint', QVector4D(*shape.color))
        program.setUniformValue('size', float(shape.size * scale))
        program.setUniformValue('stage', STAGES[shape.kind])
        gl.glDepthMask(0 if shape.clear else 1)
        gl.glLineWidth(shape.size * scale)
        buffer.bind()
        for i, (name, kind, count) in enumerate((('position', FLOAT, 3), ('normal', FLOAT, 3), ('color', BYTE, 4))):
            program.enableAttributeArray(i)
            program.setAttributeBuffer(i, kind, VERTEX.fields[name][1], count, VERTEX.itemsize)
        gl.glDrawArrays(MODES[shape.kind], 0, shape.count)
        buffer.release()
