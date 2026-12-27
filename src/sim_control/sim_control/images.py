"""Goruntu mesajlarini piksellere cevirir. Panel ve kayit kullanir, Qt gerekmez"""
import cv2
import numpy as np

# kodlama -> (kanal sayisi, RGB'ye cevirme)
COLORS = {'rgb8': (3, None), 'bgr8': (3, cv2.COLOR_BGR2RGB), '8UC3': (3, cv2.COLOR_BGR2RGB),
          'rgba8': (4, cv2.COLOR_RGBA2RGB), 'bgra8': (4, cv2.COLOR_BGRA2RGB),
          'mono8': (1, cv2.COLOR_GRAY2RGB), '8UC1': (1, cv2.COLOR_GRAY2RGB)}
DEPTHS = {'32FC1': (np.float32, 1.0), '16UC1': (np.uint16, 0.001)}           # tur, metreye carpani


def _rows(message, kind, channels):
    """Satir sonundaki doldurma baytlari atilmis (yukseklik, genislik, kanal) dizi"""
    order = np.dtype(kind).newbyteorder('>' if message.is_bigendian else '<')
    rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
    rows = np.ascontiguousarray(rows[:, :message.width * channels * order.itemsize])
    return rows.view(order).reshape(message.height, message.width, channels)


def rgb(message):
    """Image ya da CompressedImage'in (yukseklik, genislik, 3) RGB pikselleri; renkli degilse None"""
    if not hasattr(message, 'encoding'):
        pixels = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
        return None if pixels is None else cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)
    if message.encoding not in COLORS:
        return None
    channels, convert = COLORS[message.encoding]
    pixels = _rows(message, np.uint8, channels)
    return pixels if convert is None else cv2.cvtColor(pixels, convert)


def depth(message):
    """Derinlik goruntusunun uzakliklari, m; olculemeyen yerler nan"""
    kind, scale = DEPTHS[message.encoding]
    out = _rows(message, kind, 1)[:, :, 0].astype(np.float32) * scale
    return np.where(np.isfinite(out) & (out > 0.0), out, np.nan)


def jpeg(pixels, quality=90):
    """RGB piksellerin JPEG baytlari"""
    good, data = cv2.imencode('.jpg', cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR), (cv2.IMWRITE_JPEG_QUALITY, quality))
    if not good:
        raise ValueError('görüntü JPEG yapılamadı')
    return data.tobytes()
