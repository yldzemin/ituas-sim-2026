"""Kaydi baska programlarin acabilecegi dosyalara cevirir: her olcum topici bir CSV, her kamera bir MP4"""
import os
import time

import cv2
import numpy as np

from . import images

CAMERAS = ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage')


def file_name(topic):
    return topic.strip('/').replace('/', '_')


def export(recording, folder):
    """Yuklenmis kaydi folder'a yazar (uretec): (yazilan dosya, ne kadari bitti)"""
    os.makedirs(folder, exist_ok=True)
    for name, channel in recording.channels.items():
        if channel.type in CAMERAS and channel.message is not None:
            path = os.path.join(folder, file_name(name.removesuffix('/compressed')) + '.mp4')
            yield from ((path, share) for share in _video(recording, channel, path))
        elif channel.measured:
            path = os.path.join(folder, file_name(name) + '.csv')
            if channel.series is None:
                yield from ((path, 0.5 * share) for share in recording.read_series(name))
            if channel.series:
                yield from ((path, 0.5 + 0.5 * share) for share in _table(channel, path))


def _number(value, unit):
    if value != value:                        # alan bu mesajda yok ya da olcum gecersiz
        return ''
    return f'{value:.6f}' if unit == 's' else f'{value:.10g}'


def _table(channel, path):
    """saat: sistem saati, saniye: kaydin basindan beri"""
    units = [unit for unit, _ in channel.series.values()]
    names = ['.'.join(p) + (f' [{u}]' if u else '') for p, u in zip(channel.series, units)]
    rows = np.column_stack([values for _, values in channel.series.values()])
    with open(path, 'w', encoding='utf-8') as f:
        print('saat', 'saniye', *names, sep=',', file=f)
        for i, (moment, row) in enumerate(zip(channel.moments.tolist(), rows.tolist())):
            clock = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(moment // 10**9))
            print(f'{clock}.{moment // 10**6 % 1000:03d}', f'{channel.stamps[i]:.3f}', *map(_number, row, units),
                  sep=',', file=f)
            if i % 200 == 199:
                yield (i + 1) / len(rows)


def _video(recording, channel, path):
    """Sabit hizli video: kare gec geldiyse onceki yinelenir, boylece sure gercektekiyle ayni kalir"""
    first, last = channel.stamps[0], channel.stamps[-1]
    rate = min(60, max(1, round((len(channel.stamps) - 1) / max(last - first, 1e-9)))) if last > first else 1
    writer, picture, shown, count = None, None, -1, int((last - first) * rate) + 1
    for k in range(count):
        index = channel.upto(first + k / rate + 1e-9) - 1
        if index != shown:
            shown, pixels = index, images.rgb(recording.message(channel, index))
            if pixels is None:                # derinlik goruntusu ya da bilinmeyen bir kodlama
                return
            pixels = cv2.cvtColor(pixels[:pixels.shape[0] // 2 * 2, :pixels.shape[1] // 2 * 2], cv2.COLOR_RGB2BGR)
            picture = pixels if picture is None else cv2.resize(pixels, picture.shape[1::-1])
        if writer is None:
            writer = _writer(path, rate, picture.shape[1::-1])
        writer.write(picture)
        if k % 5 == 4:
            yield (k + 1) / count
    writer.release()


def _writer(path, rate, size):
    for code in ('avc1', 'mp4v'):             # H.264 her yerde acilir; kodlayicisi kurulu degilse MPEG-4
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*code), rate, size)
        if writer.isOpened():
            return writer
    raise ValueError(f'{path} yazılamadı: OpenCV video desteği yok')
