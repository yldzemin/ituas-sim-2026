"""Hangi sensorde hangi bozucular var, panelde hangi sekmede gorunur"""
from ..parameters import Group, Parameter
from . import camera, lidar, navigation, weather
from .weather import WeatherEffect

EFFECTS = {
    'lidar': lidar.EFFECTS,
    'camera': camera.EFFECTS,
    'depth': camera.DEPTH_EFFECTS,
    'imu': navigation.IMU_EFFECTS,
    'gps': navigation.GPS_EFFECTS,
    'odom': navigation.ODOM_EFFECTS,
}


# Yer istasyonu bozucu degildir; sensor dugumu onun yerine /ground_station/... yayinlar
RADIO = Group('Yer istasyonu bağlantısı', (
    Parameter('radio.autonomous', 'Otonom mod', True, hint='Kapalı: elle sürüş. /ground_station/autonomous topicinden yayınlanır'),
), 'radio.link', True, 'Kapatınca telsiz kopmuş olur: /ground_station/heartbeat kesilir. Njord, 60 saniye bağlantısız '
                       'kalan teknenin kendiliğinden durmasını ister')


def sections():
    """(baslik, gruplar, aciklama); hava durumunun kendi sekmesi vardir"""
    def groups(sensor):
        return tuple(e.group() for e in EFFECTS[sensor] if not issubclass(e, WeatherEffect))
    return (
        ('Hava', weather.GROUPS, 'Sis ve yağmur sensörleri etkiler; Gazebo penceresinde görünmez.'),
        ('Lidar', groups('lidar'), ''),
        ('Kamera', groups('camera'), ''),
        ('Derinlik kamerası', groups('depth'), 'Kamera, Ortam sekmesinden takılır.'),
        ('IMU ve GPS', groups('imu') + groups('gps'), ''),
        ('Konum (/odom)', groups('odom'), ''),
        ('Telsiz', (RADIO,), 'Tekne kodunuzun bu topicleri dinleyip dinlemediğini denemek için; simülasyon motorlara karışmaz.'),
    )
