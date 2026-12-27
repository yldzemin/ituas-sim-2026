#!/usr/bin/env python3
"""
Su fizigi ayarlarini ROS parametresi olarak sunar; simulasyon calisirken degistirilebilir.

  ros2 param set /disturbance waves.height 0.3       dalga yuksekligi (m)
  ros2 param set /disturbance wind.speed 6.0         ruzgar (m/s)
  ros2 param set /disturbance force.lift false       tek bir kuvveti kapat
  ros2 param dump /disturbance                       butun ayarlar

Ayarlarin tamami ve anlamlari: src/hydro/Settings.hh. Kontrol panelinden yapilan degisiklikler de buraya yansir.

Eski adlar da gecerlidir: wave_gain, wave_period, wave_direction_deg, current_x, current_y
(dalga yuksekligi = 0.04 * wave_gain * wave_period^2, Pierson-Moskowitz spektrumu).
"""
import math
import signal
import threading
import time

import rclpy
from gz.msgs10.param_pb2 import Param
from gz.transport13 import Node as GzNode
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter

SET_TOPIC = '/ituas/physics/set'
SETTINGS_TOPIC = '/ituas/physics/settings'
BOOLEAN, DOUBLE = 4, 1                 # gz.msgs.Any turleri


def legacy_values(s):
    """Yeni ayarlardan eski parametre adlarinin degerleri"""
    speed, heading = s['current.speed'], math.radians(s['current.direction'])
    period = s['waves.period']
    return {'wave_gain': s['waves.height'] / (0.04 * period ** 2), 'wave_period': period,
            'wave_direction_deg': s['waves.direction'],
            'current_x': speed * math.cos(heading), 'current_y': speed * math.sin(heading)}


def from_legacy(old):
    """Eski parametrelerden yeni ayarlar"""
    return {'waves.height': 0.04 * old['wave_gain'] * old['wave_period'] ** 2,
            'waves.period': old['wave_period'], 'waves.direction': old['wave_direction_deg'],
            'current.speed': math.hypot(old['current_x'], old['current_y']),
            'current.direction': math.degrees(math.atan2(old['current_y'], old['current_x']))}


class Disturbance(Node):
    def __init__(self):
        super().__init__('disturbance')
        self.lock = threading.Lock()
        self.incoming = None           # Gazebo'dan gelen son ayarlar (baska is parcaciginda yazilir)
        self.settings = {}             # Gazebo'da gecerli oldugu bilinen ayarlar
        self.quiet = 0.0               # s, bizim son degisikligimize yanit gelene kadar eski degerler geri yazilmaz
        self.mirroring = False         # True iken parametre degisikligi Gazebo'dan geliyordur
        self.gz = GzNode()
        self.publisher = self.gz.advertise(SET_TOPIC, Param)
        self.gz.subscribe(Param, SETTINGS_TOPIC, self.on_settings)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.create_timer(0.1, self.mirror)
        self.get_logger().info('Gazebo bekleniyor...')

    # ------------------------------------------------------------ Gazebo -> ROS
    def on_settings(self, msg):
        values = {k: v.bool_value if v.type == BOOLEAN else v.double_value for k, v in msg.params.items()}
        with self.lock:
            self.incoming = values

    def mirror(self):
        with self.lock:
            values, self.incoming = self.incoming, None
        if not values or time.monotonic() < self.quiet:
            return
        self.mirroring = True
        try:
            first = not self.settings
            wanted = {**values, **legacy_values(values)}
            if first:
                # dynamic_typing: "3" (int) ya da "3.0" (float) fark etmesin
                self.declare_parameters('', [(k, v, ParameterDescriptor(dynamic_typing=True))
                                             for k, v in wanted.items()])
                self.get_logger().info(f'{len(values)} su fizigi ayari hazir: ros2 param dump /disturbance')
            else:
                changed = [k for k, v in wanted.items() if self.get_parameter(k).value != v]
                if changed:            # panelden degistirildi ya da Gazebo sinir disi degeri siniri asmayana cevirdi
                    self.set_parameters([Parameter(k, value=wanted[k]) for k in changed])
            self.settings = values
        finally:
            self.mirroring = False

    # ------------------------------------------------------------ ROS -> Gazebo
    def on_parameters(self, params):
        if self.mirroring:
            return SetParametersResult(successful=True)
        old = legacy_values(self.settings) if self.settings else {}
        update, legacy = {}, False
        for p in params:
            if p.name not in self.settings and p.name not in old:
                continue                                   # use_sim_time gibi ROS'un kendi parametreleri
            try:
                value = float(p.value)
            except (TypeError, ValueError):
                return SetParametersResult(successful=False, reason=f'{p.name} sayi olmali')
            if not math.isfinite(value):
                return SetParametersResult(successful=False, reason=f'{p.name} sonlu bir sayi olmali')
            if p.name in old:
                if p.name == 'wave_period' and value <= 0.0 or p.name == 'wave_gain' and value < 0.0:
                    return SetParametersResult(successful=False, reason=f'{p.name} negatif ya da sifir olamaz')
                old[p.name], legacy = value, True
            else:
                update[p.name] = value
        if legacy:
            update = {**from_legacy(old), **update}
        if update:
            msg = Param()
            for key, value in update.items():
                msg.params[key].type = DOUBLE
                msg.params[key].double_value = value
            self.publisher.publish(msg)
            self.quiet = time.monotonic() + 0.5
            self.get_logger().info(', '.join(f'{k} = {v:g}' for k, v in update.items()))
        return SetParametersResult(successful=True)


def main():
    rclpy.init()
    node = Disturbance()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():                 # kapanirken rcl kendi hatasini verebilir
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # launch kapanirken ikinci kez SIGINT gonderir
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
