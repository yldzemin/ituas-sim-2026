#!/usr/bin/env python3
"""
Bozucu etkiler: dalga ve su akintisi. Simulasyon calisirken degistirilebilir.

Dalga  -> VRX wavefield (/vrx/wavefield/parameters, gz.msgs.Param)
          Tekne govdesindeki VRX PolyhedraBuoyancyDrag elemanlari bunu kullanir.
Akinti -> Gazebo Hydrodynamics (/ocean_current, gz.msgs.Vector3d, dunya ekseninde m/s)

Calisirken degistirmek icin:
  ros2 param set /disturbance wave_gain 0.3
  ros2 param set /disturbance wave_period 4.0
  ros2 param set /disturbance wave_direction_deg 90.0
  ros2 param set /disturbance current_x 0.5
  ros2 param set /disturbance current_y -0.2
Hepsini gormek icin:
  ros2 param dump /disturbance

Ruzgar VRX USVWind ile world dosyasindan gelir ve calisirken degismez;
launch argumanlari: wind_speed, wind_dir, wind_gust.
"""
import math
import shutil
import subprocess

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult

WAVE_TOPIC = "/vrx/wavefield/parameters"
CURRENT_TOPIC = "/ocean_current"


class Disturbance(Node):
    def __init__(self):
        super().__init__("disturbance")
        # dynamic_typing: "3" (int) ya da "3.0" (float) fark etmesin
        dyn = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("wave_gain", 0.0, dyn)           # PM spektrum carpani, 0 = dalga yok
        self.declare_parameter("wave_period", 3.0, dyn)         # s, tepe periyodu
        self.declare_parameter("wave_direction_deg", 0.0, dyn)  # derece, dunya x ekseninden
        self.declare_parameter("wave_steepness", 0.0, dyn)      # 0 = sinuzoidal, >0 sivri tepeler
        self.declare_parameter("current_x", 0.0, dyn)           # m/s
        self.declare_parameter("current_y", 0.0, dyn)           # m/s

        self.gz = shutil.which("gz")
        if self.gz is None:
            self.get_logger().error("'gz' komutu bulunamadi; ROS/Gazebo ortami source edilmis mi?")
        self.procs = []
        self.dirty = True
        self.startup_left = 8   # ilk ~16 s her 2 s'de bir yayinla (gec yuklenen eklentiler icin)
        self.since_keepalive = 0.0

        self.add_on_set_parameters_callback(self.on_params)
        self.create_timer(0.25, self.fast_tick)
        self.create_timer(2.0, self.slow_tick)

    # ---------------------------------------------------------------- parametreler
    def on_params(self, params):
        for p in params:
            try:
                v = float(p.value)
            except (TypeError, ValueError):
                return SetParametersResult(successful=False, reason=f"{p.name} sayi olmali")
            if p.name == "wave_period" and v <= 0.0:
                return SetParametersResult(successful=False, reason="wave_period > 0 olmali")
            if p.name == "wave_gain" and v < 0.0:
                return SetParametersResult(successful=False, reason="wave_gain >= 0 olmali")
        self.dirty = True
        return SetParametersResult(successful=True)

    def val(self, name):
        return float(self.get_parameter(name).value)

    # ---------------------------------------------------------------- yayin
    def gz_pub(self, topic, msg_type, payload):
        if self.gz is None:
            return
        self.procs = [p for p in self.procs if p.poll() is None]
        if len(self.procs) > 6:
            return  # onceki komutlar hala calisiyor, yigilmasin
        self.procs.append(subprocess.Popen(
            [self.gz, "topic", "-t", topic, "-m", msg_type, "-p", payload],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))

    def publish_all(self, log=False):
        gain = self.val("wave_gain")
        period = self.val("wave_period")
        direction = math.radians(self.val("wave_direction_deg"))
        steep = self.val("wave_steepness")
        cx, cy = self.val("current_x"), self.val("current_y")

        def prm(key, v):
            return f'params {{ key: "{key}" value {{ type: DOUBLE double_value: {v:.6f} }} }}'

        wave = " ".join([prm("direction", direction), prm("gain", gain),
                         prm("period", period), prm("steepness", steep)])
        self.gz_pub(WAVE_TOPIC, "gz.msgs.Param", wave)
        self.gz_pub(CURRENT_TOPIC, "gz.msgs.Vector3d", f"x: {cx:.4f} y: {cy:.4f} z: 0.0")
        if log:
            self.get_logger().info(
                f"Dalga: gain={gain:.2f} periyot={period:.1f}s yon={self.val('wave_direction_deg'):.0f}deg "
                f"diklik={steep:.2f} | Akinti: x={cx:.2f} y={cy:.2f} m/s")

    def fast_tick(self):
        if self.dirty:
            self.dirty = False
            self.publish_all(log=True)

    def slow_tick(self):
        self.since_keepalive += 2.0
        if self.startup_left > 0:
            self.startup_left -= 1
            self.publish_all()
        elif self.since_keepalive >= 30.0:
            self.since_keepalive = 0.0
            self.publish_all()


def main():
    rclpy.init()
    node = Disturbance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
