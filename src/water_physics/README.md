# water_physics

ITUAS su fizigi paketi.

| Dosya | Ne yapar | Kaynak |
|---|---|---|
| src/Wavefield.* | Dalga alani (Pierson-Moskowitz / Gerstner) | VRX |
| src/PolyhedraBuoyancyDrag.*, PolyhedronVolume.*, ShapeVolume.* | Dalgali su yuzeyine gore kaldirma kuvveti | VRX |
| src/USVWind.* | Ruzgar (ani esintili) | VRX |
| src/WaveVisual.* + models/coast_waves | Hareketli su yuzeyi gorseli | VRX |
| scripts/disturbance_node.py | Dalga ve akintiyi calisirken degistirir | ITUAS |
| tools/hull_collision.py | STL'den collision ve kaldirma kutulari uretir | ITUAS |

VRX dosyalari https://github.com/osrf/vrx (jazzy dali, commit 7609d1bd) adresinden
degistirilmeden alinmistir ve Apache License 2.0 ile lisanslidir (bkz. LICENSE).

Calisirken:
    ros2 param set /disturbance wave_gain 0.3
    ros2 param set /disturbance current_x 0.5
