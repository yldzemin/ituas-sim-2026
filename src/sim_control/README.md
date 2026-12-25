# sim_control

Simülasyonun kontrol paneli, hazır ayarları ve sensör kirlilikleri. Su fiziğinin kendisi [`water_physics`](../water_physics/README.md) paketindedir.

## Panel

```bash
ros2 run sim_control panel                       # panel; simülasyonu buradan başlatın
ros2 launch sim_files start_sim.launch.py panel:=true    # simülasyonla birlikte
```

- Soldaki sekmeden bir bölüm seçin, istediğiniz etkileri tikleyin. Ayarın üstüne gelince açıklaması görünür.
- Fizik ve sensör ayarları anında uygulanır. **Ortam** sekmesi simülasyon yeniden başlatılınca geçerli olur; panel bunu hatırlatır.
- Hazır ayar seçince ortam ve hava değişir. Tekneye ve bilgisayara ait ayarlar (ek yük, motor, direnç çarpanları, pencere) olduğu gibi kalır.
- **Kaydet…** yalnızca değiştirdiğiniz ayarları yazar. Dosya `config:=/yol/ayarim.yaml` ile de kullanılabilir:

  ```yaml
  aciklama: Akşam denemesi
  ayarlar:
    world.course: true
    wind.speed: 5.0
    lidar.noise.enabled: true
  ```

  Bu dosyayı `presets/` klasörüne koyup `colcon build` yaparsanız hazır ayar olarak listelenir.

## Sensör kirlilikleri

Gazebo'nun kusursuz verisi `/raw/...` konularına gelir. `sensors` node'u seçilen etkileri uygulayıp asıl konularda yayınlar. Hiçbiri açık değilken veri değiştirilmeden geçer.

| Sensör | Etkiler |
|---|---|
| Hava (lidar ve kameralar) | Sis, yağmur |
| Lidar | Su yansıması, su sıçraması, kirli lens, kayıp noktalar, mesafe gürültüsü, bağlantı gecikmesi ve kaybı |
| Kamera | Güneş parlaması, su damlaları, kirli lens, hareket bulanıklığı, netlik, pozlama, piksel gürültüsü, yırtılma, donma, bağlantı |
| Derinlik kamerası | Stereo hatası, boşluklar, bağlantı |
| IMU | Ölçüm gürültüsü, sıfır kayması, pusula hatası, motor titreşimi, bağlantı |
| GPS | Yavaş kayma, gürültü, sıçrama, kesinti, bağlantı |
| `/odom` | Konum kayması, gürültü, bağlantı |

`/tf` ve `/raw/...` her zaman gerçek değeri verir. IMU ve GPS'in teknedeki yeri tahminidir; gerçek yerlerini `sim_files/urdf/ship.urdf` içindeki `imu_joint` ve `gps_joint` satırlarından düzeltin.

## Kod yapısı

| Dosya | Sınıflar | Görevi |
|---|---|---|
| `parameters.py` | `Parameter`, `Group`, `Section`, `Catalog` | Ayarların yapı taşları: tür, sınır, birim, açıklama |
| `catalog.py` | `CATALOG` | 181 ayarın listesi. Panel, launch ve ayar dosyaları hep buradan okur |
| `config.py` | `SimulationConfig` | Doğrulama, dosyaya kaydetme, hazır ayarlar |
| `world.py` | `WorldBuilder`, `Environment`, `Pond`, `Course`, `RobotBuilder` | Seçimlerden Gazebo'nun world ve tekne dosyalarını üretir |
| `launcher.py` | `SimulationProcess` | Simülasyonu başlatır, durdurur, geride süreç bırakmaz |
| `gazebo.py` | `GazeboLink` | Çalışan simülasyondan okur, ayar gönderir |
| `sensors/effect.py` | `Effect`, `Wander`, `Episode` | Bütün bozucuların ortak temeli |
| `sensors/node.py` | `SensorNode`, `Channel` | Ham veriyi alır, bozucuları uygular, yayınlar |
| `panel/` | `Panel`, `LiveView`, `GroupBox` | Arayüz |

### Yeni sensör etkisi eklemek

`sensors/lidar.py` içinde bir sınıf yazın:

```python
class Interference(Effect):
    key = 'lidar.interference'
    title = 'Başka lidarın ışını'
    hint = 'Yakındaki ikinci bir lidardan gelen rastgele sahte mesafeler'
    parameters = (P('chance', 'Oran', 0.5, 0, 20, 0.1, '%'),)

    def apply(self, sample, world):
        hit = self.rng.random(sample.ranges.shape) < 0.01 * self['chance']
        sample.ranges[hit] = self.rng.uniform(sample.low, sample.high, hit.sum())
```

Sonra dosyanın sonundaki `EFFECTS` listesine ekleyin. Paneldeki tik kutusu, ROS parametresi (`/sensors lidar.interference.enabled`) ve ayar dosyası desteği kendiliğinden gelir.

### Yeni ortam eklemek

1. Modeli `sim_files/worlds/models/liman/` klasörüne koyun (`model.config` ve `model.sdf`).
2. `world.py` içinde sınıfını yazıp `ENVIRONMENTS` listesine ekleyin:

   ```python
   class Harbor(Environment):
       origin = (40.9700, 29.0300)               # enlem, boylam

       def build(self, world, config):
           world.add(xml('<include><uri>model://liman</uri></include>'))


   ENVIRONMENTS = {'acik_su': Environment, 'golet': Pond, 'liman': Harbor}
   ```
3. `catalog.py` içinde `world.environment` seçeneklerine `('liman', 'Liman')` ekleyin.

### Yeni fizik ayarı eklemek

`water_physics/src/hydro/Settings.hh` içine alanı ve `visit()` satırını, `catalog.py` içine aynı anahtarla bir `P(...)` ekleyin.

## Testler

```bash
colcon test --packages-select sim_control
colcon test-result --verbose
```

Derlemeden, daha hızlı: `python3 -m pytest src/sim_control/test`
