# sim_control

Simülasyonun kontrol paneli, hazır ayarları ve sensör kirlilikleri. Su fiziğinin kendisi [`water_physics`](../water_physics/README.md) paketindedir.

## Panel

```bash
ros2 run sim_control panel                       # panel; simülasyonu buradan başlatın
ros2 launch sim_files start_sim.launch.py panel:=true    # simülasyonla birlikte
```

Sol menüde dört başlık vardır: **Sim**, **Scripts**, **Topicler** ve **3B görünüm**. Açık pencereler, tikler ve yerleşim panel kapanınca saklanır (`~/.ros/ituas/panel.json`).

### Sim

- Başlığa tıklayınca bölümler açılıp kapanır. Bir bölüm seçin, istediğiniz etkileri tikleyin. Ayarın üstüne gelince açıklaması görünür.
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

### Scripts

`src/sim_files/basic_scripts` klasöründeki dosyaları listeler. Klasöre yeni dosya koyunca kendiliğinden görünür. Başka bir klasörü **Klasör ekle…** ile ekleyebilirsiniz.

| Dosya | Nasıl çalışır |
|---|---|
| `.py` | Doğrudan |
| `.sh` | Doğrudan |
| `.cpp` | Değiştiyse önce derlenir. `CMakeLists.txt`'e eklemek gerekmez, kullanılan paketler `#include` satırlarından bulunur |
| Paketlerdeki programlar | `ros2 run` gibi. Paketin kaynağı değiştiyse önce `colcon build` yapılır |

- Çıktı penceresi gerçek bir terminaldir: `wasd` gibi programlar tuşlara basınca çalışır, `Ctrl+C` durdurur. Kopyalama `Ctrl+Shift+C`, yapıştırma `Ctrl+Shift+V`.
- Aynı anda birden çok script çalışabilir. Pencereler Topicler sayfasındaki gibi dizilir.
- Alttaki satıra her komut yazılabilir, örneğin `ros2 topic echo /odom`.
- **Yeni…** tekneyi okuyup motorlara itki veren hazır bir Python örneği oluşturur. **Düzenle** dosyayı varsayılan düzenleyicide açar.
- **Durdur** programa `Ctrl+C` gönderir, 5 saniyede kapanmazsa zorla kapatır. Gazebo son itkiyi koruduğu için motorları durdurmak scriptin işidir; örnekte bu vardır.

### Topicler

Yayındaki bütün ROS 2 topiclerini ve hızlarını listeler, kendi node'larınızınkiler de görünür. Tiklenen her topic ayrı pencerede açılır. Pencereyi başlığından sürükleyip yan yana, alt alta ya da üst üste dizebilir, `⧉` düğmesiyle ayrı pencereye çıkarabilirsiniz.

| Topic | Görünüm |
|---|---|
| Kamera, derinlik kamerası | Canlı görüntü. Derinlikte fareyle üstüne gelince mesafe okunur |
| `/scan` | Yukarıdan bakış ve en yakın cisim. Fare tekerleği ölçeği değiştirir, fareyle üstüne gelince noktanın mesafesi okunur |
| `/odom`, `/gps/fix` | Gidilen yol |
| Diğerleri | Bütün alanlar ve grafikler |

- Başlıktaki liste düğmesi topicin bütün alanlarını açar. Sayının yanındaki tik, son 20 saniyesini grafiğe döker.
- Duraklatma düğmesi yalnızca o pencereyi dondurur. Grafikte fareyle gezince o andaki değerler okunur.
- `/raw/...` topicleri sensörün bozulmamış hâlidir. `/scan` ile `/raw/scan`'i yan yana açınca kirliliğin etkisi görünür.
- **yayıncı yok**, o topice kimsenin veri göndermediğini gösterir. Motor komutlarında siz ya da kodunuz komut verene kadar normaldir.

### 3B görünüm

RViz2'nin yaptığı işi panelin içinde yapar. Soldaki listeden görmek istediklerinizi tikleyin; seçilenin renk ve boyut gibi ayarları listenin altındadır.

| Katman | Mesaj türü |
|---|---|
| Izgara, çerçeveler (TF), tekne modeli | `/tf`, `/robot_description` |
| Lidar ve nokta bulutu | `LaserScan`, `PointCloud2`. **Birikme** ile eski noktalar ekranda kalır |
| Kamera | `Image`, `CompressedImage`. Derinlik görüntüsü nokta bulutuna çevrilir |
| Yol ve konum | `Odometry`, `Path`, `PoseStamped`, `PoseArray`, `PointStamped` |
| Harita ve işaretler | `OccupancyGrid`, `Marker`, `MarkerArray`, `PolygonStamped` |

- Sol tuş döndürür, `Shift` + sol tuş ya da orta tuş kaydırır, tekerlek ya da sağ tuş yakınlaştırır. Çift tıklanan yer ortaya gelir.
- **Hedef ver** seçiliyken bir yere basıp bakılacak yöne sürükleyin: `/goal_pose` topicine `PoseStamped` yayınlanır. Kodunuz bu topici dinleyerek hedefi alabilir.
- **Ölç** su yüzeyindeki iki nokta arasındaki uzaklığı verir.
- **Sabit çerçeve** RViz'deki *Fixed Frame*'dir. Otomatikte `odom` seçilir; `base_link` seçilirse dünya teknenin etrafında döner.
- Bir katmanda **sorun var** yazıyorsa üstüne tıklayın, nedeni altta yazar (örneğin eksik TF).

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
| `launcher.py` | `Session`, `SimulationProcess` | Programları başlatır, durdurur, geride süreç bırakmaz |
| `gazebo.py` | `GazeboLink` | Çalışan simülasyondan okur, ayar gönderir |
| `ros_topics.py` | `TopicMonitor`, `Topic`, `Reader` | ROS 2 topiclerini bulur, dinler, hızlarını ölçer, yayın yapar |
| `fields.py` | `Field`, `read` | Herhangi bir ROS mesajını alan listesine çevirir |
| `scripts.py` | `Script`, `PythonScript`, `CppScript`, `Program`, `ScriptCatalog` | Çalıştırılabilir dosyaları bulur, nasıl çalıştırılacaklarını bilir |
| `terminal.py` | `TerminalProcess`, `Screen` | Programı sözde terminalde çalıştırır, çıktısını satırlara çevirir |
| `frames.py`, `geometry.py` | `Frames` | Hangi parça nerede (TF), dönüş hesapları |
| `robot.py`, `meshes.py` | `Part`, `read_robot` | URDF ile STL, OBJ ve DAE modellerini okur |
| `sensors/effect.py` | `Effect`, `Wander`, `Episode` | Bütün bozucuların ortak temeli |
| `sensors/node.py` | `SensorNode`, `Channel` | Ham veriyi alır, bozucuları uygular, yayınlar |
| `panel/app.py` | `Panel`, `Menu`, `SectionPage` | Pencere ve sol menü |
| `panel/scripts.py`, `console.py` | `ScriptsPage`, `Console` | Scripts sayfası |
| `panel/topics.py`, `desk.py` | `TopicsPage`, `TopicPane`, `Desk` | Topicler sayfası ve sürüklenen pencereler |
| `panel/views.py` | `View`, `ImageView`, `ScanView`, `TrackView`, `Chart` | Topiclerin görsel hâli |
| `panel/scene.py`, `gl.py` | `ScenePage`, `SceneView`, `Renderer`, `Eye` | 3B sayfası, OpenGL çizimi ve bakış |
| `panel/layers.py` | `Layer`, `TopicLayer`, `ScanLayer`, `MarkerLayer`… | 3B görünümün katmanları |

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

### Topicler sayfasına yeni görünüm eklemek

Listede olmayan mesaj türlerinin alanları ve grafikleri zaten görünür. Özel bir çizim isterseniz `panel/views.py` içinde bir sınıf yazıp `VIEWS` listesine ekleyin:

```python
class BatteryView(View):
    level = 0.0

    def feed(self, stamp, message):
        self.level = message.percentage

    def paint(self, g):
        g.fillRect(QRectF(10, 10, (self.width() - 20) * self.level, 40), SERIES[0])
        self.caption(g, f'Batarya %{100 * self.level:.0f}')


VIEWS = {..., 'sensor_msgs/msg/BatteryState': BatteryView}
```

### 3B görünüme yeni katman eklemek

`panel/layers.py` içinde bir sınıf yazıp `LAYERS` listesine ekleyin. Liste, tik kutusu, ayarlar ve TF dönüşümü kendiliğinden gelir:

```python
class RangeLayer(TopicLayer):
    TITLE, GROUP = 'Mesafe sensörü', RANGING
    SETTINGS = (COLOR,)

    def show(self, arrived, message, matrix):         # matrix: sensörün çerçevesinden dünyaya
        ends = [(0, 0, 0), (message.range, 0, 0)]
        self.shapes = [Shape(LINES, ends, matrix=matrix, color=rgba(self.settings['color']), size=3)]


LAYERS = {..., 'sensor_msgs/msg/Range': RangeLayer}
```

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
