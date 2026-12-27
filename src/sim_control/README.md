# sim_control

Simülasyonun kontrol paneli, hazır ayarları ve sensör kirlilikleri. Su fiziğinin kendisi [`water_physics`](../water_physics/README.md) paketindedir.

## Panel

```bash
ros2 run sim_control panel                       # panel; simülasyonu buradan başlatın
ros2 launch sim_files start_sim.launch.py panel:=true    # simülasyonla birlikte
```

Sol menüde altı başlık vardır: **Sim**, **Scripts**, **Topicler**, **3B görünüm**, **Hakem** ve **Kayıtlar**. Açık pencereler, tikler ve yerleşim panel kapanınca saklanır (`~/.ros/ituas/panel.json`).

### Sim

- Başlığa tıklayınca bölümler açılıp kapanır. Bir bölüm seçin, istediğiniz etkileri tikleyin. Ayarın üstüne gelince açıklaması görünür.
- Fizik ve sensör ayarları anında uygulanır. **Ortam** ve **Parkurlar** sekmeleri simülasyon yeniden başlatılınca geçerli olur; panel bunu hatırlatır.
- Hazır ayar seçince ortam ve hava değişir. Tekneye ve bilgisayara ait ayarlar (ek yük, motor, direnç çarpanları, pencere) olduğu gibi kalır. Seçtiğiniz parkur da kalır, hazır ayar parkursuz değilse.
- **Acil durdur** (üst çubuk) motorların enerjisini keser, yeniden basınca geri verir.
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

### Hakem

**Sim → Parkurlar**'dan seçilen parkurda koşuyu puanlar. Simülasyon panelden de terminalden de açılmış olabilir; sayfa açık değilken de sayar.

- **Harita:** Geçilen kapılar kalın yeşil, kalanlar kesik çizgidir. Çarpmalar ve parkurdan çıkışlar çarpıyla işaretlenir. Tekerlek yakınlaştırır, sürükleyince kayar, çift tıklayınca tamamı görünür; şamandıranın üstüne gelince adı, boş yerde `/odom` konumu, enlem ve boylam yazar. GPS noktaları baklava biçimindedir.
- **Çizelge:** Ölçülen değer ve puanı. Satırın üstüne gelince neye göre ölçüldüğü görünür. **jüri** yazanları simülasyon ölçemez, `–` puanın görev bitince belli olacağını gösterir.
- **Süre** motorlar ilk döndüğünde başlar.
- **Yeni deneme** dünyayı başa alır. Tekne başa her dönüşünde yeni bir deneme açılır, eskilerin sonucu listede kalır.
- Çarpmalar `/raw/contacts` topicinden sayılır. Bu topic gelmiyorsa sayfa çarpmaların sayılamadığını yazar.

Puanlama yarışmaların kurallarındandır: TEKNOFEST 2026 şartnamesi (5.5.3, 5.5.4), Njord 2026 puan çizelgesi, ICMTC 2026 kural kitabı. Kuralların sayı vermediği yerlerde şu sınırları biz seçtik:

| Sınır | Değer | Yeri |
|---|---|---|
| GPS noktasına ulaşma | 2 m yakınından geçmek | `judge.py`, `Point` |
| Aynı çarpma sayılan ara | 2 s | `judge.py`, `Hit` |
| Kapı kenarında ve parkur sınırında pay | 0,3 m | `judge.py`, `Gate`, `Border` |
| Devrilme | 1 s ters durmak | `judge.py`, `Judge` |
| Norveç: güvenli mesafe | Şamandıraya 0,5 m, engel tekneye 2 m | `rules/njord.py` |
| Norveç: rotada kalma, kapının ortası | En çok 2,5 m sapma, ortalama 0,75 m | `rules/njord.py` |
| Norveç: yol aramadan ilerleme | En çok 5 s duruş | `rules/njord.py` |
| Norveç: yanaşma | Yerin içinde 0,5 m/s, düz yolun 1,25 katı, paralelde 15° | `rules/njord.py` |

Norveç'te bitmeyen görev 0 puan alır.

### Kayıtlar

Yayındaki bütün topicleri (sensörler, kamera, teknenin hareketi, motor komutları, kendi node'larınızınkiler) diske yazar ve sonradan izletir.

- Üstteki **● Kayıt** düğmesi hangi sayfada olursanız olun kaydı başlatır ve bitirir. **Simülasyonla birlikte** tikliyse **Başlat** kaydı da başlatır, simülasyon kapanınca kayıt biter.
- Kayıtlar `~/.ros/ituas/kayitlar/` altında, adını sistem saatinden alan klasörlerdedir. Klasörün adını değiştirirseniz listede o ad görünür. Yanında simülasyonun ayarları da saklanır: hangi parkur, dalga ve rüzgârda alındığı listede yazar.
- Kamera JPEG olarak yazılır, kamerayla birlikte dakikada yaklaşık 70 MB, kamerasız 4 MB tutar. Derinlik görüntüsü ve nokta bulutu istenirse eklenir. Bozulmamış kamera (`/raw/...` görüntüleri) yazılmaz.
- Diskte 1 GB'tan az yer kalınca kayıt kendiliğinden biter. Bilgisayar kapanırsa o ana kadar yazılanlar açılırken kurtarılır.

Bir kaydı çift tıklayınca açılır:

| Sekme | İçinde ne var |
|---|---|
| **Grafikler** | Bütün ölçümlerin baştan sona grafiği. Tekerlek yakınlaştırır, sürükleyince kayar, tıklanan ana gidilir, çift tıklayınca tamamı görünür |
| **Topicler**, **3B görünüm** | Canlıdaki sayfaların aynısı, o anı gösterir |
| **Hakem** | Koşunun puanı. Listeden bir olaya tıklayınca kayıt o ana gider. Parkurda alınmamış kayıtlarda görünmez |

Alttaki çubuk kaydı oynatır, duraklatır (`Boşluk`) ve istenen ana götürür. **Dışa aktar** ölçümleri `.csv`, kamerayı `.mp4` olarak kaydın klasörüne yazar.

Biçim standart ROS 2 kaydıdır (rosbag2, mcap): `ros2 bag play`, PlotJuggler ve Foxglove da açar. Tersi de geçerlidir, gerçek teknede `ros2 bag record -a` ile alınan kayıt **Başka yerden aç…** ile panelde izlenir. Kaydedici panelsiz de çalışır:

```bash
ros2 run sim_control record                 # Ctrl+C ile biter; --no-camera, --clouds, -o klasör
```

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
| `catalog.py` | `CATALOG` | 198 ayarın listesi. Panel, launch ve ayar dosyaları hep buradan okur |
| `config.py` | `SimulationConfig` | Doğrulama, dosyaya kaydetme, hazır ayarlar |
| `world.py` | `WorldBuilder`, `Environment`, `Pond`, `RobotBuilder` | Seçimlerden Gazebo'nun world ve tekne dosyalarını üretir |
| `course.py` | `Course`, `Icmtc`, `Njord`, `Teknofest`, `Buoy` | Parkurlar ve şamandıra türleri |
| `judge.py` | `Judge`, `Referee`, `Gate`, `Border`, `Hit` | Hakem: kapı, çarpma, çıkma, süre. `Referee` ROS mesajlarını ona çevirir |
| `rules/` | `TeknofestJudge`, `NjordJudge`, `GateJudge`… | Her yarışmanın puanlaması |
| `sdf.py` | `Pose` | Konum hesabı ve Gazebo dosyalarının yapı taşları |
| `batch.py` | `launch`, `attempt`, `summary` | Bir scripti farklı yerleşimlerde art arda dener, hakemin puanlarını toplar |
| `launcher.py` | `Session`, `SimulationProcess`, `RecorderProcess` | Programları başlatır, durdurur, geride süreç bırakmaz |
| `gazebo.py` | `GazeboLink` | Çalışan simülasyondan okur, ayar gönderir |
| `ros_topics.py` | `TopicMonitor`, `Topic`, `Reader` | ROS 2 topiclerini bulur, dinler, hızlarını ölçer, yayın yapar |
| `fields.py` | `Field`, `read` | Herhangi bir ROS mesajını alan listesine çevirir |
| `recorder.py` | `Recorder` | Topicleri ROS 2 kaydına yazan ayrı program |
| `recording.py` | `Recording`, `Player` | Kaydı okur; `Player` onu `TopicMonitor` gibi sunar, bu yüzden sayfalar kayıtla da çalışır |
| `export.py`, `images.py` | `export`, `rgb` | Kaydı CSV ve MP4'e çevirir; görüntü mesajlarını çözer |
| `scripts.py` | `Script`, `PythonScript`, `CppScript`, `Program`, `ScriptCatalog` | Çalıştırılabilir dosyaları bulur, nasıl çalıştırılacaklarını bilir |
| `terminal.py` | `TerminalProcess`, `Screen` | Programı sözde terminalde çalıştırır, çıktısını satırlara çevirir |
| `frames.py`, `geometry.py` | `Frames` | Hangi parça nerede (TF), dönüş hesapları |
| `robot.py`, `meshes.py` | `Part`, `read_robot` | URDF ile STL, OBJ ve DAE modellerini okur |
| `sensors/effect.py` | `Effect`, `Wander`, `Episode` | Bütün bozucuların ortak temeli |
| `sensors/node.py` | `SensorNode`, `Channel` | Ham veriyi alır, bozucuları uygular, yayınlar |
| `panel/app.py` | `Panel`, `Menu`, `SectionPage` | Pencere ve sol menü |
| `panel/scripts.py`, `console.py` | `ScriptsPage`, `Console` | Scripts sayfası |
| `panel/topics.py`, `desk.py` | `TopicsPage`, `TopicPane`, `Desk` | Topicler sayfası ve sürüklenen pencereler |
| `panel/views.py` | `View`, `ImageView`, `ScanView`, `TrackView`, `Chart`, `LogChart` | Topiclerin görsel hâli ve grafikler |
| `panel/scene.py`, `gl.py` | `ScenePage`, `SceneView`, `Renderer`, `Eye` | 3B sayfası, OpenGL çizimi ve bakış |
| `panel/judge.py` | `JudgePage`, `JudgeTab`, `CourseMap`, `Score` | Hakem sayfası ve kayıttaki sekmesi |
| `panel/recordings.py`, `player.py` | `RecordingsPage`, `LogViewer`, `LogCharts`, `TimeBar` | Kayıtlar sayfası ve izleyici |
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

### Yeni parkur eklemek

1. Yerleri `sim_files/worlds/maps/liman/parkur.yaml` dosyasına yazın. `place` parkurun dünyadaki yeridir (x, y, derece), diğer yerler parkurun kendi eksenindedir (metre):

   ```yaml
   place:
     golet: [0, 0, 90]
     acik_su: [0, 0, 90]
   start: [0, 0, 0]
   points:
     bitis: [40, 0]
   buoys:
     kirmizi: [[10, 2.5], [20, 2.5]]
     yesil: [[10, -2.5], [20, -2.5]]
   ```
2. `course.py` içinde sınıfını yazıp `COURSES` listesine ekleyin:

   ```python
   class Harbor(Course):
       kinds = {'kirmizi': NjordBuoy((0.6, RED)), 'yesil': NjordBuoy((0.6, GREEN))}

       def file(self):
           return 'liman/parkur.yaml'


   COURSES = {..., 'world.course_harbor': Harbor}
   ```
3. `catalog.py` içinde parkur bölümüne `Group('Liman', (), 'world.course_harbor', False)` ekleyin.
4. Hakem için `rules/` içinde `Judge` sınıfından türetin ve `rules/__init__.py`'deki `JUDGES` listesine ekleyin:

   ```python
   class HarborJudge(Judge):
       LIMIT = 600.0                             # s

       def __init__(self, course):
           super().__init__(course)
           sides = [[(p.x, p.y) for name, _, p in course.buoys() if color in name] for color in ('kirmizi', 'yesil')]
           self.gates = [Gate(f'{i}. kapı', *ends) for i, ends in enumerate(zip(*sides), 1)]

       def _moved(self, t, a, b):                # tekne a'dan b'ye geldi
           for gate in self.gates:
               if gate not in self.done and gate.passed(a, b):
                   self.done.add(gate)
                   self.note('good', gate.reached)
           if len(self.done) == len(self.gates):
               self.finish(DONE)

       def tables(self):
           passed = len(self.done)
           return [Table('Görev', (Line('Kapı', f'{passed} / {len(self.gates)}', 10.0 * passed, 10.0 * len(self.gates)),
                                   Line('Çarpma', self.touches(len(self.hits)))))]
   ```

   Harita, süre, çarpmalar ve denemeler kendiliğinden gelir.

Yeni bir şamandıra şekli için `Buoy` sınıfından türetin. `profile` (yükseklik, yarıçap) hem fiziği hem kütleyi belirler; OBJ gövdesini `sim_files/tools/parkur_parcalari.py` üretir.

### Yeni fizik ayarı eklemek

`water_physics/src/hydro/Settings.hh` içine alanı ve `visit()` satırını, `catalog.py` içine aynı anahtarla bir `P(...)` ekleyin.

## Testler

```bash
colcon test --packages-select sim_control
colcon test-result --verbose
```

Derlemeden, daha hızlı: `python3 -m pytest src/sim_control/test`

Bunlar Gazebo'yu açmaz. Gazebo ile kısa bir deneme (derledikten sonra, 1-2 dakika): `python3 src/sim_control/test/gazebo_deneme.py`. GitHub her push'ta ikisini de temiz bir bilgisayarda çalıştırır.
