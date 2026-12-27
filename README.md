# ituas-sim-2026

ITU-ASTEAM'in 2026 sezonu simülasyon reposu.

## İçerik

| Klasör | Açıklama |
|---|---|
| [`kurulum/`](kurulum/README.md) | Ubuntu 24.04'e ROS 2 Jazzy, Gazebo Harmonic ve gerekli kütüphaneleri kuran ve kurulu yazılımları tarayan scriptler |
| `src/sim_files/` | Tekne modeli (URDF), İTÜ göleti, yarışma parkurları (Mısır, Norveç, TEKNOFEST) ve launch dosyası |
| [`src/water_physics/`](src/water_physics/README.md) | Su fiziği: kaldırma, dalga, akıntı, rüzgâr, direnç, pervane ve yüzen şamandıralar |
| [`src/sim_control/`](src/sim_control/README.md) | Kontrol paneli, hazır ayarlar ve sensör kirlilikleri |

## 🚀 Derleme ve Çalıştırma

Gerekenler: Ubuntu 24.04, ROS 2 Jazzy ve Gazebo Harmonic. Kurulu değilse önce [`kurulum/`](kurulum/README.md) adımlarını uygulayın.

### 1. Repoyu indirme

```bash
git clone https://github.com/yldzemin/ituas-sim-2026.git
cd ituas-sim-2026
```

Aşağıdaki komutların hepsi repo ana klasöründe çalıştırılır.

### 2. Bağımlılıkları kurma

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

### 3. Derleme

```bash
colcon build
source install/setup.bash
```

- `src/main.cpp bos, ship_controller derlenmiyor` uyarısı normaldir; kontrolcü henüz yazılmadı.
- `source install/setup.bash` **her yeni terminalde** tekrar çalıştırılmalıdır.
  Otomatik yüklenmesi için repo ana klasöründe **bir kez** şunu çalıştırın, sonra yeni bir terminal açın:

  ```bash
  echo "source \"$PWD/install/setup.bash\"" >> ~/.bashrc
  ```

  Repo klasörünü taşırsanız `~/.bashrc` içindeki yolu da güncelleyin.
- URDF, world, launch veya config dosyaları değişince de yeniden `colcon build` gerekir; simülasyon `install/` altındaki kopyaları kullanır.

### 4. Simülasyonu başlatma

En kolayı kontrol panelidir:

```bash
ros2 run sim_control panel
```

Ortamı, dalgayı, akıntıyı, rüzgârı, sürtünmeyi ve sensör kirliliklerini tikleyip **Başlat**'a basın. Fizik ve sensör ayarları simülasyon çalışırken anında uygulanır. Ortam ve Parkurlar sekmelerindekiler (gölet, tekne, takılı sensörler, parkur) simülasyon yeniden başlatılınca geçerli olur.

| Sol menü | Ne işe yarar |
|---|---|
| **Sim** | Simülasyon ayarları. Başlığa tıklayınca açılıp kapanır |
| **Scripts** | `basic_scripts` klasöründeki `.py`, `.cpp` ve `.sh` dosyalarını çalıştırır, durdurur, çıktısını gösterir |
| **Topicler** | İstediğiniz kadar ROS 2 topicini yan yana canlı izletir: kamera, lidar, grafikler, bütün alanlar |
| **3B görünüm** | RViz gibi: tekne, lidar, kamera, TF, gidilen yol ve kendi yayınladığınız işaretler tek sahnede |
| **Hakem** | Yarışma parkurunda kapıları, çarpmaları, parkurdan çıkmaları ve süreyi sayar, puanı hesaplar |
| **Kayıtlar** | Sensör verisini diske kaydeder, sonradan grafik, görüntü ve 3B olarak izletir. Gerçek teknenin kayıtlarını da açar |

Ayrıntıları [`sim_control`](src/sim_control/README.md#panel) sayfasında.

Panelsiz başlatmak için:

```bash
ros2 launch sim_files start_sim.launch.py                       # durgun gölet, kusursuz sensörler
ros2 launch sim_files start_sim.launch.py config:=yaris_gunu    # hazır ayar
ros2 launch sim_files start_sim.launch.py config:=yaris_gunu panel:=true
```

Kapatmak için terminalde `Ctrl+C`.

| Hazır ayar | İçinde ne var |
|---|---|
| `sakin` | Durgun su, rüzgârsız hava, kusursuz sensörler |
| `gercekci_golet` | Gölette hafif meltem, küçük dalga, gerçekçi sensörler. Parkur yok |
| `yaris_gunu` | Parkur, hafif meltem, küçük dalga, gerçekçi sensörler |
| `ruzgarli_golet` | Parkur, 9 m/s sağanaklı rüzgâr |
| `akintili` | Açık su, 0,5 m/s akıntı ve girdaplar |
| `firtina` | Açık su, 35 cm dalga, 10 m/s rüzgâr |
| `sisli` | Parkur, 30 m görüş mesafesi |
| `yagmurlu` | Parkur, kuvvetli yağmur, lenste su damlaları |
| `sensor_zorlu` | Parkur, durgun su, bütün sensörler çok kirli ve arızalı |

Ayarlar komutun sonuna `isim:=değer` olarak eklenir ve hazır ayarın üstüne yazar:

```bash
ros2 launch sim_files start_sim.launch.py course:=teknofest wave_height:=0.15 wind_speed:=5 wind_dir:=90
```

| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `config` | | Hazır ayar adı ya da panelden kaydedilen `.yaml` dosyasının yolu |
| `set` | | Listedeki herhangi bir ayar: `set:="force.lift=false lidar.noise.enabled=true"` |
| `panel` | `false` | Kontrol panelini de açar |
| `gui` | `true` | `false`: Gazebo penceresi açılmaz, sensörler yine yayınlanır |
| `environment` | `golet` | `golet` ya da `acik_su` |
| `course` | `false` | Parkur: `misir`, `norvec` ya da `teknofest`. `false` parkuru kaldırır |
| `task` | `1`, `9.2` | Parkurun görevi. Norveç: `1`, `2`, `3.1`, `3.2`, `4.1`, `4.2`. Mısır: `9.2`, `9.3`, `9.4`, `9.5` |
| `boat` | `ship` | `ship` (2026 teknesi) ya da `boat_2025` |
| `wave_height` | `0` | Dalga yüksekliği (m) |
| `wave_period` | `2` | Dalga periyodu (s) |
| `wave_dir` | `0` | Dalganın gittiği yön (derece) |
| `wind_speed` | `0` | Rüzgâr hızı (m/s) |
| `wind_dir` | `0` | Rüzgârın estiği yön (derece) |
| `wind_gust` | `0` | Rüzgârın dalgalanması (m/s) |
| `current_x`, `current_y` | `0` | Su akıntısı (m/s) |
| `wave_gain` | | Eski dalga şiddeti çarpanı. Yükseklik = 0,04 × `wave_gain` × `wave_period`² (periyot verilmezse 3 s) |
| `nvidia` | `auto` | Hibrit laptopta Gazebo NVIDIA kartında çalışsın mı (`auto` / `true` / `false`) |
| `world` | `itu_golet.sdf` | Başka bir world dosyasının tam yolu |
| `record` | `false` | `true`: bütün topicleri kaydeder. Kayıt panelin **Kayıtlar** sayfasında açılır |
| `controller` | `false` | `ship_controller` node'unu başlatır. Kontrolcü henüz yazılmadığı için `true` simülasyonu baştan durdurur |
| `network` | `false` | `true`: aynı ağdaki başka bilgisayarlar da topicleri görür ve motorlara komut verebilir |

Eksenler: x doğu, y kuzey, z yukarı. Yönler hep gidilen tarafı gösterir: 0° doğu, 90° kuzey.

Ayarlar simülasyon çalışırken terminalden de değiştirilebilir:

```bash
ros2 param set /disturbance waves.height 0.3            # su, dalga, akıntı, rüzgâr, kuvvetler, motor
ros2 param set /disturbance wind.speed 6.0
ros2 param set /sensors lidar.noise.enabled true        # sensör kirlilikleri
ros2 param dump /disturbance                            # bütün fizik ayarları ve değerleri
```

Eski adlar da (`wave_gain`, `wave_period`, `current_x`, `current_y`) çalışır.

### 5. Parkurlar

Panelde **Parkurlar** sekmesinden seçilir. Tekne parkurun başlangıcında durur.

```bash
ros2 launch sim_files start_sim.launch.py course:=norvec task:=3.1
ros2 launch sim_files start_sim.launch.py course:=misir task:=9.3 environment:=acik_su
```

| Parkur | İçinde ne var | Ne kadar gerçek? |
|---|---|---|
| **Mısır** (ICMTC) | Dört görev, aşağıda | Görevler 2026 kural kitabından (bölüm 9.2-9.5). Kitap çok az ölçü veriyor, gerisi şekillerinden tahmin |
| **Norveç** (Njord Challenge) | Altı görev, aşağıda | 2027 yerleşimi 2027 başında yayınlanacak. Yerler 2025 el kitabından, şamandıraların boyu ve renkleri 2027 el kitabından |
| **TEKNOFEST** | 74 şamandıra (12 engel, 3 hedef), 5 GPS noktası ve iskele | Şamandıraların şekli, boyu ve rengi 2026 şartnamesinden. Yerleri 2025 modelinden; GPS noktaları şartnamedeki şeklin yerlerinde |

| Görev | Norveç |
|---|---|
| `1` | 17 GPS noktası, sonra 10 kırmızı-yeşil kapı |
| `2` | Yön işaretleri. Noktalar arasındaki düz çizgi bilerek tehlikenin üstünden geçer, işaretleri okumak gerekir |
| `3.1` | Engel tekne sancaktan dik gelir |
| `3.2` | Engel tekne karşıdan paralel gelir, ansızın döner |
| `4.1`, `4.2` | 2 m'lik yere ve 4 m'lik yere yanaşma. Etiketler ArUco `DICT_4X4_50`, siyah karenin kenarı 18 cm |

| Görev | Mısır |
|---|---|
| `9.2` | Boğaz: iki kapıdan geçiş |
| `9.3` | Kıvrımlı kanal. Sarı şamandıralar korunan canlılardır, değilmez |
| `9.4` | Dört levhadan doğru işaretliye 1 m yaklaşma. Hangisinin aranacağını panelden seçin, kitap yazmıyor |
| `9.5` | Dört gemiden kırmızı olanı bulma. Su jeti simülasyonda yok |

- **Norveç görev numaraları** 2025 el kitabındandır. 2027'de `1` ve `2` tek görev oldu, engel tekne 2., yanaşma 3. görev. 4. görev bunların karışımı olacak ve yarışmada açıklanacak.
- **TEKNOFEST yerleşimi** yarışmada değişebilir. **Yerleşim tohumu**'na bir sayı verince (`set:="world.course_seed=5"`) kapıların sayısı ve yeri, engeller ve hedeflerin sırası değişir; aynı sayı aynı parkuru verir.
- **GPS noktaları** başlatınca `~/.ros/ituas/parkur_noktalari.yaml` dosyasına yazılır (enlem, boylam ve `/odom` konumu). Gölette göletin, açık suda yarışmanın yapıldığı yerin koordinatlarıdır.
- **Engel tekne** 2,5 knot'la gider ve siz rotanızı değiştirmezseniz size çarpar. Tekneyi başlangıca geri getirince o da başa döner. Açısı ve yeri her başlatmada değişir; aynı karşılaşmayı tekrar denemek için **Rastgelelik tohumu**'na bir sayı verin.
- **Mısır'ın çekme testinin** (9.1) parkuru yoktur. Levhalar ve gemiler yerinde sabit durur.
- Kurallarda yazmayan, tahminle konan ölçüler: iskelenin ve etiketlerin yüksekliği, etiketlerin türü, engel teknenin şekli, ara noktalardaki küçük şamandıraların boyu; Mısır'da şamandıraların, levhaların ve gemilerin boyu ve araları; TEKNOFEST'te şamandıraların ne kadar battığı ve bayrakların boyu.
- Yeni yerleşim yayınlanınca yalnızca `src/sim_files/worlds/maps/` altındaki `misir/` ve `norvec/` dosyalarını değiştirmek yeter.

Kaynaklar: [Njord 2027 el kitabı](https://njord.gitbook.io/2026), [Njord 2025 el kitabı](https://cdn.prod.website-files.com/5d2cc41999a6902b5b3973b6/6763efe11da628172f67506d_Team%20handbook%20NJORD%202025.pdf), ICMTC 2026 kural kitabı (ASVC, bölüm 9), [TEKNOFEST 2026 şartnamesi](https://cdn.teknofest.org/media/upload/userFormUpload/2026_%C4%B0nsans%C4%B1z_Deniz_Araci_%C5%9Eartnamesi_ENG_18_05__.._gfJNN.pdf) (sayfa 17-27).

### 6. Hakem

Parkurlu bir simülasyon çalışırken panelin **Hakem** sayfası koşuyu yarışma kurallarına göre puanlar: haritada geçilen kapılar, teknenin izi ve çarpmalar, altında puan çizelgesi ve olay listesi. **Yeni deneme** dünyayı başa alır. Kaydedilmiş bir koşu da aynı şekilde puanlanır.

| Yarışma | Hesaplanan puan | Hesaba girmeyen |
|---|---|---|
| **TEKNOFEST** | 255: 1. parkur 55, 2. parkur 100, 3. parkur 100 | Hedef rengini İHA ile bulma (45), rapor ve dosya teslimi |
| **Norveç** | Görev `1` 6, `2` 3, `3.1` ve `3.2` 3, `4.1` ve `4.2` 5 | Jürinin karar verdiği ölçütler: iletişim, yumuşak dönüş gibi |
| **Mısır** | Yok. Kapı, çarpma, çıkma, mesafe ve süre sayılır | Kural kitabı 1000 puanın görevlere nasıl dağıldığını yazmıyor |

Kuralların sayı vermediği yerlerde sınırları biz seçtik; bunlar yarışmanın değil bizim ölçümüzdür. Ayrıntısı [`sim_control`](src/sim_control/README.md#hakem) sayfasında.

### 7. Tekneyi hareket ettirme

Simülasyon açıkken klavyeyle kontrol: panelde **Scripts → wasd.cpp → Çalıştır**, sonra çıktı penceresine tıklayıp tuşlara basın. Ya da yeni bir terminalde:

```bash
source install/setup.bash
ros2 run sim_files wasd
```

| Tuş | İşlev |
|---|---|
| `W` / `S` | İleri / geri itkiyi 5 N değiştirir |
| `A` / `D` | Sola / sağa dönüşü 2,5 N değiştirir |
| `C` | Dönüşü sıfırlar |
| Boşluk | Motorları durdurur |
| `Q` | Motorları durdurup çıkar |

Tuşu basılı tutmak gerekmez; ayarlanan itki yeni bir tuşa basılana kadar korunur.

İtki elle de verilebilir (motor başına, Newton):

```bash
source install/setup.bash
ros2 topic pub -r 10 /model/boat/joint/left_prop_joint/cmd_thrust std_msgs/msg/Float64 "{data: 10.0}" &
ros2 topic pub -r 10 /model/boat/joint/right_prop_joint/cmd_thrust std_msgs/msg/Float64 "{data: 10.0}"
```

Komut sürekli gönderilmelidir: 1 saniye kesilirse motorlar durur (**Motor ve yük → Komut kesilince dur**). Sınır motor başına ileri 75, geri 57 N'dur (CubeMars W30, 24 V).

> **Hız ve devrilme:** Tekne 32 kg'dır, tam gazda 2,9 m/s'ye çıkar. Dururken birden tam gaz verilirse burun bir an 34-38° kalkar; itkiyi 1-2 saniyede artırın. TEKNOFEST hedefine 1,7 m/s ile çarpınca en çok 25° yatar, 2,3 m/s ve üstünde devrilir.

#### Örnek otonomi ve toplu deneme

`otonom.py` GPS noktalarını izler, lidar ve kamerayla kapıların ortasını bulur, engelden kaçar ve seçilen renkteki hedefe değer. Panelde **Scripts**'ten ya da terminalden çalışır:

```bash
python3 src/sim_files/basic_scripts/otonom.py --hedef kirmizi --itki 20
```

Kendi kodunuzu tek bir koşuyla değil, farklı yerleşimlerde deneyin. Denemeler penceresiz çalışır, hakem puanlar:

```bash
ros2 run sim_control batch src/sim_files/basic_scripts/otonom.py -n 20 -j 2 --speed 2
```

`-j` aynı anda çalışan deneme sayısı, `--speed` gerçek zamanın kaç katı olduğu. Script `use_sim_time` parametresini dinlemelidir (rclpy'de kendiliğinden olur). Sonuçlar ve günlükler `~/.ros/ituas/toplu` altına yazılır.

#### Arıza ve güvenlik denemeleri

| Ne | Nasıl |
|---|---|
| Acil durdurma | Panelin üstündeki **Acil durdur** ya da `ros2 param set /disturbance fault.stop true` |
| Duran motor, pervaneye dolanan ot | **Motor ve yük → Motor arızası**. Koşunun ortasında başlaması için **Başlama anı** |
| Telsiz kopması | **Telsiz** sekmesi. `/ground_station/heartbeat` kesilir; Njord 60 saniye sonra teknenin durmasını ister |
| Elle ve otonom sürüş | **Telsiz → Otonom mod**, `/ground_station/autonomous` topicinden yayınlanır |

Telsiz ayarları motorlara karışmaz, kodunuzun bu topiclere uyması gerekir.

| Topic | İçerik |
|---|---|
| `/odom` | Konum ve hız |
| `/velodyne_points` | Lidar, 16 katman (VLP-16) |
| `/scan` | Lidarın tek katmanı. Alçak şamandıraların üstünden geçebilir, algılama için `/velodyne_points` kullanın |
| `/camera/image_raw`, `/camera/camera_info` | Kamera |
| `/camera/depth/image_raw` | Derinlik kamerası. Varsayılan olarak kapalıdır; panelden ya da `set:="world.depth=true"` ile açılır |
| `/imu/data` | IMU |
| `/gps/fix` | GPS |
| `/joint_states`, `/tf` | Eklem durumları ve dönüşümler |
| `/raw/...` | Aynı verilerin bozulmamış hâli (`/raw/odom`, `/raw/scan` gibi). Algoritmanın sonucunu gerçekle karşılaştırmak için |
| `/raw/contacts`, `/raw/otter/odom` | Teknenin o an değdiği cisimler ve engel teknenin yeri. Gerçek teknede böyle bir sensör yoktur, hakem kullanır |

### 8. Sorun giderme

| Belirti | Çözüm |
|---|---|
| `No executable found` | `git pull` sonrası yeniden `colcon build` yapın, ardından `source install/setup.bash` çalıştırın. |
| `Package 'sim_files' not found` veya `water_physics paketi bulunamadi` | `colcon build` sonrası bu terminalde `source install/setup.bash` çalıştırın. |
| `No rule to make target ... libgz-sim8.so` (genelde `apt upgrade` sonrası) | `colcon build --cmake-force-configure` |
| Yapılan değişiklik simülasyona yansımıyor | Yeniden `colcon build` yapıp simülasyonu tekrar başlatın. |
| Gazebo penceresi donuyor veya yavaş (hibrit laptop) | `nvidia:=true` ile deneyin; NVIDIA kartında sorun varsa `nvidia:=false`. |
| Simülasyon gerçek zamandan yavaş | Panelde Ortam sekmesinden **Ağaç ve binalar** tikini kaldırın ya da `gui:=false` kullanın. |
| `No module named 'PyQt5'` (panel açılmıyor) | 2. adımdaki `rosdep install` komutunu yeniden çalıştırın. |

### 9. Veri kaynakları

Gölet modeli, 2025 reposundaki `parkur12.dae` (OpenStreetMap'ten alınmış arazi, kıyı ve binalar) ile uydu görüntüsünden `src/sim_files/tools/golet_uret.py` ile üretildi. Harita verisi © [OpenStreetMap katkıcıları](https://www.openstreetmap.org/copyright), ODbL lisansı. Suyun derinliği bilinmiyor, 2,9 m kabul edildi.

## 📌 Notlar

1. **Kurulum Docker ile yapılmalı.** Kalıbı hazır: `bash kurulum/docker_calistir.sh` ilk seferde kurar, sonra paneli açar. GitHub'daki testler de bu kalıpta çalışır; pencereleri bir bilgisayarda henüz denenmedi.
2. **Her kodun kütüphaneleri bağımsız olmalı.** Bir kod, başka bir kodun kurduğu ya da bilgisayara elle kurulmuş bir kütüphaneye güvenmemeli; ihtiyaç duyduğu kütüphaneleri kendisi tanımlamalı.

Burada kendime not alacağım ilerde README'yi düzenlerim.
Öncelikle simülasyon kodu kısmını source içinde ikiye bölmeliyim.


docker, dosyayı kim yazdı yorum satırında
bilgisayardan billgisayara geçirmeyi ve colcon build etmeyi kolaylaştıran bir kod yazabilirim.

log toplamak localize edilmeli ve sistem saati kullanabilirim