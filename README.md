# ituas-sim-2026

ITU-ASTEAM'in 2026 sezonu simülasyon reposu.

## İçerik

| Klasör | Açıklama |
|---|---|
| [`kurulum/`](kurulum/README.md) | Ubuntu 24.04'e ROS 2 Jazzy, Gazebo Harmonic ve gerekli kütüphaneleri kuran ve kurulu yazılımları tarayan scriptler |
| `src/sim_files/` | Tekne modeli (URDF), İTÜ göleti, TEKNOFEST parkuru ve launch dosyası |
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

Ortamı, dalgayı, akıntıyı, rüzgârı, sürtünmeyi ve sensör kirliliklerini tikleyip **Başlat**'a basın. Fizik ve sensör ayarları simülasyon çalışırken anında uygulanır. Ortam sekmesindekiler (gölet, parkur, tekne, takılı sensörler) simülasyon yeniden başlatılınca geçerli olur.

| Sol menü | Ne işe yarar |
|---|---|
| **Sim** | Simülasyon ayarları. Başlığa tıklayınca açılıp kapanır |
| **Scripts** | `basic_scripts` klasöründeki `.py`, `.cpp` ve `.sh` dosyalarını çalıştırır, durdurur, çıktısını gösterir |
| **Topicler** | İstediğiniz kadar ROS 2 topicini yan yana canlı izletir: kamera, lidar, grafikler, bütün alanlar |
| **3B görünüm** | RViz gibi: tekne, lidar, kamera, TF, gidilen yol ve kendi yayınladığınız işaretler tek sahnede |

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
| `firtina` | Açık su, 35 cm dalga, 10 m/s rüzgâr. Teknenin devrilmeden dayanabildiği sınıra yakın |
| `sisli` | Parkur, 30 m görüş mesafesi |
| `yagmurlu` | Parkur, kuvvetli yağmur, lenste su damlaları |
| `sensor_zorlu` | Parkur, durgun su, bütün sensörler çok kirli ve arızalı |

Ayarlar komutun sonuna `isim:=değer` olarak eklenir ve hazır ayarın üstüne yazar:

```bash
ros2 launch sim_files start_sim.launch.py course:=true wave_height:=0.15 wind_speed:=5 wind_dir:=90
```

| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `config` | | Hazır ayar adı ya da panelden kaydedilen `.yaml` dosyasının yolu |
| `set` | | Listedeki herhangi bir ayar: `set:="force.lift=false lidar.noise.enabled=true"` |
| `panel` | `false` | Kontrol panelini de açar |
| `gui` | `true` | `false`: Gazebo penceresi açılmaz, sensörler yine yayınlanır |
| `environment` | `golet` | `golet` ya da `acik_su` |
| `course` | `false` | TEKNOFEST parkuru |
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
| `controller` | `false` | `ship_controller` node'unu başlatır (kontrolcü yazılana kadar `false` kalmalı) |

Eksenler: x doğu, y kuzey, z yukarı. Yönler hep gidilen tarafı gösterir: 0° doğu, 90° kuzey.

Ayarlar simülasyon çalışırken terminalden de değiştirilebilir:

```bash
ros2 param set /disturbance waves.height 0.3            # su, dalga, akıntı, rüzgâr, kuvvetler, motor
ros2 param set /disturbance wind.speed 6.0
ros2 param set /sensors lidar.noise.enabled true        # sensör kirlilikleri
ros2 param dump /disturbance                            # bütün fizik ayarları ve değerleri
```

Eski adlar da (`wave_gain`, `wave_period`, `current_x`, `current_y`) çalışır.

### 5. Tekneyi hareket ettirme

Simülasyon açıkken klavyeyle kontrol: panelde **Scripts → wasd.cpp → Çalıştır**, sonra çıktı penceresine tıklayıp tuşlara basın. Ya da yeni bir terminalde:

```bash
source install/setup.bash
ros2 run sim_files wasd
```

| Tuş | İşlev |
|---|---|
| `W` / `S` | İleri / geri itkiyi 2 N değiştirir |
| `A` / `D` | Sola / sağa dönüşü 1 N değiştirir |
| `C` | Dönüşü sıfırlar |
| Boşluk | Motorları durdurur |
| `Q` | Motorları durdurup çıkar |

Tuşu basılı tutmak gerekmez; ayarlanan itki yeni bir tuşa basılana kadar korunur.

İtki elle de verilebilir (motor başına, Newton):

```bash
source install/setup.bash
ros2 topic pub --once /model/boat/joint/left_prop_joint/cmd_thrust std_msgs/msg/Float64 "{data: 10.0}"
ros2 topic pub --once /model/boat/joint/right_prop_joint/cmd_thrust std_msgs/msg/Float64 "{data: 10.0}"
```

Son verilen itki geçerli kalır; durdurmak için iki motora da `{data: 0.0}` gönderin. Sınır motor başına ±30 N'dur.

> **Devrilme:** Motorlar gövdenin epey altında olduğu için tam gazda kalkarken burun 20° kadar kalkar. Modeldeki tekne yalnızca 5,2 kg'dır; bir engele hızlı çarpınca devrilebilir. Gerçek tekne daha ağırsa farkı panelde **Motor ve yük → Ek yük** bölümünden ekleyin (ya da `set:="payload.mass=15"`). 10 kg'ın üzerinde tekne çok daha zor devrilir.

| Topic | İçerik |
|---|---|
| `/odom` | Konum ve hız |
| `/scan` | Lidar |
| `/camera/image_raw`, `/camera/camera_info` | Kamera |
| `/camera/depth/image_raw` | Derinlik kamerası. Varsayılan olarak kapalıdır; panelden ya da `set:="world.depth=true"` ile açılır |
| `/imu/data` | IMU |
| `/gps/fix` | GPS |
| `/joint_states`, `/tf` | Eklem durumları ve dönüşümler |
| `/raw/...` | Aynı verilerin bozulmamış hâli (`/raw/odom`, `/raw/scan` gibi). Algoritmanın sonucunu gerçekle karşılaştırmak için |

### 6. Sorun giderme

| Belirti | Çözüm |
|---|---|
| `No executable found` | `git pull` sonrası yeniden `colcon build` yapın, ardından `source install/setup.bash` çalıştırın. |
| `Package 'sim_files' not found` veya `water_physics paketi bulunamadi` | `colcon build` sonrası bu terminalde `source install/setup.bash` çalıştırın. |
| `No rule to make target ... libgz-sim8.so` (genelde `apt upgrade` sonrası) | `colcon build --cmake-force-configure` |
| Yapılan değişiklik simülasyona yansımıyor | Yeniden `colcon build` yapıp simülasyonu tekrar başlatın. |
| Gazebo penceresi donuyor veya yavaş (hibrit laptop) | `nvidia:=true` ile deneyin; NVIDIA kartında sorun varsa `nvidia:=false`. |
| Simülasyon gerçek zamandan yavaş | Panelde Ortam sekmesinden **Ağaç ve binalar** tikini kaldırın ya da `gui:=false` kullanın. |
| `No module named 'PyQt5'` (panel açılmıyor) | 2. adımdaki `rosdep install` komutunu yeniden çalıştırın. |

### 7. Veri kaynakları

Gölet modeli, 2025 reposundaki `parkur12.dae` (OpenStreetMap'ten alınmış arazi, kıyı ve binalar) ile uydu görüntüsünden `src/sim_files/tools/golet_uret.py` ile üretildi. Harita verisi © [OpenStreetMap katkıcıları](https://www.openstreetmap.org/copyright), ODbL lisansı. Suyun derinliği bilinmiyor, 2,9 m kabul edildi.

## 📌 Notlar

1. **Kurulum Docker ile yapılmalı.** `kurulum/` altındaki scriptler şu an her şeyi doğrudan bilgisayarın kendisine kuruyor. Hedef, aynı ortamın Docker ile kurulması.
2. **Her kodun kütüphaneleri bağımsız olmalı.** Bir kod, başka bir kodun kurduğu ya da bilgisayara elle kurulmuş bir kütüphaneye güvenmemeli; ihtiyaç duyduğu kütüphaneleri kendisi tanımlamalı.

Burada kendime not alacağım ilerde README'yi düzenlerim.
Öncelikle simülasyon kodu kısmını source içinde ikiye bölmeliyim.


docker, dosyayı kim yazdı yorum satırında
bilgisayardan billgisayara geçirmeyi ve colcon build etmeyi kolaylaştıran bir kod yazabilirim.

log toplamak localize edilmeli ve sistem saati kullanabilirim