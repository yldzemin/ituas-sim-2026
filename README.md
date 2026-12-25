# ituas-sim-2026

ITU-ASTEAM'in 2026 sezonu simülasyon reposu.

## İçerik

| Klasör | Açıklama |
|---|---|
| [`kurulum/`](kurulum/README.md) | Ubuntu 24.04'e ROS 2 Jazzy, Gazebo Harmonic ve gerekli kütüphaneleri kuran ve kurulu yazılımları tarayan scriptler |
| `src/sim_files/` | Tekne modeli (URDF), gölet world'ü ve launch dosyası |
| [`src/water_physics/`](src/water_physics/README.md) | Dalga, kaldırma kuvveti, rüzgar ve akıntı |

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

```bash
ros2 launch sim_files start_sim.launch.py
```

Kapatmak için terminalde `Ctrl+C`. Ayarlar komutun sonuna `isim:=değer` olarak eklenir:

```bash
ros2 launch sim_files start_sim.launch.py wave_gain:=0.2 wind_speed:=4 wind_dir:=90
```

| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `wave_gain` | `0.0` | Dalga şiddeti çarpanı (0 = dalga yok) |
| `wave_period` | `3.0` | Dalga periyodu (s) |
| `wave_dir` | `0.0` | Dalga yönü (derece) |
| `wind_speed` | `0.0` | Ortalama rüzgar hızı (m/s) |
| `wind_dir` | `0.0` | Rüzgarın estiği yön (derece) |
| `wind_gust` | `0.0` | Rüzgar dalgalanma kazancı |
| `current_x`, `current_y` | `0.0` | Su akıntısı (m/s) |
| `nvidia` | `auto` | Hibrit laptopta Gazebo NVIDIA kartında çalışsın mı (`auto` / `true` / `false`) |
| `world` | `itu_golet.sdf` | Başka bir world dosyasının tam yolu |
| `controller` | `false` | `ship_controller` node'unu başlatır (kontrolcü yazılana kadar `false` kalmalı) |

Dalga ve akıntı simülasyon çalışırken de değiştirilebilir (rüzgar değiştirilemez):

```bash
ros2 param set /disturbance wave_gain 0.3
ros2 param set /disturbance current_x 0.5
```

### 5. Tekneyi hareket ettirme

Simülasyon açıkken yeni bir terminalde klavyeyle kontrol:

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

Son verilen itki geçerli kalır; durdurmak için iki motora da `{data: 0.0}` gönderin. Sınır ±30 N'dur, ancak tekne iki motorda 30 N ile devrilebilir; 20 N'un altında kalın.

| Topic | İçerik |
|---|---|
| `/odom` | Konum ve hız |
| `/scan` | Lidar |
| `/camera/image_raw`, `/camera/camera_info` | Kamera |
| `/joint_states`, `/tf` | Eklem durumları ve dönüşümler |

### 6. Sorun giderme

| Belirti | Çözüm |
|---|---|
| `No executable found` | `git pull` sonrası yeniden `colcon build` yapın, ardından `source install/setup.bash` çalıştırın. |
| `Package 'sim_files' not found` veya `water_physics paketi bulunamadi` | `colcon build` sonrası bu terminalde `source install/setup.bash` çalıştırın. |
| `No rule to make target ... libgz-sim8.so` (genelde `apt upgrade` sonrası) | `colcon build --cmake-force-configure` |
| Yapılan değişiklik simülasyona yansımıyor | Yeniden `colcon build` yapıp simülasyonu tekrar başlatın. |
| Gazebo penceresi donuyor veya yavaş (hibrit laptop) | `nvidia:=true` ile deneyin; NVIDIA kartında sorun varsa `nvidia:=false`. |

## 📌 Notlar

1. **Kurulum Docker ile yapılmalı.** `kurulum/` altındaki scriptler şu an her şeyi doğrudan bilgisayarın kendisine kuruyor. Hedef, aynı ortamın Docker ile kurulması.
2. **Her kodun kütüphaneleri bağımsız olmalı.** Bir kod, başka bir kodun kurduğu ya da bilgisayara elle kurulmuş bir kütüphaneye güvenmemeli; ihtiyaç duyduğu kütüphaneleri kendisi tanımlamalı.

Burada kendime not alacağım ilerde README'yi düzenlerim.
Öncelikle simülasyon kodu kısmını source içinde ikiye bölmeliyim.


docker, dosyayı kim yazdı yorum satırında
bilgisayardan billgisayara geçirmeyi ve colcon build etmeyi kolaylaştıran bir kod yazabilirim.

log toplamak localize edilmeli ve sistem saati kullanabilirim