# Yapılacaklar

Simülasyonda yapılanlar, sıradaki işler ve bekleyenler. Her iş bitince bu dosya da güncellenip push'lanır; iş yarıda kalırsa buradan devam edilir. Çalışılan dal: `parkur-kayit-hakem`.

Başka bilgisayarda devam etmek için: `git fetch && git switch parkur-kayit-hakem && colcon build`. Yarışma dokümanları `docs/` klasöründe.

## Sıradaki işler (önem sırasıyla)

1. **Örnek otonomi** (`src/sim_files/basic_scripts/otonom.py`): ilk iki denemede parkuru baştan sona geçti, puanları ölçülüyor. GPS noktalarını izler, lidar ve kamerayla kapıların ortasını bulur, engelden kaçar, istenen renkteki hedefe değer.
2. **Toplu deneme** (`ros2 run sim_control batch script.py -n 20`): çalışıyor, testi yazılacak. Aynı scripti farklı yerleşimlerde penceresiz dener, hakemin puanlarını toplar.
3. **README'ler**: hâlâ 5,2 kg'lık tekneyi anlatan yerler var (kök README, `sim_control`, `water_physics` hız tablosu, `firtina` hazır ayarının açıklaması). Yeni özellikler de yazılacak: acil durdurma, arıza, telsiz, yerleşim tohumu, `network:=true`, toplu deneme.
4. **Docker ve GitHub'da otomatik test**: derleme, birim testleri ve Gazebo'yu penceresiz açan kısa bir deneme.
5. **Görev haritası**: Hakem haritasında TEKNOFEST'in GPS noktaları ve imlecin enlem/boylamı.
6. **Kodu gözden geçirme**, bütün testler, son push.

## Bitenler

- Gerçek tekne: 32 kg, iki W30, VLP-16, OAK-D (`ship.urdf`). Motorlar komut kesilince 1 saniyede durur.
- Parkurlar (Mısır, Norveç, TEKNOFEST), hakem, kayıt ve kayıtları izleme.
- TEKNOFEST 2026 şamandıraları: 30 × 50 cm turuncu sınır ve sarı engel, 64 × 95 cm hedef; GPS noktaları GN1-GN5; tohumla değişen yerleşim.
- Şamandıra zincirinin ağırlığı fizikte sayılıyor: şamandıralar artık doğru su çizgisinde yüzüyor.
- Motor arızası, acil durdurma düğmesi, telsiz kopması (`/ground_station/heartbeat`, `/ground_station/autonomous`).
- Aynı ağdaki iki simülasyon karışmaz; başka bilgisayardan dinlemek için `network:=true`.
- `controller:=true` kontrolcü yazılmamışsa baştan ve açık bir mesajla durur.
- Eski simülasyon günlükleri `~/.ros/ituas/gunlukler` altında saklanır (son 20).
- Temizlik: kullanılmayan TEKNOFEST modeli, eski VRX eklentileri, `rviz2` bağımlılığı. Kurulum scripti bütün sistemi ancak `--guncelle` ile günceller.

## Ekipten bilgi ya da ölçüm bekleyenler

- **Gerçek tekneyle karşılaştırma**: tam gazda hız, durma mesafesi ve dönüş hızı ölçülmeli. Simülasyon tam gazda 2,9 m/s veriyor.
- **PWM ya da MAVLink motor arayüzü**: motorları hangi kart sürüyor?
- **IMU ve GPS'in teknedeki yeri**: modelde tahmini.
- **Şamandıraların su çekimi**: şartname yazmıyor, tahmini.

## Sonraya kalanlar

- İHA ile hedef rengini bulma (TEKNOFEST'te 45 puan).
- Fizik: kendi iz dalgası, kırılan dalga, sığ su direnci.
- Yazılacak kontrolcü (`src/sim_files/src/main.cpp`, `ship_controller.cpp`, `config/ship.yaml`) şu an boş.

## Bilinmesi gerekenler

- Hedefe 1,7 m/s'ye kadar çarpmak güvenli; 2,3 m/s ve üstünde tekne simülasyonda devriliyor.
- Durgunken birden tam gaz verince pruva bir an 34-38° kalkıyor; itki 1-2 saniyede artırılmalı.
- `/scan` tek bir lidar katmanıdır ve alçak şamandıraların üstünden geçebilir; `/velodyne_points` kullanılmalı.
