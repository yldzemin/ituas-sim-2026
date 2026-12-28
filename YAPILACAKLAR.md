# Yapılacaklar

Simülasyonda yapılanlar, sıradaki işler ve bekleyenler. Her iş bitince bu dosya da güncellenip push'lanır; iş yarıda kalırsa buradan devam edilir. Çalışılan dal: `parkur-kayit-hakem`.

Başka bilgisayarda devam etmek için: `git fetch && git switch parkur-kayit-hakem && colcon build`. Yarışma dokümanları `docs/` klasöründe.

## Sıradaki işler (önem sırasıyla)

1. **Örnek otonomide hedef arama** (`otonom.py`, `finish`): kırmızı hedef görülmemişse tekne GN5'ten sonra yalnızca 14 m düz gidip görevi bitiriyor. Son ölçümün 8. koşusunda bu yüzden 3. parkurdan 0 aldı: renkler 18 m'den yakında okunuyor, o mesafede hedef kameranın görüş açısının (±34,5°) dışındaydı (38° ve fazlası). Bitirmeden önce sağa sola dönüp aramalı. Aynı yerleşimi denemek için: `ros2 run sim_control batch src/sim_files/basic_scripts/otonom.py -n 1 --seed 8 --speed 2`.
2. **Örnek otonomide çarpmalar**: 10 koşunun 5'inde toplam 6 çarpma (3 sarı engel, 3 turuncu sınır şamandırası); en pahalısı 4. koşu, 8,9 puan.
3. **Kodu gözden geçirme**.

## Son ölçüm (28 Aralık 2026)

`11b8a8f` sürümü, `otonom.py -n 10 -j 1 --speed 2`, tohum 1-10, kırmızı hedef, 20 N:

| | Sonuç |
|---|---|
| Ortalama | 243,6 ± 31,7 / 255 |
| En az, ortanca, en çok | 153,8 / 254,5 / 255 |
| Görevi tamamlayan | 9 / 10 (8. koşu hedefi bulamadı) |
| Çarpmasız, devrilen | 5, 0 |
| Parkur 1, 2, 3 ortalaması | 53,9 / 55, 99,6 / 100, 90 / 100 |

Aynı gün bütün testler geçti: `sim_control` 307, `water_physics` 12, `gazebo_deneme.py` 6 kontrol.

## Bilgisayar uyarısı (27 Aralık 2026)

Geliştirme bilgisayarında aynı anda dört simülasyon çalışırken üç dakika içinde Python, Gazebo ve Linux çekirdeği ayrı ayrı çöktü (`kernel NULL pointer dereference`, `mod_memcg_lruvec_state`). Birbirinden ilgisiz programların çökmesi donanım ya da çekirdek sorununu düşündürür, kesin değil. Çökmeden sonra Gazebo açılmıyor; önce bilgisayarı yeniden başlatın. Tekrarlarsa BIOS'ta bellek hızını (XMP) varsayılana alıp MemTest86 ile belleği deneyin. O zamana kadar toplu denemeyi `-j 1` ile çalıştırın.

## Bitenler

- Gerçek tekne: 32 kg, iki W30, VLP-16, OAK-D (`ship.urdf`). Motorlar komut kesilince 1 saniyede durur.
- Parkurlar (Mısır, Norveç, TEKNOFEST), hakem, kayıt ve kayıtları izleme.
- TEKNOFEST 2026 şamandıraları: 30 × 50 cm turuncu sınır ve sarı engel, 64 × 95 cm hedef; GPS noktaları GN1-GN5; tohumla değişen yerleşim.
- Şamandıra zincirinin ağırlığı fizikte sayılıyor: şamandıralar artık doğru su çizgisinde yüzüyor.
- Motor arızası, acil durdurma düğmesi, telsiz kopması (`/ground_station/heartbeat`, `/ground_station/autonomous`).
- Aynı ağdaki iki simülasyon karışmaz; başka bilgisayardan dinlemek için `network:=true`.
- `controller:=true` kontrolcü yazılmamışsa baştan ve açık bir mesajla durur.
- Eski simülasyon günlükleri `~/.ros/ituas/gunlukler` altında saklanır (son 20).
- Örnek otonomi (`otonom.py`) ve toplu deneme (`ros2 run sim_control batch`).
- Docker kalıbı ve GitHub'da otomatik test: 27 Aralık 2026'da `380c959` ile geçti. Sonraki `11b8a8f` `[skip ci]` ile atıldığı için orada denenmedi.
- `sim_control` README'si: `batch.py` ve ayar sayısı eklendi.
- Hakem haritasında GPS noktaları ve imlecin enlem/boylamı.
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
