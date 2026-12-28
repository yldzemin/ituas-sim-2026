# Yapılacaklar

Simülasyonda yapılanlar, sıradaki işler ve bekleyenler. Her iş bitince bu dosya da güncellenip push'lanır; iş yarıda kalırsa buradan devam edilir. Çalışılan dal: `parkur-kayit-hakem`.

Başka bilgisayarda devam etmek için: `git fetch && git switch parkur-kayit-hakem && colcon build`. Yarışma dokümanları `docs/` klasöründe.

## Sıradaki işler (önem sırasıyla)

1. **Örnek otonomiyi görmediği yerleşimlerde ölçmek**: çarpma düzeltmesi tohum 1-10'a bakılarak yapıldı ve orada 10 / 10 tam puan alıyor. Tohum 11-20 henüz denenmedi; sonuç daha düşük çıkabilir.
2. **Ağ kopunca simülasyon duruyor**: ölçüm sırasında Wi-Fi koptuğu anda Gazebo'nun haberleşmesi kesildi (`Network is unreachable`), koşu yarım kaldı. Denenecek çözüm: `network:=false` iken Gazebo'yu yalnızca bu bilgisayara bağlamak (`GZ_IP=127.0.0.1`).
3. **`gazebo_deneme.py` GitHub'da üst üste iki kez başarısız oldu** (28 Aralık): önceki beş kontrol geçti, `ros2 param set /disturbance fault.stop true` komutu `Node not found` verdi. Bu bilgisayarda geçiyor. Komut, düğüm bulunana kadar yeniden denenmeli.
4. **Kodu gözden geçirme**.

## Son ölçüm (28 Aralık 2026)

`otonom.py -n 10 -j 1 --speed 2`, tohum 1-10, kırmızı hedef, 20 N:

| | İlk hâli | Hedef arama düzeltmesi | Çarpma düzeltmesi |
|---|---|---|---|
| Ortalama | 243,6 ± 31,7 / 255 | 253,7 ± 2,3 / 255 | 255 ± 0 / 255 |
| En az, ortanca, en çok | 153,8 / 254,5 / 255 | 247,5 / 254,5 / 255 | 255 / 255 / 255 |
| Görevi tamamlayan | 9 / 10 | 10 / 10 | 10 / 10 |
| Çarpmasız, devrilen | 5, 0 | 5, 0 | 10, 0 |
| Ortalama süre | | 134 s | 145 s |

Tekne artık fren yaptığı için biraz daha yavaş. İkinci sütunda 6. koşu tekrarlandı: ilkinde Wi-Fi kopunca simülasyon durdu ve 127,3 puanda kaldı. O koşu sayılırsa ortalama 240,9.

Testler: `sim_control` 312 testin hepsi bu kodla geçti. `water_physics` (12) ve `gazebo_deneme.py` (6 kontrol) aynı gün, çarpma düzeltmesinden önce geçti; o kodlar değişmedi.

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
- Docker kalıbı ve GitHub'da otomatik test: 27 Aralık 2026'da `a89e9ff` ile geçti. `932a768` kodunu da içeren `7ff8a0f` 28 Aralık'ta geçti.
- `sim_control` README'si: `batch.py` ve ayar sayısı eklendi.
- Örnek otonomide hedef arama (28 Aralık 2026): hedef görünmüyorsa tekne GN5'te durup rotanın iki yanına bakar, 7 ve 14 m ileride tekrarlar. Önceden düz gidip görevi bitiriyordu (8. koşu). Hedef bilerek görüş dışına alınarak 2. ve 8. yerleşimde denendi, ikisinde de bulundu.
- Örnek otonomide çarpmalar (28 Aralık 2026): şamandıraya fazla yaklaşınca yana kaçar, önü kapanınca yavaşlar ya da geri iter, seçtiği kapıyı kolay bırakmaz, dönemeçte iki ayrı kapının şamandıralarını tek kapı sanmaz.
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
