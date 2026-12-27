# water_physics

Teknenin, şamandıraların ve su yüzeyinin fiziği. Kuvvetler tek noktadan ve sabit katsayılarla verilmez; gövdenin gerçek şeklinden, her adımda (4 ms) yeniden hesaplanır. Gazebo'da görünen dalga, teknenin altındaki dalganın aynısıdır.

## Neler hesaplanıyor?

| Etki | Nasıl |
|---|---|
| Kaldırma ve dalga basıncı | Gövde ağının 1820 üçgeni anlık su yüzeyinde kesilir, ıslak yüzeyde basınç toplanır |
| Dalga | JONSWAP spektrumu, yön dağılımı ve su derinliği. İstenirse rüzgârdan hesaplanır |
| Eklenmiş kütle | Tekneyle birlikte hızlanan su. Kesit kesit potansiyel çözüm ve uç düzeltmesi |
| Dalga yayma sönümü | Sallanan teknenin çıkardığı dalgalar, hafızalı model |
| Yüzey sürtünmesi | ITTC-1957 |
| Dalga yapma direnci | Michell integrali, iki yüzerin dalgalarının girişimi dahil |
| Diğer gövde kuvvetleri | Ayna kıç direnci, yan ve düşey akış direnci, suya çarpma, gövde kaldırması, savrulma momenti |
| Motor | Devir gecikmesi, hızla itki kaybı, hava emme, ters tork, ESC ölü bölgesi, batarya durumu |
| Akıntı | Ortalama hız, zamanla dalgalanma, girdaplar, rüzgârın yüzey suyunu sürüklemesi |
| Rüzgâr | Yükseklikle değişen hız, sağanak, yönün gezinmesi |
| Şamandıra | Dalgayla oynayan, çarpınca itilen, zincirle bağlı yüzen cisim |

Her biri panelden ya da `ros2 param set /disturbance force.lift false` gibi komutlarla ayrı ayrı kapatılabilir. Ayarların tamamı [`src/hydro/Settings.hh`](src/hydro/Settings.hh) içindedir.

## Ne kadar doğru?

Sonuçlar kuramla ve bağımsız çözümlerle karşılaştırıldı. **Gerçek tekneyle ölçüm yapılmadı.**

| Kontrol | Sonuç |
|---|---|
| Dalgadaki dalma, yalpa ve baş-kıç hareketi (5-35 kg, 4 yön) | Periyot 1,6 s ve üstünde 3B panel çözümünden (Capytaine) en çok %7 fark |
| Aynısı, 1,3 s periyotta | 5-20 kg'da en çok %10, 35 kg'da %50'ye varan fark |
| Kesitlerin eklenmiş kütlesi | Kuramdan %1-4 fark |
| Dalga yapma direnci | Bağımsız integralden %1-5 fark |
| Karışık denizin yüksekliği | 0,40 m istendi, 0,40 m ölçüldü |
| Şamandıranın düşey salınımı | 1,33 s; kuram 1,29 s |
| Duvara dayanan tekne | 30 N itkide duvara 30 N |
| Dayanıklılık | 700 rastgele duruş, hız, ağırlık ve dalgada (2-8 ms adım) hesap hiç bozulmadı |

Duran suda, dalgasız:

| Tekne ağırlığı | Su çekimi | Toplam 20 N itkide hız | Toplam 60 N (tam gaz) itkide hız |
|---|---|---|---|
| 5,2 kg (modeldeki) | 5,4 cm | 1,8 m/s | 3,3 m/s |
| 10 kg | 7,8 cm | 1,5 m/s | 2,9 m/s |
| 20 kg | 11,7 cm | 1,3 m/s | 2,2 m/s |
| 35 kg | 16,4 cm | 1,1 m/s | 1,8 m/s |

### Bilinen sınırlar

- 1 saniyeden kısa dalgada teknenin tepkisi gerçeğin iki katına kadar sapabilir, çünkü iki yüzerin birbirini etkilemesi hesaplanmıyor. Gölette rüzgârın çıkardığı dalga bu aralıktadır (6 m/s rüzgârda 4 cm, 0,6 s), ama tekneyi zaten 1°'den az sallar.
- Direnç katsayıları literatürdendir; aşağıdaki ölçümlerle teknenize göre ayarlanabilir.
- Tekne suyu bozmaz: arkasında iz dalgası görünmez, çıkardığı dalga şamandıraları oynatmaz.
- Kırılan dalga ve sığ suda artan direnç yoktur.

## Gerçek tekneyle ayarlama

| Ölçüm | Ayar |
|---|---|
| Teknenin ağırlığı ve ağırlık merkezi | `payload.mass`, `payload.x/y/z` ya da `ship.urdf` içindeki `<inertial>` |
| Bilinen itkide son hız, motor kapanınca yavaşlama | `force.appendage_scale` (motorlar ve ayaklar, en büyük pay), sonra `force.skin_friction_scale` |
| Rüzgârda sürüklenme | `force.wind_scale` |
| Yana itince yavaşlama | `force.cross_flow_scale` |
| Motorun duran suda en büyük itkisi, pervane çapı | `ship.urdf` içindeki `<thruster>` bölümü |

Bulunan değerler panelden **Kaydet…** ile dosyaya yazılıp `config:=` ile kullanılabilir.

## Dosyalar

| Dosya | Görevi |
|---|---|
| `src/hydro/Settings.hh` | Bütün ayarlar ve sınırları |
| `src/hydro/Environment.*` | Dalga, akıntı, rüzgâr, suyun yoğunluğu ve viskozitesi |
| `src/hydro/HullModel.*` | Gövde ağı, kesitler, eklenmiş kütle, dalga yapma direnci tablosu |
| `src/hydro/BoatModel.*` | Tekneye etkiyen kuvvetler ve hareket denklemi |
| `src/hydro/BuoyModel.*` | Şamandıra ve zinciri |
| `src/hydro/Encounter.*` | Engel teknenin yolu: ne zaman kalkacağı ve çarpışma rotası |
| `src/gazebo/WaterWorld.cc` | World eklentisi: ortak su. Ayarları `/ituas/physics/set` Gazebo konusundan alır |
| `src/gazebo/BoatHydro.cc` | Tekne eklentisi: kuvvetleri uygular, her kuvvetin değerini `/model/boat/hydro` Gazebo konusunda yayınlar |
| `src/gazebo/Buoy.cc`, `src/gazebo/WaterSurface.cc` | Şamandıra eklentisi ve su yüzeyinin görüntüsü |
| `src/gazebo/Vessel.cc` | Engel tekne eklentisi (Njord görev 3). Yolunu izler, dalgayla oynar, çarpınca itilir |
| `src/gazebo/Touch.cc` | Teknenin değdiği modellerin adını `/model/boat/contacts` Gazebo konusunda yayınlar |
| `models/ituas_water/` | Su yüzeyi modeli |
| `scripts/disturbance_node.py` | Fizik ayarlarını ROS parametresi yapar (`/disturbance`) |
| `tools/hull_mesh.py` | STL'den su fiziğinin kullandığı kapalı gövde ağını üretir |
| `tools/hull_collision.py` | STL'den çarpışma kutularını üretir |

`src/hydro` Gazebo'dan bağımsızdır. Teknenin STL'i değişince repo ana klasöründe `./collision_guncelle.sh` çalıştırmak yeterlidir.

Kendi world dosyanızda su olması için dosyaya şunları ekleyin:

```xml
<plugin filename="libItuasWaterWorld.so" name="ituas::WaterWorld"/>
<include><uri>ituas_water</uri></include>
```

## Testler

```bash
colcon test --packages-select water_physics
colcon test-result --verbose
```

Fizik çekirdeğini Gazebo olmadan sınar: yüzme dengesi, duvara itme, son hız, tam gazda devrilmeme, dalga yüksekliği, şamandıranın dengesi ve rastgele başlangıçlarda hesabın bozulmaması. Fizik kodunu değiştirdikten sonra çalıştırın.

## VRX dosyaları

`src/` klasörünün kökündeki dosyalar (`Wavefield`, `PolyhedraBuoyancyDrag`, `PolyhedronVolume`, `ShapeVolume`, `USVWind`, `WaveVisual`) ve `models/coast_waves`, https://github.com/osrf/vrx adresinden (jazzy dalı, commit 7609d1bd) değiştirilmeden alınmıştır ve Apache License 2.0 ile lisanslıdır (bkz. LICENSE). Simülasyon artık bunları kullanmıyor; bu eklentileri çağıran eski world dosyaları çalışsın diye derlenmeye devam ediyorlar.
