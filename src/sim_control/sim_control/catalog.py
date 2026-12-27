"""Simulasyonun butun ayarlari. Panel, launch dosyasi ve kayitli ayar dosyalari hep bu listeden okur.

Yeni bir fizik ayari: water_physics/src/hydro/Settings.hh ile buraya ayni anahtarla eklenir.
Yeni bir sensor bozucu: sensors/ icinde Effect sinifindan turetilir, buraya kendiliginden gelir.
"""
from .parameters import Catalog, Group, Section
from .parameters import Parameter as P
from .sensors import registry

DIRECTION = 'Gittiği yön: 0° = +x, 90° = +y'


def _scaled(key, title, hint):
    return Group(title, (P(f'force.{key}_scale', 'Çarpan', 1.0, 0, 5, 0.05,
                           hint='1 = hesaplanan değer. Gerçek tekneyle ölçüm yapınca ayarlayın'),),
                 f'force.{key}', hint=hint)


def _toggle(key, title, hint):
    return Group(title, (), key, hint=hint)


WORLD = Section('Ortam', (
    Group('Yer', (
        P('world.environment', 'Ortam', 'golet', choices=(
            ('golet', 'İTÜ göleti (arazi, ağaçlar, kıyı)'), ('acik_su', 'Açık su (boş)'))),
        P('world.trees', 'Ağaç ve binalar', True, hint='Yavaş bilgisayarda kapatın'),
        P('world.buoys_float', 'Şamandıralar yüzsün', True,
          hint='Açık: dalgayla oynar, çarpınca itilir. Kapalı: yerinden kımıldamaz'),
        P('world.speed', 'Hız', 1.0, 0, 20, 0.5, '×', '1: gerçek zaman. 0: bilgisayarın yettiği kadar hızlı (toplu deneme için)'),
        P('world.window', 'Gazebo penceresi', True, hint='Kapalıyken daha hızlı çalışır; sensörler yine yayınlanır'),
        P('world.sun_elevation', 'Güneş yüksekliği', 60.0, 3, 90, 1, '°', 'Alçak güneş kamerada parlama yapar'),
        P('world.sun_azimuth', 'Güneşin yönü', -11.0, -180, 180, 1, '°', '0° = +x tarafında'),
    )),
    Group('Tekne', (
        P('world.boat', 'Model', 'ship', choices=(
            ('ship', '2026 teknesi (32 kg, 2 × W30)'), ('boat_2025', '2025 modeli (2,4 m, 99 kg)')),
          hint='2025 modeli gerçek tekneden çok büyük ve ağır; yalnızca eski kodu denemek için'),
        P('world.friction', 'Temas sürtünmesi', 0.3, 0, 1.5, 0.05,
          hint='Gövdenin şamandıra, iskele ve kıyıya sürtünmesi. Islak plastik 0.2-0.4, lastik takoz 0.8'),
    )),
    Group('Başlangıç konumunu elle ver', (
        P('world.start_x', 'x', 0.0, -200, 200, 0.5, 'm'),
        P('world.start_y', 'y', 0.0, -200, 200, 0.5, 'm'),
        P('world.start_yaw', 'Yön', 0.0, -180, 180, 5, '°'),
    ), 'world.start_custom', False, 'Kapalıyken tekne parkurun başlangıcında, parkur yoksa ortada başlar'),
    Group('Takılı sensörler', (
        P('world.lidar', 'Lidar  /velodyne_points, /scan', True),
        P('world.camera', 'Kamera  /camera/image_raw', True),
        P('world.depth', 'Derinlik kamerası  /camera/depth/image_raw', False),
        P('world.imu', 'IMU  /imu/data', True),
        P('world.gps', 'GPS  /gps/fix', True),
        P('world.sensor_effects', 'Sensör kirliliği düğümü', True,
          hint='Kapalıyken sensörler doğrudan ve kusursuz yayınlanır, Sensörler sekmesi etkisizdir'),
        P('world.sensor_seed', 'Gürültü tohumu', 0, 0, 9999, 1,
          hint='0: gürültü her seferinde farklı. Aynı sayı aynı gürültüyü üretir, deneme tekrarlanabilir'),
    )),
), 'world', 'Bu sekmedeki değişiklikler simülasyon yeniden başlatılınca geçerli olur.')

COURSES = Section('Parkurlar', (
    Group('Mısır', (
        P('world.egypt_task', 'Görev', '9.2', choices=(
            ('9.2', '9.2: Boğaz, 2 kapı'), ('9.3', '9.3: Kıvrımlı kanal'),
            ('9.4', '9.4: Doğru işarete yaklaşma'), ('9.5', '9.5: Yanan gemiyi bulma')),
          hint='Numaralar 2026 kural kitabındandır. Çekme testinin (9.1) parkuru yoktur'),
        P('world.egypt_target', 'Aranan işaret', 'kirmizi_hilal', choices=(
            ('kirmizi_hilal', 'Kırmızı hilal'), ('kirmizi_yildiz', 'Kırmızı yıldız'),
            ('yesil_carpi', 'Yeşil çarpı'), ('siyah_carpi', 'Siyah çarpı')),
          hint='9.4\'ün hedefi. Hangisi olduğunu kural kitabı yazmaz; burada yalnızca hakem kullanır'),
    ), 'world.course_egypt', False,
        'ICMTC, Kahire. 2026 kural kitabından; kitapta yazmayan ölçüler tahmindir'),
    Group('Norveç', (
        P('world.norway_task', 'Görev', '1', choices=(
            ('1', '1: GPS noktaları ve 10 kapı'), ('2', '2: Yön işaretleri'),
            ('3.1', '3.1: Engel tekne sancaktan'), ('3.2', '3.2: Engel tekne karşıdan, ansızın döner'),
            ('4.1', '4.1: Yanaşma, 2 m yer'), ('4.2', '4.2: Paralel yanaşma, 4 m yer')),
          hint='Numaralar 2025 el kitabındandır. 2027\'de 1 ve 2 tek görev oldu, engel tekne 2, yanaşma 3. '
               '4. görev bunların karışımı, yarışmada açıklanacak'),
        P('world.norway_seed', 'Rastgelelik tohumu', 0, 0, 9999, 1,
          hint='Engel teknenin yeri ve açısı. 0: her başlatmada değişir. Aynı sayı aynı karşılaşmayı üretir'),
    ), 'world.course_norway', False,
        'Njord Challenge, Trondheim. 2027 yerleşimi henüz yayınlanmadı: 2025 çizimleri, 2027 şamandıraları'),
    Group('TEKNOFEST', (
        P('world.target', 'Hedef rengi', 'kirmizi', choices=(('kirmizi', 'Kırmızı'), ('koyu_yesil', 'Yeşil'), ('siyah', 'Siyah')),
          hint='3. parkurda değilecek hedef. Yarışmada alana girince söylenir; burada yalnızca hakem kullanır'),
        P('world.course_seed', 'Yerleşim tohumu', 0, 0, 9999, 1,
          hint='0: 2025 yerleşimi. Başka sayı: kapıların sayısı ve yeri, engeller ve hedeflerin sırası değişir. '
               'Şartname yerleşimin yarışma alanına göre değişeceğini yazıyor'),
        P('world.buoy_mass', 'Şamandıra kütlesi', 0.0, 0, 120, 1, 'kg',
          '0: su çizgisi gövdenin ortasına yakın olacak kütle (sınır ve engel 4 kg, hedef 71 kg)'),
    ), 'world.course', False, '2026 şartnamesinin şamandıraları: 11 + 17 kapı, 12 engel, 3 hedef ve iskele'),
), 'world', 'Aynı anda bir parkur açılabilir. Değişiklikler simülasyon yeniden başlatılınca geçerli olur.', single=True)

WATER = Section('Su ve dalga', (
    Group('Dalga', (
        P('waves.height', 'Yükseklik (Hs)', 0.0, 0, 1.5, 0.01, 'm', 'Belirgin dalga yüksekliği'),
        P('waves.period', 'Periyot', 2.0, 0.6, 12, 0.1, 's'),
        P('waves.direction', 'Yön', 0.0, -180, 180, 5, '°', DIRECTION),
        P('waves.spread', 'Yön dağılımı', 25.0, 0, 80, 1, '°', '0: bütün dalgalar aynı yöne gider'),
        P('waves.from_wind', 'Rüzgârdan hesapla', False,
          hint='Yükseklik, periyot ve yön rüzgâr hızı ile rüzgârın su üstünde aldığı yoldan bulunur'),
        P('waves.fetch', 'Rüzgârın su üstünde aldığı yol', 150.0, 5, 50000, 10, 'm', 'Gölette yaklaşık 150 m'),
        P('waves.regular', 'Düzenli (tek frekans)', False, hint='Test için: karışık deniz yerine tek sinüs dalgası'),
        P('waves.gamma', 'Spektrum sivriliği', 3.3, 1, 7, 0.1, hint='JONSWAP: 1 = açık deniz, 3.3 = genç dalga'),
        P('waves.seed', 'Rastgelelik tohumu', 1.0, 1, 9999, 1, hint='Aynı sayı aynı dalgaları üretir'),
    ), 'waves.enabled'),
    Group('Suyun kendisi', (
        P('water.depth', 'Derinlik', 3.0, 0.3, 100, 0.1, 'm', 'Dalga hızını etkiler'),
        P('water.level', 'Su seviyesi', 0.0, -0.5, 0.5, 0.01, 'm'),
        P('water.temperature', 'Sıcaklık', 18.0, 0, 40, 1, '°C', 'Yoğunluk ve viskoziteyi belirler'),
        P('water.salinity', 'Tuzluluk', 0.0, 0, 45, 1, 'g/kg', 'Gölet 0, Karadeniz 18, Akdeniz 38'),
    )),
), 'physics')

CURRENT = Section('Akıntı', (
    Group('Akıntı', (
        P('current.speed', 'Hız', 0.0, 0, 3, 0.05, 'm/s'),
        P('current.direction', 'Yön', 0.0, -180, 180, 5, '°', DIRECTION),
        P('current.variation', 'Zamanla dalgalanma', 0.0, 0, 1, 0.05, hint='0.2 = hız %20 oynar'),
        P('current.eddy', 'Girdap hızı', 0.0, 0, 1, 0.01, 'm/s', 'Yerden yere değişen karışık akış'),
        P('current.eddy_size', 'Girdap boyu', 3.0, 0.5, 50, 0.5, 'm'),
        P('current.wind_drift', 'Rüzgârın yüzey suyunu sürüklemesi', 0.0, 0, 0.05, 0.005,
          hint='Gerçekte rüzgâr hızının yaklaşık %2\'si: 0.02'),
    ), 'current.enabled'),
), 'physics')

WIND = Section('Rüzgâr', (
    Group('Rüzgâr', (
        P('wind.speed', 'Hız', 0.0, 0, 30, 0.5, 'm/s', '10 m yükseklikteki hız; tekne seviyesinde daha azdır'),
        P('wind.direction', 'Yön', 0.0, -180, 180, 5, '°', DIRECTION),
        P('wind.gust', 'Sağanak şiddeti', 0.0, 0, 0.6, 0.01, hint='Gölet çevresinde tipik 0.2'),
        P('wind.gust_time', 'Sağanak süresi', 4.0, 0.2, 60, 0.5, 's'),
        P('wind.meander', 'Yönün gezinmesi', 0.0, 0, 90, 1, '°'),
    ), 'wind.enabled'),
), 'physics')

FORCES = Section('Sürtünme ve kuvvetler', (
    _scaled('skin_friction', 'Yüzey sürtünmesi', 'Suyun gövdeye sürtünmesi (ITTC-57)'),
    _scaled('wave_making', 'Dalga yapma direnci', 'Teknenin ilerlerken çıkardığı dalgaların direnci (Michell)'),
    _scaled('cross_flow', 'Yanal ve düşey direnç', 'Yana kayarken ve batıp çıkarken gövde altından geçen suyun direnci'),
    _scaled('appendage', 'Takıntı direnci', 'Motor, ayak ve kutu gibi küt parçalar'),
    _scaled('wind', 'Hava direnci', 'Rüzgârın su üstündeki kısma etkisi'),
    _toggle('force.transom', 'Ayna kıç direnci', 'Düz kesilmiş kıçın arkasında oluşan alçak basınç'),
    _toggle('force.waves', 'Dalga kuvveti', 'Dalga basıncı ve gövdenin dalgayı bozması'),
    _toggle('force.added_mass', 'Eklenmiş kütle', 'Tekneyle birlikte hızlanan su'),
    _toggle('force.radiation', 'Dalga yayma sönümü', 'Sallanan teknenin yaydığı dalgalar'),
    _toggle('force.slamming', 'Çarpma darbesi', 'Suya hızlı giriş'),
    _toggle('force.lift', 'Gövde kaldırması', 'Açıyla ilerlerken oluşan yan kuvvet ve savrulma momenti'),
), 'physics', 'Bir kuvveti kapatmak onu fizikten tamamen çıkarır; gerçekçi sonuç için hepsi açık kalmalı.')

MOTOR = Section('Motor ve yük', (
    Group('İtki sınırı', (
        P('motor.power', 'Batarya gücü', 1.0, 0, 1, 0.05, hint='0.8: azami itki %80\'e düşer'),
        P('motor.timeout', 'Komut kesilince dur', 1.0, 0, 60, 0.5, 's',
          'Bu süre itki komutu gelmezse motorlar durur. 0: son komut süresiz geçerli'),
    )),
    Group('Acil durdurma', (), 'fault.stop', False,
          'Motorların enerjisini keser; üst çubuktaki Acil durdur düğmesi de bunu yapar'),
    Group('Motor arızası', (
        P('fault.left', 'Sol motorda kalan itki', 1.0, 0, 1, 0.05, hint='0: durmuş, 0.4: pervaneye ot dolanmış, 1: sağlam'),
        P('fault.right', 'Sağ motorda kalan itki', 1.0, 0, 1, 0.05),
        P('fault.after', 'Başlama anı', 0.0, 0, 3600, 5, 's', 'Motorların ilk çalışmasından bu kadar sonra. 0: baştan arızalı'),
    )),
    _toggle('motor.lag', 'Motor gecikmesi', 'Pervane komutu yaklaşık 0,13 saniyede yakalar'),
    _toggle('motor.inflow', 'Hızla itki kaybı', 'Tekne hızlandıkça pervane daha az iter'),
    _toggle('motor.ventilation', 'Hava emme', 'Pervane yüzeye yaklaşınca itki düşer'),
    _toggle('motor.dead_zone', 'ESC ölü bölgesi', 'Çok küçük komutlarda motor dönmez'),
    _toggle('motor.reaction', 'Pervane ters torku', 'Dönen pervanenin gövdeyi ters yöne çevirmesi'),
    Group('Ek yük', (
        P('payload.mass', 'Kütle', 0.0, 0, 60, 0.5, 'kg', 'Modeldeki 32 kg\'ın üstüne eklenir (faydalı yük)'),
        P('payload.x', 'Konum x', 0.0, -0.6, 0.7, 0.01, 'm', 'İleri artı'),
        P('payload.y', 'Konum y', 0.0, -0.4, 0.4, 0.01, 'm', 'Sola artı'),
        P('payload.z', 'Konum z', 0.0, -0.4, 0.5, 0.01, 'm', 'Yukarı artı'),
    )),
), 'physics')

SENSORS = tuple(Section(title, groups, 'sensors', hint) for title, groups, hint in registry.sections())

CATALOG = Catalog((WORLD, COURSES, WATER, CURRENT, WIND, FORCES, MOTOR) + SENSORS)
