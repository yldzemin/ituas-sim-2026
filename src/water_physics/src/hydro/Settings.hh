// Su fiziginin butun ayarlari.
//
// Her alanin bir metin anahtari vardir ("waves.height" gibi). Panel, launch dosyasi, world dosyasi ve
// /ituas/physics/set konusu hep ayni anahtarlari kullanir. Yeni ayar eklemek icin alani ilgili yapiya
// koyup visit() listesine bir satir eklemek yeterlidir.
#ifndef ITUAS_HYDRO_SETTINGS_HH_
#define ITUAS_HYDRO_SETTINGS_HH_

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <type_traits>

namespace ituas
{
struct Settings
{
  /// Suyun kendisi
  struct Water
  {
    double level{0.0};         // m, durgun su yuzeyinin z'si
    double depth{3.0};         // m, dalga hizini etkiler
    double temperature{18.0};  // C, yogunluk ve viskoziteyi belirler
    double salinity{0.0};      // g/kg: golet 0, Karadeniz 18, Akdeniz 38
  } water;

  /// Dalga (yonler: dalganin gittigi taraf, derece, dunya x ekseninden)
  struct Waves
  {
    bool enabled{true};
    bool regular{false};     // true: tek frekansli duzenli dalga, false: gercekci karisik deniz
    bool fromWind{false};    // true: yukseklik, periyot ve yon ruzgardan hesaplanir
    double height{0.0};      // m, belirgin dalga yuksekligi Hs (duzenli dalgada tepe-cukur H)
    double period{2.0};      // s, tepe periyodu
    double direction{0.0};
    double spread{25.0};     // derece, yon dagilimi (0: hepsi ayni yone)
    double gamma{3.3};       // JONSWAP sivriligi (1: Pierson-Moskowitz)
    double fetch{150.0};     // m, ruzgarin su ustunde kat ettigi yol (golet boyu)
    double seed{1.0};
  } waves;

  /// Akinti (yon: suyun gittigi taraf)
  struct Current
  {
    bool enabled{true};
    double speed{0.0};       // m/s
    double direction{0.0};
    double variation{0.0};   // hizin zamanla dalgalanma orani (0.2 = %20)
    double eddy{0.0};        // m/s, girdap hizinin etkin degeri
    double eddySize{3.0};    // m, tipik girdap boyu
    double windDrift{0.0};   // ruzgarin yuzey suyunu surukleme orani (tipik 0.02)
  } current;

  /// Ruzgar (10 m yukseklikteki hiz; yon: ruzgarin estigi taraf)
  struct Wind
  {
    bool enabled{true};
    double speed{0.0};       // m/s
    double direction{0.0};
    double gust{0.0};        // turbulans siddeti (0.15 = %15)
    double gustTime{4.0};    // s, sagnak suresi
    double meander{0.0};     // derece, yonun yavas gezinmesi
  } wind;

  /// Kuvvetler: her biri ayri acilip kapatilabilir, carpanla ayarlanabilir
  struct Force
  {
    bool waves{true};        // dalga basinci ve kirinimi
    bool addedMass{true};    // tekneyle birlikte hizlanan su
    bool radiation{true};    // teknenin cikardigi dalgalarin sonumu (hafizali)
    bool slamming{true};     // suya carpma darbesi
    bool lift{true};         // yan kayarken ve trimliyken govdenin urettigi kaldirma
    bool skinFriction{true};
    bool crossFlow{true};
    bool waveMaking{true};
    bool transom{true};      // ayna kic direnci
    bool appendage{true};    // motor, ayak, kutu gibi kunt parcalarin direnci
    bool wind{true};
    double skinFrictionScale{1.0};
    double crossFlowScale{1.0};
    double waveMakingScale{1.0};
    double appendageScale{1.0};
    double windScale{1.0};
  } force;

  /// Itki sistemi
  struct Motor
  {
    bool lag{true};          // motorun devir alma suresi
    bool inflow{true};       // hizlandikca pervane itkisinin dusmesi
    bool ventilation{true};  // pervane yuzeye yaklasinca itki kaybi
    bool deadZone{true};     // ESC olu bolgesi
    bool reaction{true};     // pervanenin govdeye uyguladigi ters tork
    double power{1.0};       // batarya durumu: 1 dolu, 0.8 ise itki siniri %80
    double timeout{1.0};     // s, bu kadar komut gelmezse motorlar durur (0: son komut suresiz gecerli)
  } motor;

  /// Arizalar ve acil durdurma
  struct Fault
  {
    double left{1.0};        // sol motorda kalan itki orani: 0 durmus, 0.4 pervaneye ot dolanmis
    double right{1.0};
    double after{0.0};       // s, ariza motorlarin ilk calismasindan bu kadar sonra baslar
    bool stop{false};        // acil durdurma: komut ne olursa olsun motorlar enerjisiz
  } fault;

  /// Tekneye sonradan eklenen yuk (batarya, faydali yuk). Konum: base_link'e gore
  struct Payload
  {
    double mass{0.0};        // kg
    double x{0.0};
    double y{0.0};
    double z{0.0};
  } payload;

  /// Butun alanlari (anahtar, alan) olarak gezer
  template<class S, class F>
  static void visit(S &s, F &&f)
  {
    f("water.level", s.water.level);
    f("water.depth", s.water.depth);
    f("water.temperature", s.water.temperature);
    f("water.salinity", s.water.salinity);

    f("waves.enabled", s.waves.enabled);
    f("waves.regular", s.waves.regular);
    f("waves.from_wind", s.waves.fromWind);
    f("waves.height", s.waves.height);
    f("waves.period", s.waves.period);
    f("waves.direction", s.waves.direction);
    f("waves.spread", s.waves.spread);
    f("waves.gamma", s.waves.gamma);
    f("waves.fetch", s.waves.fetch);
    f("waves.seed", s.waves.seed);

    f("current.enabled", s.current.enabled);
    f("current.speed", s.current.speed);
    f("current.direction", s.current.direction);
    f("current.variation", s.current.variation);
    f("current.eddy", s.current.eddy);
    f("current.eddy_size", s.current.eddySize);
    f("current.wind_drift", s.current.windDrift);

    f("wind.enabled", s.wind.enabled);
    f("wind.speed", s.wind.speed);
    f("wind.direction", s.wind.direction);
    f("wind.gust", s.wind.gust);
    f("wind.gust_time", s.wind.gustTime);
    f("wind.meander", s.wind.meander);

    f("force.waves", s.force.waves);
    f("force.added_mass", s.force.addedMass);
    f("force.radiation", s.force.radiation);
    f("force.slamming", s.force.slamming);
    f("force.lift", s.force.lift);
    f("force.skin_friction", s.force.skinFriction);
    f("force.cross_flow", s.force.crossFlow);
    f("force.wave_making", s.force.waveMaking);
    f("force.transom", s.force.transom);
    f("force.appendage", s.force.appendage);
    f("force.wind", s.force.wind);
    f("force.skin_friction_scale", s.force.skinFrictionScale);
    f("force.cross_flow_scale", s.force.crossFlowScale);
    f("force.wave_making_scale", s.force.waveMakingScale);
    f("force.appendage_scale", s.force.appendageScale);
    f("force.wind_scale", s.force.windScale);

    f("motor.lag", s.motor.lag);
    f("motor.inflow", s.motor.inflow);
    f("motor.ventilation", s.motor.ventilation);
    f("motor.dead_zone", s.motor.deadZone);
    f("motor.reaction", s.motor.reaction);
    f("motor.power", s.motor.power);
    f("motor.timeout", s.motor.timeout);

    f("fault.left", s.fault.left);
    f("fault.right", s.fault.right);
    f("fault.after", s.fault.after);
    f("fault.stop", s.fault.stop);

    f("payload.mass", s.payload.mass);
    f("payload.x", s.payload.x);
    f("payload.y", s.payload.y);
    f("payload.z", s.payload.z);
  }

  /// Anahtarla ayarlar; bilinmeyen anahtar ya da sayi olmayan deger icin false doner
  bool set(const std::string &key, double value)
  {
    if (!std::isfinite(value))
      return false;
    bool found = false;
    visit(*this, [&](const char *name, auto &field) {
      if (key != name)
        return;
      using T = std::decay_t<decltype(field)>;
      if constexpr (std::is_same_v<T, bool>)
        field = value != 0.0;
      else
        field = value;
      found = true;
    });
    if (found)
      this->sanitize();
    return found;
  }

  std::map<std::string, double> dump() const
  {
    std::map<std::string, double> out;
    visit(*this, [&](const char *name, const auto &field) {out[name] = static_cast<double>(field);});
    return out;
  }

  /// Fiziksel olarak anlamsiz degerleri sinirlar
  void sanitize()
  {
    const auto lim = [](double &v, double lo, double hi) {v = std::clamp(v, lo, hi);};
    lim(water.depth, 0.2, 5000.0);
    lim(water.temperature, 0.0, 40.0);
    lim(water.salinity, 0.0, 45.0);
    lim(waves.height, 0.0, 15.0);
    lim(waves.period, 0.4, 25.0);
    lim(waves.spread, 0.0, 80.0);
    lim(waves.gamma, 1.0, 7.0);
    lim(waves.fetch, 5.0, 1.0e6);
    lim(current.speed, 0.0, 5.0);
    lim(current.variation, 0.0, 1.0);
    lim(current.eddy, 0.0, 2.0);
    lim(current.eddySize, 0.5, 100.0);
    lim(current.windDrift, 0.0, 0.1);
    lim(wind.speed, 0.0, 60.0);
    lim(wind.gust, 0.0, 1.0);
    lim(wind.gustTime, 0.2, 120.0);
    lim(wind.meander, 0.0, 90.0);
    lim(motor.power, 0.0, 1.0);
    lim(motor.timeout, 0.0, 60.0);
    lim(fault.left, 0.0, 1.0);
    lim(fault.right, 0.0, 1.0);
    lim(fault.after, 0.0, 3600.0);
    lim(payload.mass, 0.0, 200.0);
    for (double *scale : {&force.skinFrictionScale, &force.crossFlowScale, &force.waveMakingScale,
        &force.appendageScale, &force.windScale})
      lim(*scale, 0.0, 20.0);
  }
};
}  // namespace ituas

#endif
