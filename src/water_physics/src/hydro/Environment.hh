// Teknenin icinde bulundugu ortam: su, dalga, akinti ve ruzgar.
//
// Gazebo'dan bagimsizdir. Ayni surecteki butun eklentiler (tekne, su yuzeyi, yuzen cisimler) tek bir
// Environment nesnesini paylasir; boylece herkes ayni dalgayi gorur.
#ifndef ITUAS_HYDRO_ENVIRONMENT_HH_
#define ITUAS_HYDRO_ENVIRONMENT_HH_

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "Settings.hh"

namespace ituas
{
constexpr double kGravity = 9.8;  // m/s^2, world dosyasiyla ayni

/// Sicaklik ve tuzluluktan yogunluk ve kinematik viskozite
struct WaterProperties
{
  double density{1000.0};     // kg/m^3
  double viscosity{1.05e-6};  // m^2/s
  static WaterProperties at(double _temperature, double _salinity);
};

/// Dogrusal dalga alani: farkli yon, boy ve fazda bilesenlerin toplami.
///
/// Karisik deniz JONSWAP spektrumundan uretilir, dalga boylari su derinligine gore hesaplanir.
/// Ayar degisince su seviyesi siceramaz: yukseklik yumusakca degisir, periyot/yon degisince eski deniz
/// sonerken yenisi buyur.
class SeaState
{
  public: static constexpr int kPerTrain = 40;
  public: static constexpr int kMax = 2 * kPerTrain;

  /// Bir noktadaki su durumu. head: dalganin basinc yuksekligi (m), derinlikle azalir
  public: struct Sample
  {
    float eta{0}, head{0};
    float u{0}, v{0}, w{0};
    float ax{0}, ay{0}, az{0};
    Eigen::Vector3d velocity() const {return {u, v, w};}
    Eigen::Vector3d acceleration() const {return {ax, ay, az};}
  };

  /// Gorselin cizebilmesi icin tek bilesen: eta = amplitude * cos(kx x + ky y - omega t + phase)
  public: struct Component
  {
    double amplitude, kx, ky, omega, phase;
  };

  /// Hedef denizi belirler (yumusak gecisle uygulanir)
  public: void request(const Settings::Waves &_w, double _windSpeed, double _windDirDeg, double _depth);

  /// _drift: akintinin dalgalari o ana kadar tasidigi yol
  public: void update(double _t, const Eigen::Vector2d &_drift);

  public: Sample at(double _x, double _y, double _z) const;
  public: double elevation(double _x, double _y) const;

  /// Yuzeyin cikabilecegi en buyuk yukseklik (guvenli ust sinir)
  public: double maxElevation() const {return this->bound;}

  /// Etkin yukseklik ve periyot (kirilma siniri ya da ruzgar hesabi uygulandiktan sonra)
  public: double height() const {return this->trains[0].level;}
  public: double period() const {return this->trains[0].spec.period;}
  public: double direction() const {return this->trains[0].spec.direction;}

  public: std::vector<Component> components() const;
  public: void reset();

  /// omega^2 = g k tanh(k h) denkleminin cozumu
  public: static double waveNumber(double _omega, double _depth);

  private: struct Spec
  {
    bool regular{false};
    double period{2.0}, direction{0.0}, spread{0.0}, gamma{3.3}, depth{3.0};
    std::uint32_t seed{1};
    bool operator==(const Spec &_o) const;
  };

  private: struct Train
  {
    Spec spec;
    std::vector<Component> unit;   // Hs = 1 m icin bilesenler
    std::vector<double> k;
    double level{0.0};             // anlik Hs
    double goal{0.0};
    double weight{1.0};
  };

  private: static Train build(const Spec &_spec);

  private: Train trains[2];        // [0]: etkin deniz, [1]: sonmekte olan eski deniz
  private: Spec wanted;
  private: double wantedHeight{0.0};
  private: bool started{false};
  private: double fade{1.0};       // 0 -> 1: eskiden yeniye gecis
  private: double lastTime{0.0};
  private: double bound{0.0};
  private: float depth{3.0f};

  // Hizli hesap icin duz diziler (o anki genlik ve fazlar)
  private: int n{0};
  private: alignas(32) float amp[kMax]{}, kx[kMax]{}, ky[kMax]{}, k[kMax]{}, dirx[kMax]{}, diry[kMax]{};
  private: alignas(32) float psi[kMax]{}, gk[kMax]{}, gko[kMax]{}, e0[kMax]{}, norm[kMax]{};
  private: std::vector<Component> current;
};

/// Akinti: ortalama hiz + zamanla dalgalanma + konuma gore degisen girdaplar
class CurrentField
{
  public: CurrentField();
  public: void update(double _t, double _dt, const Settings::Current &_c, const Eigen::Vector2d &_wind);
  public: const Eigen::Vector2d &mean() const {return this->uniform;}
  public: const Eigen::Vector2d &drift() const {return this->travelled;}
  public: Eigen::Vector2d at(double _x, double _y) const;
  public: void reset();

  private: static constexpr int kModes = 14;
  private: struct Mode {double kx, ky, omega, phase;} modes[kModes];
  private: Eigen::Vector2d base{0, 0}, uniform{0, 0}, travelled{0, 0};
  private: double noise{0.0}, eddy{0.0}, eddySize{3.0}, time{0.0};
  private: std::mt19937 rng{7};
};

/// Ruzgar: yukseklikle artan ortalama hiz + sagnak + yon gezinmesi
class WindField
{
  public: void update(double _dt, const Settings::Wind &_w);
  /// Su yuzeyinden _height metre yukseklikteki hiz
  public: Eigen::Vector2d at(double _height) const {return this->reference * profile(_height);}
  /// 10 m'deki anlik hiz
  public: const Eigen::Vector2d &reference10() const {return this->reference;}
  public: void reset();
  public: static double profile(double _height);

  private: Eigen::Vector2d base{0, 0}, reference{0, 0};
  private: double along{0.0}, across{0.0}, turn{0.0};
  private: std::mt19937 rng{11};
};

/// Hepsini bir arada tutan ve ayarlari uygulayan sinif
class Environment
{
  /// Ayni world'deki eklentiler icin ortak nesne. _world: o world'e ozgu herhangi bir adres
  public: static std::shared_ptr<Environment> shared(const void *_world);

  /// Is parcacigi guvenli: ayar bir sonraki adimda uygulanir. Bilinmeyen anahtar icin false
  public: bool set(const std::string &_key, double _value);
  /// Is parcacigi guvenli: istenen ayarlarin tamami
  public: Settings requested() const;

  /// Simulasyon adiminda bir kez hesaplar; ayni _t ile tekrar cagrilirsa bir sey yapmaz
  public: void update(double _t);

  public: const Settings &settings() const {return this->active;}
  /// Ayarlar her degistiginde artar
  public: std::uint64_t revision() const {return this->changes;}

  /// Noktadaki toplam su hizi: akinti + girdap + dalga
  public: Eigen::Vector3d waterVelocity(const Eigen::Vector3d &_p) const;

  public: SeaState sea;
  public: CurrentField current;
  public: WindField wind;
  public: WaterProperties water;

  private: void reset();
  private: mutable std::mutex mutex;
  private: Settings pending, active;
  private: bool dirty{true};
  private: std::uint64_t changes{0};
  private: double time{-1.0};
};
}  // namespace ituas

#endif
