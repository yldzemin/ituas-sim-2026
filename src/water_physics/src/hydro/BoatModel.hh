// Yuzen cismin uzerindeki butun kuvvetler ve bunlardan cikan ivme.
//
// Her adimda:
//   1. Govde aginin her kosesinde anlik su yuksekligi, basinci ve hizi bulunur.
//   2. Ucgenler su yuzeyinde kesilir. Islak kisimda basinc + surtunme, kuru kisimda ruzgar toplanir.
//   3. Her dilimde suya gore hiz ve ivmeden eklenmis kutle, carpma ve yan direnc; her yuzerde cikardigi
//      dalganin sonumu bulunur.
//   4. Dalga yapma direnci, ayna kic, govde kaldirmasi ve pervaneler eklenir.
//   5. (M + A + dt D) a = F denklemi cozulur; F'ye carpma gibi dis kuvvetler de katilir (OutsideForce).
//      Eklenmis kutle hafif teknede kendi kutlesinden buyuk oldugu icin ivmeyle carpilip acik (explicit)
//      uygulansaydi simulasyon patlardi.
#ifndef ITUAS_HYDRO_BOATMODEL_HH_
#define ITUAS_HYDRO_BOATMODEL_HH_

#include <array>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "Environment.hh"
#include "HullModel.hh"

namespace ituas
{
using Vector6 = Eigen::Matrix<double, 6, 1>;   // [kuvvet, tork]
using Matrix6 = Eigen::Matrix<double, 6, 6>;

/// Motor + pervane. Komut, duran suda istenen itkidir (N)
class Thruster
{
  public: struct Config
  {
    std::string joint;
    Eigen::Vector3d position{0, 0, 0};   // govde ekseninde
    Eigen::Vector3d axis{1, 0, 0};       // itkinin yonu
    double diameter{0.06};               // m
    double kt{0.1746};                   // duran suda itki katsayisi: T = kt rho n^2 D^4
    double kq{0.025};                    // tork katsayisi: Q = kq rho n^2 D^5
    double j0{0.8};                      // itkinin sifirlandigi ilerleme orani V / (n D)
    double maxForward{30.0};             // N
    double maxReverse{30.0};             // N
    double lag{0.13};                    // s, devir alma zaman sabiti
    double deadZone{0.15};               // N, bunun altindaki komutta pervane donmez
    double hand{1.0};                    // +1 sag, -1 sol donuslu pervane
  };
  public: explicit Thruster(const Config &_c) : cfg(_c) {}
  public: void command(double _newton) {this->cmd = _newton;}
  /// _advance: suyun pervaneye gelme hizi, _depth: pervane merkezinin anlik derinligi, _power: verilebilen itki orani
  public: void step(double _dt, double _advance, double _depth, double _density,
    const Settings::Motor &_m, double _power);
  public: const Config &config() const {return this->cfg;}
  public: double thrust() const {return this->force;}
  public: double torque() const {return this->moment;}
  public: double revolutions() const {return this->n;}      // devir/s, isaretli
  public: double immersion() const {return this->wet;}      // 0: disarida, 1: tam verimli
  public: void reset() {this->n = this->force = this->moment = 0.0;}

  private: Config cfg;
  private: double cmd{0}, n{0}, force{0}, moment{0}, wet{1};
};

struct BodyState
{
  Eigen::Vector3d position{0, 0, 0};                             // link orijini, dunya
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d velocity{0, 0, 0};                             // link orijininin hizi, dunya
  Eigen::Vector3d angular{0, 0, 0};                              // dunya
};

struct MassProperties
{
  double mass{1.0};
  Eigen::Vector3d com{0, 0, 0};                                  // govde ekseninde
  Eigen::Matrix3d inertia{Eigen::Matrix3d::Identity()};          // agirlik merkezinde, govde ekseninde
};

/// Modelin bilmedigi kuvvet: carpma, zemine oturma, elle itme... Fizik motoru bunu yalnizca kuru kutleye
/// uygular; oysa cismin cevresindeki su da hizlanmak zorundadir. Beklenen ve gerceklesen hizin farkindan
/// olculur ve bir sonraki adimin cozumune katilir. Boylece carpismada toplam momentum suyla birlikte korunur.
/// Hizlar agirlik merkezinde ve dunya eksenindedir: motor da hizi dunya ekseninde ilerletir.
class OutsideForce
{
  /// Dis kuvvetin son adimda verdigi ivme
  public: Vector6 acceleration(const Vector6 &_velocity) const
  {
    return this->dt > 0.0 ? Vector6((_velocity - this->expected) / this->dt) : Vector6(Vector6::Zero());
  }
  /// _velocity: dis kuvvet olmazsa bu adimin sonunda olacak hiz
  public: void expect(const Vector6 &_velocity, double _dt) {this->expected = _velocity; this->dt = _dt;}
  public: void reset() {this->dt = 0.0;}

  private: Vector6 expected{Vector6::Zero()};
  private: double dt{0.0};
};

/// Kuvvet turleri (gosterge ve testler icin ayri ayri tutulur)
enum class Load
{
  Pressure, Inertia, Radiation, Slamming, Lift, SkinFriction, CrossFlow, WaveMaking, Transom,
  Appendage, Wind, Thrust, Payload, Count
};
const char *loadName(Load _l);

class BoatModel
{
  public: struct Diagnostics
  {
    std::array<Vector6, static_cast<std::size_t>(Load::Count)> loads;   // govde ekseni, agirlik merkezi
    double volume{0};            // m^3, itilen su
    double draft{0};             // m, yuzerlerin ortalama batmasi
    double speedThroughWater{0};  // m/s, suya gore ileri hiz
    double waterHeight{0};       // m, tekne altindaki anlik su seviyesi
    Eigen::Vector2d current{0, 0};
    Eigen::Vector2d wind{0, 0};
    Vector6 acceleration{Vector6::Zero()};
    Matrix6 addedMass{Matrix6::Zero()};
    const Vector6 &of(Load _l) const {return this->loads[static_cast<std::size_t>(_l)];}
  };

  public: BoatModel(HullModel _hull, const MassProperties &_mass, std::vector<Thruster> _thrusters);

  /// Bir adimin kuvvetlerini hesaplar. _env once update(t) ile guncellenmis olmalidir
  public: void step(const BodyState &_s, const Environment &_env, double _dt);

  /// Fizik motoruna uygulanacak kuvvet ve tork: dunya ekseni, link orijininde.
  /// Yercekimi dahil degildir (motor kendisi uygular)
  public: const Eigen::Vector3d &force() const {return this->outForce;}
  public: const Eigen::Vector3d &torque() const {return this->outTorque;}

  /// Duran suda dengede yuzdugu link yuksekligi (su seviyesine gore)
  public: double equilibriumHeight(double _density, double _extraMass = 0.0) const;

  public: void reset();
  public: const Diagnostics &diagnostics() const {return this->diag;}
  public: const HullModel &hull() const {return this->model;}
  public: std::vector<Thruster> thrusters;

  private: struct Memory {double x1{0}, x2{0};};                 // dalga sonumunun hafizasi
  private: struct StripState
  {
    double area{0}, previous{-1};
    SectionState section;                                        // batan kesit
    double yFast{0}, ySlow{0}, zFast{0};                         // eklenmis kutle / (rho dx), uc kaybi dahil
    double endZ{0};                                              // dusey uc kaybi carpani
    Eigen::Vector3d flow{0, 0, 0}, accel{0, 0, 0};               // suyun hizi ve ivmesi, govde ekseninde
    Eigen::Vector3d rel{0, 0, 0};                                // dilimin suya gore hizi
    Vector6 jy{Vector6::Zero()}, jz{Vector6::Zero()};            // yanal ve dusey kuvvetin kollari
    Memory heave, sway;                                          // yuzerin ortalama hareketinden sapma
  };
  private: struct Corner                                         // ag kosesinin anlik durumu
  {
    Eigen::Vector3d r{0, 0, 0};                                  // agirlik merkezine gore
    Eigen::Vector3d flow{0, 0, 0};                               // dalga hizi, govde ekseninde
    double depth{0};                                             // anlik su yuzeyinden derinlik
    double head{0};                                              // basinc yuksekligi (yuzeyde 0)
  };
  private: struct WetBody
  {
    double volume{0}, draft{0}, area{0};                         // area: en buyuk batan kesit
    double back{0}, length{0};                                   // islak kismin kic ucu ve boyu
    double endY{1}, endZ{1};                                     // uc kaybinin govde ortalamasi
    Memory heave, sway;                                          // yuzerin ortalama hareketi
  };
  private: struct Frame;                                         // adim boyunca sabit buyuklukler

  private: void samplePoints(const BodyState &_s, const Environment &_env, Frame &_f);
  private: void integrateSurface(const Environment &_env, Frame &_f);
  private: void wetTriangle(Frame &_f, const HullTriangle &_t, const Corner &_a, const Corner &_b,
    const Corner &_c, double _area);
  private: void dryTriangle(Frame &_f, const HullTriangle &_t, const Eigen::Vector3d &_c, double _area);
  private: void measureBodies();
  private: void addStrips(const BodyState &_s, const Environment &_env, Frame &_f);
  private: void radiate(std::size_t _body, Frame &_f);
  private: void addBodies(const Environment &_env, Frame &_f);
  private: void addParts(const BodyState &_s, const Environment &_env, Frame &_f);
  private: void addThrusters(const BodyState &_s, const Environment &_env, Frame &_f);
  private: void solve(const BodyState &_s, Frame &_f);

  private: HullModel model;
  private: MassProperties mass;
  private: std::vector<Corner> corners;
  private: std::vector<StripState> stripStates;
  private: std::vector<WetBody> wetBodies;
  private: std::vector<double> partVolume;
  private: Diagnostics diag;
  private: OutsideForce outside;
  private: double worked{0.0};                                   // s, motorlarin ilk calismasindan beri gecen sure
  private: Eigen::Vector3d outForce{0, 0, 0}, outTorque{0, 0, 0};
};
}  // namespace ituas

#endif
