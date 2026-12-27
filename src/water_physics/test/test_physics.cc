// Fizik cekirdeginin testleri. Gazebo gerekmez:
//   colcon test --packages-select water_physics && colcon test-result --verbose
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <random>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <gtest/gtest.h>

#include "../src/hydro/BoatModel.hh"
#include "../src/hydro/BuoyModel.hh"
#include "../src/hydro/Encounter.hh"

using namespace ituas;

namespace
{
constexpr double kStep = 0.004;
constexpr double kPi = 3.14159265358979323846;

/// Gazebo'nun yerine gecen basit kati cisim cozucu (yari ortuk Euler). Model: BoatModel ya da BuoyModel
template<class Model>
class Simulation
{
  public: Simulation(Model _model, const MassProperties &_mass, double _height)
    : model(std::move(_model)), mass(_mass)
  {
    this->body.position.z() = _height;
  }

  public: void run(double _seconds, double _dt = kStep)
  {
    for (int i = 0; i < std::lround(_seconds / _dt); ++i)
      this->step(_dt);
  }

  public: bool finite() const
  {
    return this->body.position.allFinite() && this->body.velocity.allFinite() && this->body.angular.allFinite();
  }
  /// Direkle dusey arasindaki aci, derece
  public: double tilt() const
  {
    return std::acos(std::clamp((this->body.rotation * Eigen::Vector3d::UnitZ()).z(), -1.0, 1.0)) * 180.0 / kPi;
  }

  public: Environment env;
  public: Model model;
  public: BodyState body;
  public: bool locked{false};           // true: cisim yerinden kimildamaz (duvara dayali)

  private: void step(double _dt)
  {
    this->env.update(this->time);
    this->model.step(this->body, this->env, _dt);
    this->time += _dt;
    if (this->locked)
      return;
    BodyState &b = this->body;
    const Eigen::Matrix3d rot = b.rotation.toRotationMatrix(), inertia = rot * this->mass.inertia * rot.transpose();
    const Eigen::Vector3d arm = rot * this->mass.com;
    const Eigen::Vector3d force = this->model.force() - Eigen::Vector3d(0, 0, this->mass.mass * kGravity);
    const Eigen::Vector3d torque = this->model.torque() - arm.cross(this->model.force());
    const Eigen::Vector3d speed = b.velocity + b.angular.cross(arm) + _dt / this->mass.mass * force;
    const Eigen::Vector3d center = b.position + arm + _dt * speed;
    b.angular += _dt * inertia.ldlt().solve(torque - b.angular.cross(inertia * b.angular));
    const double angle = _dt * b.angular.norm();
    if (angle > 1e-14)
      b.rotation = (Eigen::AngleAxisd(angle, b.angular.normalized()) * b.rotation).normalized();
    const Eigen::Vector3d moved = b.rotation * this->mass.com;
    b.position = center - moved;
    b.velocity = speed - b.angular.cross(moved);
  }

  private: MassProperties mass;
  private: double time{0.0};
};

constexpr double kMass = 32.24, kForward = 75.5, kReverse = 56.9;      // kg; N, motor basina

/// ship.urdf'teki tekne; baska kutlede atalet orantili degisir
Simulation<BoatModel> boat(double _mass = kMass)
{
  static const HullModel hull = HullModel::load(HULL_FILE);
  MassProperties m;
  m.mass = _mass;
  m.com = Eigen::Vector3d(-0.0431, -0.0070, -0.0506);
  m.inertia << 2.468, 0.022, -0.132, 0.022, 3.513, 0.037, -0.132, 0.037, 3.825;
  m.inertia *= _mass / kMass;
  std::vector<Thruster> motors;
  for (const double side : {1.0, -1.0})
  {
    Thruster::Config c;
    c.position = Eigen::Vector3d(-0.475, side > 0 ? 0.249 : -0.272, -0.392);
    c.hand = side;
    c.diameter = 0.0761;
    c.kt = 0.26;
    c.kq = 0.035;
    c.j0 = 0.93;
    c.maxForward = kForward;
    c.maxReverse = kReverse;
    motors.emplace_back(c);
  }
  BoatModel model(hull, m, motors);
  const double height = model.equilibriumHeight(1000.0);
  return Simulation<BoatModel>(std::move(model), m, height);
}

void throttle(Simulation<BoatModel> &_s, double _left, double _right)
{
  _s.model.thrusters[0].command(_left);
  _s.model.thrusters[1].command(_right);
}

double forwardSpeed(const Simulation<BoatModel> &_s)
{
  return (_s.body.rotation.inverse() * _s.body.velocity).x();
}
}  // namespace

class Boat : public ::testing::Test
{
  protected: void SetUp() override
  {
    if (!std::ifstream(HULL_FILE))
      GTEST_SKIP() << HULL_FILE << " yok";
  }
};

TEST_F(Boat, KendiAgirligiKadarSuIter)
{
  for (const double mass : {5.2, 20.0, kMass, 45.0})
  {
    auto s = boat(mass);
    s.run(10.0);
    const double density = s.env.water.density;
    EXPECT_NEAR(s.model.diagnostics().volume * density, mass, 0.01 * mass) << mass << " kg";
    EXPECT_LT(s.tilt(), 6.0);
  }
}

TEST_F(Boat, DuvariMotorItkisiyleIter)
{
  auto s = boat();
  s.locked = true;
  throttle(s, 15.0, 15.0);
  s.run(3.0);
  EXPECT_NEAR(s.model.force().x(), 30.0, 0.5);
}

TEST_F(Boat, SonHizAdimBoyunaBagliDegil)
{
  std::vector<double> speeds;
  for (const double dt : {0.002, 0.004, 0.008})
  {
    auto s = boat();
    throttle(s, 10.0, 10.0);
    s.run(20.0, dt);
    speeds.push_back(forwardSpeed(s));
  }
  EXPECT_NEAR(speeds[0], 1.07, 0.10);
  EXPECT_NEAR(speeds[1], speeds[0], 0.02);
  EXPECT_NEAR(speeds[2], speeds[0], 0.03);
}

TEST_F(Boat, DurgunSudaTamGazdaDevrilmez)
{
  for (const double mass : {27.0, kMass, 40.0})
    for (const double side : {1.0, -1.0})                // -1: oldugu yerde donus
    {
      auto s = boat(mass);
      throttle(s, side > 0 ? kForward : -kReverse, kForward);
      double worst = 0.0;
      for (int i = 0; i < 150; ++i)
      {
        s.run(0.1);
        worst = std::max(worst, s.tilt());
      }
      EXPECT_LT(worst, 45.0) << mass << " kg";           // gaz birden acilinca burun bir an 35-40 derece kalkar
      EXPECT_LT(s.tilt(), 15.0) << mass << " kg";
      if (side > 0)
        EXPECT_GT(forwardSpeed(s), 2.0) << mass << " kg";
    }
}

TEST_F(Boat, HicbirBaslangictaPatlamaz)
{
  std::mt19937 rng(1);
  const auto random = [&rng](double _lo, double _hi) {return std::uniform_real_distribution<>(_lo, _hi)(rng);};
  for (int i = 0; i < 100; ++i)
  {
    auto s = boat(std::array<double, 4>{5.2, 20.0, kMass, 55.0}[i % 4]);
    s.body.position.z() = random(-1.5, 1.5);
    s.body.rotation = Eigen::Quaterniond(random(-1, 1), random(-1, 1), random(-1, 1), random(-1, 1)).normalized();
    s.body.velocity = Eigen::Vector3d(random(-5, 5), random(-5, 5), random(-5, 5));
    s.body.angular = Eigen::Vector3d(random(-5, 5), random(-5, 5), random(-5, 5));
    throttle(s, random(-kReverse, kForward), random(-kReverse, kForward));
    if (i % 2)
    {
      s.env.set("waves.height", random(0.05, 0.8));
      s.env.set("waves.period", random(1.2, 4.0));
      s.env.set("wind.speed", random(0.0, 20.0));
      s.env.set("current.speed", random(0.0, 1.5));
    }
    for (int k = 0; k < 40; ++k)
    {
      s.run(0.1, i % 3 ? 0.004 : 0.008);
      ASSERT_TRUE(s.finite()) << "deneme " << i;
      ASSERT_LT(s.body.velocity.norm(), 15.0) << "deneme " << i;
      ASSERT_LT(s.body.angular.norm(), 40.0) << "deneme " << i;
    }
  }
}

TEST_F(Boat, ArizaliMotorTekneyiDondururAcilDurdurmaKeser)
{
  auto s = boat();
  const auto push = [&](double _seconds) {
    for (Thruster &t : s.model.thrusters)
      t.command(20.0);
    s.run(_seconds);
  };
  ASSERT_TRUE(s.env.set("fault.left", 0.0) && s.env.set("fault.after", 3.0));
  push(2.0);
  EXPECT_NEAR(s.model.thrusters[0].thrust(), s.model.thrusters[1].thrust(), 1.0);     // ariza henuz baslamadi
  push(3.0);
  EXPECT_NEAR(s.model.thrusters[0].thrust(), 0.0, 1.0);
  EXPECT_GT(s.model.thrusters[1].thrust(), 10.0);
  EXPECT_GT(s.body.angular.z(), 0.1);                      // sag motor tekneyi sola dondurur
  s.env.set("fault.stop", 1.0);
  push(2.0);
  EXPECT_NEAR(s.model.thrusters[1].thrust(), 0.0, 0.5);
}

TEST(Sea, IstenenYukseklikteDalgaUretir)
{
  Environment env;
  env.set("waves.height", 0.4);
  env.set("waves.period", 3.0);
  env.set("water.depth", 20.0);
  double sum = 0.0, square = 0.0;
  const int n = 40000;
  for (int i = 0; i < n; ++i)
  {
    env.update(20.0 + 0.1 * i);
    const double eta = env.sea.elevation(0.0, 0.0);
    sum += eta;
    square += eta * eta;
  }
  EXPECT_NEAR(4.0 * std::sqrt(square / n - sum / n * sum / n), 0.4, 0.03);
}

TEST(Buoy, SuCizgisindeYuzerVeDogrulur)
{
  BuoyModel::Config c;
  for (int i = 0; i <= 12; ++i)          // 0,3 m yaricapli kure
    c.profile.push_back({-0.3 * std::cos(i * kPi / 12), 0.3 * std::sin(i * kPi / 12)});
  c.moored = false;
  MassProperties m;
  const double volume = BuoyModel(c, m).designVolume();
  EXPECT_NEAR(volume, 2.0 / 3.0 * kPi * 0.027, 0.002);
  Environment water;
  water.update(0.0);
  m.mass = volume * water.water.density;
  m.com.z() = -0.1;
  m.inertia = Eigen::Vector3d(0.075, 0.075, 0.03).asDiagonal() * m.mass;
  Simulation<BuoyModel> s(BuoyModel(c, m), m, 0.0);
  s.body.rotation = Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitY());
  s.run(60.0);
  EXPECT_NEAR(s.body.position.z(), 0.0, 0.01);
  EXPECT_LT(s.tilt(), 2.0);
}

/// Dibinde agirlik olan, zincirli bir silindir (TEKNOFEST hedefi): 0,32 m yaricap, 0,95 m boy, 0,3 m su cekimi
TEST(Buoy, ZincirinAgirligiTasinirVeSilindirFirtinadaDevrilmez)
{
  BuoyModel::Config c;
  for (double z : {-0.3, 0.0, 0.65})
    c.profile.push_back({z, 0.32});
  c.chainWeight = 100.0;
  MassProperties m;
  m.mass = 0.3 * kPi * 0.32 * 0.32 * 1000.0 - c.chainWeight / 9.8;
  m.com.z() = -0.12;
  m.inertia = Eigen::Vector3d(0.08, 0.08, 0.045).asDiagonal() * m.mass;
  Simulation<BuoyModel> calm(BuoyModel(c, m), m, 0.0), storm(BuoyModel(c, m), m, 0.0);
  calm.run(30.0);
  EXPECT_NEAR(calm.body.position.z(), 0.0, 0.01);          // zincir sayilmasa 3 cm yukarida yuzerdi
  EXPECT_LT(calm.tilt(), 1.0);
  ASSERT_TRUE(storm.env.set("waves.height", 0.5) && storm.env.set("waves.period", 3.0) && storm.env.set("wind.speed", 12.0));
  double worst = 0.0;
  for (int i = 0; i < 120; ++i)
  {
    storm.run(0.5);
    worst = std::max(worst, storm.tilt());
  }
  EXPECT_TRUE(storm.finite());
  EXPECT_LT(worst, 60.0);
}

/// Hedef dumduz giderken iki teknenin en yakin gectigi mesafe. _speed: hedefin hizi, _late: engel tekne kalktiktan
/// _late saniye sonra hedefin hizi _after olur
double closest(Encounter &_e, double _speed, double _late = 1e9, double _after = 0.0)
{
  Eigen::Vector2d boat(0, 0);
  double best = 1e9, moving = 0.0;
  for (int i = 0; i < 40000; ++i)
  {
    boat.x() += (moving > _late ? _after : _speed) * kStep;
    _e.step(boat, kStep);
    moving += _e.waiting() ? 0.0 : kStep;
    best = std::min(best, (_e.position() - boat).norm());
  }
  return best;
}

TEST(Encounter, DikGelenTekneCarpismaRotasindadir)
{
  for (double degrees : {80.0, 90.0, 100.0})
    for (double speed : {0.5, 1.03, 1.5})          // gorevin hizi 2 knot = 1.03 m/s
    {
      const double a = degrees * kPi / 180.0;
      const Eigen::Vector2d meet(32, 0), way(std::cos(a), std::sin(a));
      Encounter e({{meet - 20 * way, meet + 15 * way}, meet, {0, 0}, 1.286});
      EXPECT_LT(closest(e, speed), 0.4) << degrees << " derece, " << speed << " m/s";
    }
}

TEST(Encounter, KarsidanGelenTekneAnsizinHedefeDoner)
{
  for (double x : {26.0, 38.0})
  {
    Encounter steady({{{x + 20, -6.7}, {x, -6.7}, {x, 15}}, {x, 0}, {0, 0}, 1.286});
    EXPECT_NEAR(std::abs(steady.heading()), kPi, 1e-9);       // once karsidan, paralel
    EXPECT_LT(closest(steady, 1.03), 0.4) << x;
    // Hedef engel tekne kalktiktan sonra yavaslasa da donusteki hizina gore rota secer
    Encounter slowed({{{x + 20, -6.7}, {x, -6.7}, {x, 15}}, {x, 0}, {0, 0}, 1.286});
    EXPECT_LT(closest(slowed, 1.03, 5.0, 0.8), 0.6) << x;
  }
}

TEST(Encounter, HedefGelmedenKalkmazDonunceBastanBaslar)
{
  const Eigen::Vector2d start(32, -20);
  Encounter e({{start, {32, 15}}, {32, 0}, {0, 0}, 1.286});
  for (int i = 0; i < 20000; ++i)
    e.step({0.0, 0.0}, kStep);
  EXPECT_TRUE(e.waiting());
  closest(e, 1.03);
  EXPECT_FALSE(e.waiting());
  EXPECT_NEAR(e.speed(), 0.0, 1e-9);                          // gecti ve durdu
  EXPECT_NEAR(e.position().y(), 15.0, 3.0);
  e.step({1.0, 0.5}, kStep);                                  // hedef basa dondu
  EXPECT_TRUE(e.waiting());
  EXPECT_LT((e.position() - start).norm(), 1e-9);
  EXPECT_LT(closest(e, 1.03), 0.4);
}
