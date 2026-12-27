#include "BoatModel.hh"

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

namespace ituas
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kAirDensity = 1.225;
constexpr double kFormFactor = 1.12;        // ince govdede viskoz basinc payi (1 + k)
constexpr double kCrossDragY = 0.9;         // yan akista V/U kesit
constexpr double kCrossDragZ = 0.7;         // dusey akista V/U kesit
constexpr double kHullAirDrag = 0.9;        // govdenin su ustu kismi
constexpr double kWakeSpeed = 0.4;          // ayna kicin hemen arkasindaki suyun goreli hizi
constexpr double kFrontShare = 0.65;        // kunt cisim direncinin on yuz payi (kalani arka emme)
constexpr double kBluffAddedMass = 0.6;     // kunt parcanin eklenmis kutlesi / ittigi su
constexpr double kDry = 1e-7;               // m^2, bundan kucuk kesit kuru sayilir

/// Hareket eden yuzerin cikardigi dalganin hafizasi: x'' + d1 x' + d0 x = V, F = -c x'.
/// w0 / sqrt(g / genislik), d1 / w0 ve c / (d0 * eklenmis kutle), hepsi a * (batma / genislik)^p bicimindedir.
/// Kendi yuzerimizin 3B dalga cozumunden (Capytaine; 5, 10, 20 ve 35 kg) bulundu; yasadan sapma en cok %3.
struct Radiation
{
  double w, wPower, d, dPower, r, rPower;
  struct Values {double d0, d1, ratio;};
  Values at(double _draft, double _beam) const
  {
    const double beam = std::max(_beam, 0.01), tau = std::clamp(_draft / beam, 0.25, 3.0);
    const double w0 = this->w * std::pow(tau, this->wPower) * std::sqrt(kGravity / beam);
    return {w0 * w0, this->d * std::pow(tau, this->dPower) * w0, this->r * std::pow(tau, this->rPower)};
  }
};
constexpr Radiation kHeaveWaves{0.842, -0.175, 1.176, -0.521, 1.371, -0.751};
constexpr Radiation kPitchWaves{1.205, 0.066, 0.764, -0.349, 0.598, -1.059};
constexpr Radiation kSwayWaves{1.173, -0.400, 0.838, -0.062, 1.464, 0.466};
constexpr Radiation kYawWaves{1.352, -0.295, 0.637, -0.247, 0.975, 0.042};

/// _r noktasindan _dir yonunde etkiyen birim kuvvetin genel kuvvet vektoru.
/// Ayni vektor hizi da verir: V = J . (v, w)
Vector6 arm(const Eigen::Vector3d &_r, const Eigen::Vector3d &_dir)
{
  Vector6 j;
  j << _dir, _r.cross(_dir);
  return j;
}

double smooth(double _x)
{
  const double x = std::clamp(_x, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

/// Duz levha surtunme katsayisi: cok yavasta laminer (Blasius), sonra ITTC-1957
double frictionCoefficient(double _re)
{
  const double re = std::max(_re, 200.0);
  const double laminar = 1.328 / std::sqrt(re);
  if (re < 5.0e3)
    return laminar;
  const double ittc = 0.075 / std::pow(std::log10(re) - 2.0, 2);
  const double w = smooth((std::log10(re) - std::log10(5.0e3)) / 1.0);
  return laminar + w * (ittc - laminar);
}
}  // namespace

const char *loadName(Load _l)
{
  static const char *names[] = {"pressure", "inertia", "radiation", "slamming", "lift", "skin_friction",
    "cross_flow", "wave_making", "transom", "appendage", "wind", "thrust", "payload"};
  return names[static_cast<std::size_t>(_l)];
}

//////////////////////////////////////////////////////////////////////////////////////////// Pervane
void Thruster::step(double _dt, double _advance, double _depth, double _density,
  const Settings::Motor &_m, double _power)
{
  const double d4 = std::pow(this->cfg.diameter, 4), unit = this->cfg.kt * _density * d4;
  double t = std::clamp(this->cmd, -this->cfg.maxReverse * _power, this->cfg.maxForward * _power);
  if (_m.deadZone && std::abs(t) < this->cfg.deadZone)
    t = 0.0;
  const double target = std::copysign(std::sqrt(std::abs(t) / unit), t);
  this->n = _m.lag ? target + (this->n - target) * std::exp(-_dt / this->cfg.lag) : target;

  // Pervane yuzeye yaklastikca hava emer, ciktikca itki kalmaz
  const double r = 0.5 * this->cfg.diameter;
  this->wet = _m.ventilation ? smooth((_depth + r) / (2.5 * r)) : (_depth > -r ? 1.0 : 0.0);

  // Ilerleme arttikca kanatlarin hucum acisi ve itki duser: T = kt rho D^4 (n|n| - |n| V / (J0 D))
  const double loss = _m.inflow ? std::abs(this->n) * _advance / (this->cfg.j0 * this->cfg.diameter) : 0.0;
  const double load = this->n * std::abs(this->n) - loss;
  const double cap = 1.6 * this->n * this->n;                 // geri kacista kanat stall olur
  this->force = this->wet * unit * std::clamp(load, -cap, cap);
  this->moment = _m.reaction ? -this->cfg.hand * this->cfg.kq / this->cfg.kt * this->cfg.diameter
    * this->force : 0.0;
}

//////////////////////////////////////////////////////////////////////////////////////////// Tekne
struct BoatModel::Frame
{
  const Settings *set{nullptr};
  double dt{0}, rho{1000}, level{0}, cf{0};
  Eigen::Matrix3d rot, inv;               // govde -> dunya, dunya -> govde
  Eigen::Vector3d v, w;                   // agirlik merkezinin hizi ve acisal hiz, govde ekseninde
  Eigen::Vector3d up;                     // dunya +z, govde ekseninde
  Eigen::Vector3d rise;                   // yukarinin kesit duzlemindeki izi; bu yonde birim adim = 1 m
  Eigen::Vector3d current;                // ortalama akinti, govde ekseninde
  Eigen::Vector3d wind;                   // 10 m'deki ruzgar, govde ekseninde
  Eigen::Vector3d origin;                 // agirlik merkezi, dunya
  Matrix6 added{Matrix6::Zero()};         // eklenmis kutle
  Matrix6 slow{Matrix6::Zero()};          // yavas hareketteki eklenmis kutle (Munk momenti icin)
  Matrix6 damping{Matrix6::Zero()};       // ortuk cozum icin dogrusallastirilmis sonum
  Matrix6 cargo{Matrix6::Zero()};
  Eigen::Vector3d flowSum{0, 0, 0};       // govdeyi saran suyun ortalama hizi icin
  double flowWeight{0};
  std::array<Vector6, static_cast<std::size_t>(Load::Count)> load;
  bool waves{false};
  double profile[33];                     // ruzgar profili: 0 .. 2 m, 1/16 m aralikli

  Vector6 &of(Load _l) {return this->load[static_cast<std::size_t>(_l)];}
  Eigen::Vector3d at(const Eigen::Vector3d &_r) const {return this->v + this->w.cross(_r);}
  Eigen::Vector3d world(const Eigen::Vector3d &_r) const {return this->origin + this->rot * _r;}
  double windFactor(double _height) const
  {
    const double x = _height > 0.0 ? std::min(_height, 1.999) * 16.0 : 0.0;
    const int i = static_cast<int>(x);
    return this->profile[i] + (x - i) * (this->profile[i + 1] - this->profile[i]);
  }
};

BoatModel::BoatModel(HullModel _hull, const MassProperties &_mass, std::vector<Thruster> _thrusters)
  : thrusters(std::move(_thrusters)), model(std::move(_hull)), mass(_mass)
{
  this->corners.resize(this->model.vertices.size());
  for (std::size_t i = 0; i < this->corners.size(); ++i)
    this->corners[i].r = this->model.vertices[i] - this->mass.com;
  this->stripStates.resize(this->model.strips.size());
  this->wetBodies.resize(this->model.bodies.size());
  this->partVolume.resize(this->model.parts.size());
  this->reset();
}

void BoatModel::reset()
{
  std::fill(this->stripStates.begin(), this->stripStates.end(), StripState());
  std::fill(this->wetBodies.begin(), this->wetBodies.end(), WetBody());
  for (Thruster &t : this->thrusters)
    t.reset();
  for (Vector6 &l : this->diag.loads)
    l.setZero();
  this->outside.reset();
  this->worked = 0.0;
}

void BoatModel::step(const BodyState &_s, const Environment &_env, double _dt)
{
  Frame f;
  f.set = &_env.settings();
  f.dt = _dt;
  f.rho = _env.water.density;
  f.level = f.set->water.level;
  f.rot = _s.rotation.normalized().toRotationMatrix();
  f.inv = f.rot.transpose();
  f.w = f.inv * _s.angular;
  f.v = f.inv * _s.velocity + f.w.cross(this->mass.com);
  f.up = f.inv.col(2);
  f.rise = Eigen::Vector3d(0.0, f.up.y(), f.up.z()) / std::max(1.0 - f.up.x() * f.up.x(), 0.05);
  f.origin = _s.position + f.rot * this->mass.com;
  const Eigen::Vector2d c = _env.current.at(f.origin.x(), f.origin.y());
  f.current = f.inv * Eigen::Vector3d(c.x(), c.y(), 0.0);
  const Eigen::Vector2d &wind = _env.wind.reference10();
  f.wind = f.inv * Eigen::Vector3d(wind.x(), wind.y(), 0.0);
  f.waves = f.set->force.waves && _env.sea.maxElevation() > 1e-6;
  for (int i = 0; i < 33; ++i)
    f.profile[i] = WindField::profile(i / 16.0);
  for (Vector6 &l : f.load)
    l.setZero();
  const double length = this->model.bodies.empty() ? 0.3 : this->model.bodies[0].length();
  f.cf = frictionCoefficient((f.v - f.current).norm() * length / _env.water.viscosity) * kFormFactor
    * f.set->force.skinFrictionScale;

  this->diag.wind = wind * WindField::profile(0.5);
  this->diag.current = c;
  this->diag.waterHeight = f.waves ? _env.sea.elevation(f.origin.x(), f.origin.y()) : 0.0;

  this->samplePoints(_s, _env, f);
  this->integrateSurface(_env, f);
  this->measureBodies();
  this->addStrips(_s, _env, f);
  this->addBodies(_env, f);
  this->addParts(_s, _env, f);
  this->addThrusters(_s, _env, f);
  this->solve(_s, f);
}

void BoatModel::samplePoints(const BodyState &, const Environment &_env, Frame &_f)
{
  // En yuksek tepenin de ustundeki koseler dalga hesabi gerektirmez
  const double reach = _env.sea.maxElevation() + 0.08;
  for (Corner &c : this->corners)
  {
    const Eigen::Vector3d p = _f.world(c.r);
    const double z = p.z() - _f.level;
    c.depth = c.head = -z;
    c.flow.setZero();
    if (_f.waves && z < reach)
    {
      const SeaState::Sample s = _env.sea.at(p.x(), p.y(), z);
      c.depth = s.eta - z;
      c.head = s.head - z;
      c.flow = _f.inv * s.velocity();
    }
  }
}

void BoatModel::integrateSurface(const Environment &, Frame &_f)
{
  for (StripState &s : this->stripStates)
    s.area = 0.0;
  std::fill(this->partVolume.begin(), this->partVolume.end(), 0.0);
  // Iki kose arasinda su yuzeyinin gectigi nokta: derinlik ve basinc orada sifir
  const auto cut = [](const Corner &_p, const Corner &_q, double &_w) {
    _w = _p.depth / (_p.depth - _q.depth);
    Corner c;
    c.r = _p.r + _w * (_q.r - _p.r);
    c.flow = _p.flow + _w * (_q.flow - _p.flow);
    return c;
  };
  for (const HullTriangle &t : this->model.triangles)
  {
    const Corner *c[3] = {&this->corners[t.v[0]], &this->corners[t.v[1]], &this->corners[t.v[2]]};
    const int wet = (c[0]->depth > 0) + (c[1]->depth > 0) + (c[2]->depth > 0);
    if (wet == 3)
    {
      this->wetTriangle(_f, t, *c[0], *c[1], *c[2], t.area);
      continue;
    }
    const Eigen::Vector3d mid = (c[0]->r + c[1]->r + c[2]->r) / 3.0;
    if (wet == 0)
    {
      this->dryTriangle(_f, t, mid, t.area);
      continue;
    }
    // Su cizgisi ucgeni kesiyor: tek kalan koseyi (k) bul, iki kenari kes
    int k = 0;
    while ((c[k]->depth > 0) != (wet == 1))
      ++k;
    const Corner &lone = *c[k], &a = *c[(k + 1) % 3], &b = *c[(k + 2) % 3];
    double wa, wb;
    const Corner pa = cut(lone, a, wa), pb = cut(lone, b, wb);
    const double tip = t.area * wa * wb, rest = t.area - tip;
    const Eigen::Vector3d tipMid = (lone.r + pa.r + pb.r) / 3.0;
    if (wet == 1)
    {
      this->wetTriangle(_f, t, lone, pa, pb, tip);
      if (rest > 1e-12)
        this->dryTriangle(_f, t, (t.area * mid - tip * tipMid) / rest, rest);
    }
    else
    {
      const double first = t.area * (1.0 - wa);        // islak dortgen: (pa, a, b) + (pa, b, pb)
      this->wetTriangle(_f, t, pa, a, b, first);
      this->wetTriangle(_f, t, pa, b, pb, rest - first);
      this->dryTriangle(_f, t, tipMid, tip);
    }
  }
}

void BoatModel::wetTriangle(Frame &_f, const HullTriangle &_t, const Corner &_a, const Corner &_b,
  const Corner &_c, double _area)
{
  if (_area < 1e-14)
    return;
  const HullPart &part = this->model.parts[_t.part];
  const Eigen::Vector3d sum = _a.r + _b.r + _c.r;
  const double head = _a.head + _b.head + _c.head;
  // Basinc ucgen icinde dogrusal: kuvvet ve moment tam integral
  const Eigen::Vector3d moment = _area / 12.0 * (head * sum + _a.head * _a.r + _b.head * _b.r + _c.head * _c.r);
  const double g = _f.rho * kGravity * part.fill;
  Vector6 &p = _f.of(Load::Pressure);
  p.head<3>() -= g * head * _area / 3.0 * _t.normal;
  p.tail<3>() -= g * moment.cross(_t.normal);
  const double column = -(_a.depth + _b.depth + _c.depth) * _area / 3.0;
  this->partVolume[_t.part] += column * _t.normal.dot(_f.up);

  const Eigen::Vector3d c = sum / 3.0;
  Eigen::Vector3d flow = (_a.flow + _b.flow + _c.flow) / 3.0 + _f.current - _f.at(c);
  if (_t.sheltered && flow.x() < 0.0)
    flow.x() *= kWakeSpeed;
  const double vn = flow.dot(_t.normal);
  if (part.slender)
  {
    // Dilimin iki ucu aciktir; kesit duzleminde olculen yonle bu uclarin payi sifir olur, hacim her egimde dogrudur
    this->stripStates[_t.strip].area += column * _t.normal.dot(_f.rise);
    if (!_f.set->force.skinFriction)
      return;
    const Eigen::Vector3d vt = flow - vn * _t.normal;
    const Eigen::Vector3d force = 0.5 * _f.rho * _f.cf * vt.norm() * _area * vt;
    _f.of(Load::SkinFriction).head<3>() += force;
    _f.of(Load::SkinFriction).tail<3>() += c.cross(force);
  }
  else if (_f.set->force.appendage)
  {
    // Su yuze carpiyorsa basinc, yuzden ayriliyorsa emme
    const double cp = part.cd * (vn < 0 ? kFrontShare : 1.0 - kFrontShare) * _f.set->force.appendageScale;
    const Vector6 j = arm(c, _t.normal);
    _f.of(Load::Appendage) += 0.5 * _f.rho * cp * std::abs(vn) * vn * _area * j;
    _f.damping.noalias() += _f.rho * cp * std::abs(vn) * _area * j * j.transpose();
  }
}

void BoatModel::dryTriangle(Frame &_f, const HullTriangle &_t, const Eigen::Vector3d &_c, double _area)
{
  if (!_f.set->force.wind || _area < 1e-14)
    return;
  const HullPart &part = this->model.parts[_t.part];
  const double height = (_f.origin.z() - _f.level) + _f.up.dot(_c) - this->diag.waterHeight;
  const Eigen::Vector3d flow = _f.windFactor(height) * _f.wind - _f.at(_c);
  const double vn = flow.dot(_t.normal);
  const double cp = (part.slender ? kHullAirDrag : part.cd) * (vn < 0 ? kFrontShare : 1.0 - kFrontShare)
    * _f.set->force.windScale;
  _f.of(Load::Wind) += 0.5 * kAirDensity * cp * std::abs(vn) * vn * _area * arm(_c, _t.normal);
}

void BoatModel::measureBodies()
{
  for (std::size_t k = 0; k < this->model.bodies.size(); ++k)
  {
    const HullBody &b = this->model.bodies[k];
    WetBody &w = this->wetBodies[k];
    w.volume = w.area = w.length = 0.0;
    w.back = b.aft;
    double deepest = 0.0;
    const auto wetLength = [this](int _i) {
      return this->model.strips[_i].dx * std::min(1.0, this->stripStates[_i].section.draft / 0.01);
    };
    for (int i = b.first; i <= b.last; ++i)
    {
      const HullStrip &strip = this->model.strips[i];
      StripState &st = this->stripStates[i];
      st.area = std::clamp(st.area / strip.dx, 0.0, strip.rows.back().area);
      st.section = st.area > kDry ? strip.at(st.area) : SectionState();
      if (w.volume <= 0.0)
        w.back = strip.x - 0.5 * strip.dx;
      w.volume += st.area * strip.dx;
      w.area = std::max(w.area, st.area);
      deepest = std::max(deepest, st.section.draft);
      w.length += wetLength(i);
    }
    w.draft = b.draftFor(w.volume);

    // Su, yuzerin uclarindan one ve arkaya da kacar: uca yakin dilimin eklenmis kutlesi 2B degerinden azdir,
    // tam ucta sifirdir. Kacisin ulastigi uzaklik kesitin boyuyla orantilidir. Bu tek ifade dalma, bas-kic,
    // yanal ve sapma ataletlerini 3B panel cozumune (Capytaine, 5-35 kg) %4 icinde oturtur.
    const double size = std::max(std::sqrt(w.area), 1e-3), depth = std::max(deepest, 1e-3);
    double aft = 0.0, sumY = 0.0, sumZ = 0.0, fullY = 0.0, fullZ = 0.0;
    for (int i = b.first; i <= b.last; ++i)
    {
      StripState &st = this->stripStates[i];
      const double part = wetLength(i), back = aft + 0.5 * part, front = w.length - back;
      aft += part;
      const auto loss = [&](double _reachBack, double _reachFront) {
        return (1.0 - std::exp(-back / _reachBack)) * (1.0 - std::exp(-front / _reachFront));
      };
      st.endZ = loss(0.537 * size, 1.173 * size);
      const double slow = loss(0.448 * depth, 0.724 * depth), dx = this->model.strips[i].dx;
      st.zFast = st.endZ * st.section.azFast;
      st.ySlow = slow * st.section.aySlow;
      st.yFast = loss(0.216 * depth, 0.390 * depth) * st.section.ayFast;
      sumY += dx * st.ySlow;
      sumZ += dx * st.zFast;
      fullY += dx * st.section.aySlow;
      fullZ += dx * st.section.azFast;
    }
    w.endY = fullY > 0.0 ? sumY / fullY : 1.0;
    w.endZ = fullZ > 0.0 ? sumZ / fullZ : 1.0;
  }
}

void BoatModel::addStrips(const BodyState &, const Environment &_env, Frame &_f)
{
  const Settings::Force &on = _f.set->force;
  const bool eddies = _f.set->current.enabled && _f.set->current.eddy > 0.0;
  const Eigen::Vector3d ey = Eigen::Vector3d::UnitY(), ez = Eigen::Vector3d::UnitZ();
  for (std::size_t i = 0; i < this->model.strips.size(); ++i)
  {
    const HullStrip &strip = this->model.strips[i];
    StripState &st = this->stripStates[i];
    st.flow = _f.current;
    st.accel.setZero();
    if (st.area <= kDry)
    {
      st.heave = st.sway = Memory();
      st.previous = 0.0;
      continue;
    }
    const SectionState &sec = st.section;
    const Eigen::Vector3d r = Eigen::Vector3d(strip.x, sec.yc, sec.zc) - this->mass.com;
    const Eigen::Vector3d p = _f.world(r);
    if (eddies)
    {
      const Eigen::Vector2d c = _env.current.at(p.x(), p.y());
      st.flow = _f.inv * Eigen::Vector3d(c.x(), c.y(), 0.0);
    }
    if (_f.waves)
    {
      // Kisa yan dalga kesit genisligi boyunca degisir: iki noktanin (Gauss) ortalamasi alinir
      const Eigen::Vector3d half = _f.rot.col(1) * (0.5 * sec.beam / std::sqrt(3.0));
      const SeaState::Sample left = _env.sea.at(p.x() + half.x(), p.y() + half.y(), p.z() + half.z() - _f.level);
      const SeaState::Sample right = _env.sea.at(p.x() - half.x(), p.y() - half.y(), p.z() - half.z() - _f.level);
      st.flow += _f.inv * (0.5 * (left.velocity() + right.velocity()));
      st.accel = _f.inv * (0.5 * (left.acceleration() + right.acceleration()));
    }
    st.rel = _f.at(r) - st.flow;
    st.jy = arm(r, ey);
    st.jz = arm(r, ez);
    const Vector6 &jy = st.jy, &jz = st.jz;
    const double m = _f.rho * strip.dx;
    _f.flowSum += st.area * strip.dx * st.flow;
    _f.flowWeight += st.area * strip.dx;

    if (on.addedMass)
    {
      // Kirinim, suyun ivmesiyle eklenmis kutlenin carpimidir (kesit dalga boyuna gore ince)
      _f.added.noalias() += m * st.yFast * jy * jy.transpose() + m * st.zFast * jz * jz.transpose();
      _f.of(Load::Inertia) += m * st.yFast * st.accel.y() * jy + m * st.zFast * st.accel.z() * jz;
    }
    _f.slow.noalias() += m * st.ySlow * jy * jy.transpose() + m * st.zFast * jz * jz.transpose();

    if (on.slamming && st.previous >= 0.0)
    {
      // Suya girerken eklenmis kutle buyur: F = V dA/dt. Cikista su serbestce akar, kuvvet yok
      const double rate = m * st.endZ * std::max(0.0, sec.azFast - strip.at(st.previous).azFast) / _f.dt;
      if (st.rel.z() < 0.0)
      {
        _f.of(Load::Slamming) -= rate * st.rel.z() * jz;
        _f.damping.noalias() += rate * jz * jz.transpose();
      }
    }
    st.previous = st.area;

    if (on.crossFlow)
    {
      const double cy = 0.5 * m * kCrossDragY * sec.draft * on.crossFlowScale;
      const double cz = 0.5 * m * kCrossDragZ * sec.beam * on.crossFlowScale;
      const double ay = std::abs(st.rel.y()), az = std::abs(st.rel.z());
      _f.of(Load::CrossFlow) -= cy * ay * st.rel.y() * jy + cz * az * st.rel.z() * jz;
      _f.damping.noalias() += 2.0 * cy * ay * jy * jy.transpose() + 2.0 * cz * az * jz * jz.transpose();
    }
  }
  if (on.radiation)
    for (std::size_t k = 0; k < this->model.bodies.size(); ++k)
      this->radiate(k, _f);
}

/// Hareket eden yuzer dalga cikarir; dalga uzaklasana kadar yuzeri etkilemeye devam eder.
/// Uzun dalgayi yuzer tek bir kaynak gibi yayar: dusey harekette su cizgisi genisligi, yanalda eklenmis kutle
/// agirlikli ortalama hiz. Dilimlerin bu ortalamadan sapmasi (bas-kic, sapma) daha kisa dalga cikarir.
void BoatModel::radiate(std::size_t _body, Frame &_f)
{
  const HullBody &b = this->model.bodies[_body];
  WetBody &body = this->wetBodies[_body];
  if (body.volume < 1e-7)
  {
    body.heave = body.sway = Memory();
    return;
  }
  struct Mean
  {
    Vector6 j{Vector6::Zero()};
    double speed{0}, weight{0}, mass{0};
    void add(double _weight, double _mass, double _speed, const Vector6 &_j)
    {
      this->j += _weight * _j;
      this->speed += _weight * _speed;
      this->weight += _weight;
      this->mass += _mass;
    }
    void finish()
    {
      const double k = 1.0 / std::max(this->weight, 1e-12);
      this->j *= k;
      this->speed *= k;
    }
  } heave, sway;
  double beam = 0.0, draft = 0.0;
  for (int i = b.first; i <= b.last; ++i)
  {
    const StripState &st = this->stripStates[i];
    if (st.area <= kDry)
      continue;
    const double m = _f.rho * this->model.strips[i].dx, plane = st.section.beam * this->model.strips[i].dx;
    heave.add(plane, m * st.zFast, st.rel.z(), st.jz);
    sway.add(m * st.yFast, m * st.yFast, st.rel.y(), st.jy);
    beam += plane * st.section.beam;
    draft += plane * st.section.draft;
  }
  beam /= std::max(heave.weight, 1e-12);
  draft /= std::max(heave.weight, 1e-12);
  heave.finish();
  sway.finish();

  const auto wave = [&_f](Memory &_m, const Radiation::Values &_r, double _mass, double _speed, const Vector6 &_j) {
    const double c = _r.ratio * _mass * _r.d0;
    _m.x2 = (_m.x2 + _f.dt * (_speed - _r.d0 * _m.x1)) / (1.0 + _f.dt * _r.d1 + _f.dt * _f.dt * _r.d0);
    _m.x1 += _f.dt * _m.x2;
    _f.of(Load::Radiation) -= c * _m.x2 * _j;
    _f.damping.noalias() += c * _f.dt * _j * _j.transpose();
  };
  wave(body.heave, kHeaveWaves.at(draft, beam), heave.mass, heave.speed, heave.j);
  wave(body.sway, kSwayWaves.at(draft, beam), sway.mass, sway.speed, sway.j);
  const Radiation::Values pitch = kPitchWaves.at(draft, beam), yaw = kYawWaves.at(draft, beam);
  for (int i = b.first; i <= b.last; ++i)
  {
    StripState &st = this->stripStates[i];
    if (st.area <= kDry)
      continue;
    const double m = _f.rho * this->model.strips[i].dx;
    wave(st.heave, pitch, m * st.zFast, st.rel.z() - heave.speed, st.jz - heave.j);
    wave(st.sway, yaw, m * st.yFast, st.rel.y() - sway.speed, st.jy - sway.j);
  }
}

void BoatModel::addBodies(const Environment &_env, Frame &_f)
{
  const Settings::Force &on = _f.set->force;
  const Eigen::Vector3d ex = Eigen::Vector3d::UnitX(), ey = Eigen::Vector3d::UnitY(),
    ez = Eigen::Vector3d::UnitZ();
  double total = 0.0, drafts = 0.0;
  for (std::size_t k = 0; k < this->model.bodies.size(); ++k)
  {
    const HullBody &b = this->model.bodies[k];
    const WetBody &body = this->wetBodies[k];
    const double volume = body.volume, draft = body.draft;
    total += volume;
    drafts += draft / this->model.bodies.size();
    if (volume < 1e-7)
      continue;
    Eigen::Vector3d flow(0, 0, 0), accel(0, 0, 0);
    double x1 = 0.0, x2 = 0.0, xa = 0.0;              // suyun dusey ivmesinin boyuna degisimi icin
    for (int i = b.first; i <= b.last; ++i)
    {
      const StripState &st = this->stripStates[i];
      const double x = this->model.strips[i].x, share = st.area * this->model.strips[i].dx / volume;
      flow += share * st.flow;
      accel += share * st.accel;
      x1 += share * x;
      x2 += share * x * x;
      xa += share * x * st.accel.z();
    }
    const double middle = 0.5 * (b.aft + b.fwd), length = b.length();
    const Eigen::Vector3d r = Eigen::Vector3d(middle, b.y, b.keel + 0.6 * draft) - this->mass.com;
    const double u = _f.at(r).x() - flow.x();        // bu yuzerin suya gore ileri hizi
    const Vector6 jx = arm(r, ex);
    // Boyuna eklenmis kutle, kut uclarin onunde ve arkasinda suruklenen sudur; kesit alaninin 1.5 kuvvetiyle
    // artar. Pruvanin alti egik oldugundan ileri ivme ayni anda basi kaldirir: bileske egik yonde ve govdenin
    // onunde etkir. Katsayilar 3B cozumden (Capytaine, 5-35 kg), sapma en cok %2. Tekne sahlanip pruva sudan
    // cikinca kaldirma da biter (bow).
    const double surge = 0.777 * _f.rho * std::pow(body.area, 1.5);
    if (on.addedMass)
    {
      const double fore = body.back + body.length, bow = smooth((fore - middle) / (0.3 * length));
      const double lift = bow * 0.1015 * std::pow(std::max(draft / length, 0.02), -0.559);
      const double reach = middle + 0.675 * length, z = b.keel + 0.718 * draft;
      const Vector6 j = arm(Eigen::Vector3d(reach, b.y, z) - this->mass.com, Eigen::Vector3d(1.0, 0.0, -lift));
      _f.added.noalias() += surge * j * j.transpose();
      if (_f.waves)
      {
        // Dalganin kuvveti iki ucta ayri ayri olusur: pruvada egik tabana dik, kicta aynanin altinda emme.
        // Dalga boyu tekne boyuna yakinken uclardaki su ivmesi govde ortalamasindan cok farklidir.
        accel.z() += (xa - x1 * accel.z()) / std::max(x2 - x1 * x1, 1e-4) * (reach - x1);
        _f.of(Load::Inertia) -= surge * lift * accel.z() * j;
        const double suction = 2.0 * lift * (reach - fore) / std::max(body.length, 0.3);
        const auto end = [&](double _x, double _slope) {
          const Eigen::Vector3d q = Eigen::Vector3d(_x, b.y, z) - this->mass.com, p = _f.world(q);
          const Eigen::Vector3d a = _env.sea.at(p.x(), p.y(), p.z() - _f.level).acceleration();
          _f.of(Load::Inertia) += 0.5 * surge * _f.rot.col(0).dot(a) * arm(q, Eigen::Vector3d(1.0, 0.0, _slope));
        };
        end(fore, -2.0 * lift - suction);
        end(body.back, suction);
      }
    }
    _f.slow.noalias() += surge * jx * jx.transpose();

    if (on.waveMaking)
    {
      const double drag = _f.rho * this->model.waveDrag.at(std::abs(u), draft) / this->model.bodies.size()
        * on.waveMakingScale;
      _f.of(Load::WaveMaking) -= std::copysign(drag, u) * jx;
      _f.damping.noalias() += 2.0 * drag / std::max(std::abs(u), 0.2) * jx * jx.transpose();
    }

    const HullStrip &stern = this->model.strips[b.first];
    const double area = this->stripStates[b.first].area;
    if (area <= kDry)
      continue;
    const SectionState &sec = this->stripStates[b.first].section;
    const Eigen::Vector3d rs = Eigen::Vector3d(b.aft, sec.yc, sec.zc) - this->mass.com;
    const Vector6 js = arm(rs, ex);
    if (on.transom)
    {
      // Yavasta kicin arkasinda olu su (emme), hizlaninca kic kurur ve arkadan iten su basinci kaybolur
      double drag = 0.5 * _f.rho * area * u * u * (u > 0 ? 0.15 : 0.9);
      if (u > 0)
      {
        const double dry = smooth((u / std::sqrt(kGravity * std::max(sec.draft, 0.005)) - 1.5) / 1.5);
        const double depth = std::max(0.0, sec.draft - (sec.zc - stern.keel));
        drag = drag * (1.0 - dry) + _f.rho * kGravity * area * depth * dry;
      }
      _f.of(Load::Transom) -= std::copysign(drag, u) * js;
    }
    if (on.lift && u > 0.0)
    {
      // Govdeyle birlikte yana/asagi hareket eden su kictan ayrilirken momentumunu goturur (Kutta kosulu).
      // Yan kaymada tekneyi duzelten, trimde kici kaldiran kuvvet budur.
      const Eigen::Vector3d rel = _f.at(rs) - this->stripStates[b.first].flow;
      const Vector6 jy = arm(rs, ey), jz = arm(rs, ez);
      const double ly = _f.rho * u * body.endY * sec.aySlow, lz = _f.rho * u * body.endZ * sec.azFast;
      _f.of(Load::Lift) -= ly * rel.y() * jy + lz * rel.z() * jz;
      _f.damping.noalias() += ly * jy * jy.transpose() + lz * jz * jz.transpose();
    }
  }
  this->diag.draft = drafts;
  this->diag.volume = total;

  const Eigen::Vector3d flow = _f.flowWeight > 1e-9 ? Eigen::Vector3d(_f.flowSum / _f.flowWeight) : _f.current;
  const Eigen::Vector3d rel = _f.v - flow;
  this->diag.speedThroughWater = rel.x();
  if (on.lift)
  {
    // Ideal akista acili giden govdeyi yan cevirmeye calisan Munk momenti ve merkezkac terimleri
    Vector6 nu;
    nu << rel, _f.w;
    const Vector6 mom = _f.slow * nu;
    _f.of(Load::Lift).head<3>() -= _f.w.cross(mom.head<3>());
    _f.of(Load::Lift).tail<3>() -= _f.w.cross(mom.tail<3>()) + rel.cross(mom.head<3>());
  }
}

void BoatModel::addParts(const BodyState &, const Environment &_env, Frame &_f)
{
  for (std::size_t i = 0; i < this->model.parts.size(); ++i)
  {
    const HullPart &part = this->model.parts[i];
    if (part.slender || this->partVolume[i] < 1e-7)
      continue;
    this->diag.volume += part.fill * this->partVolume[i];
    if (!_f.set->force.addedMass)
      continue;
    const Eigen::Vector3d r = part.center - this->mass.com, p = _f.world(r);
    const double m = kBluffAddedMass * _f.rho * this->partVolume[i];
    Eigen::Vector3d accel(0, 0, 0);
    if (_f.waves)
      accel = _f.inv * _env.sea.at(p.x(), p.y(), p.z() - _f.level).acceleration();
    for (int k = 0; k < 3; ++k)
    {
      const Vector6 j = arm(r, Eigen::Vector3d::Unit(k));
      _f.added.noalias() += m * j * j.transpose();
      _f.of(Load::Inertia) += m * accel[k] * j;
    }
  }
}

void BoatModel::addThrusters(const BodyState &, const Environment &_env, Frame &_f)
{
  const Settings::Fault &fault = _f.set->fault;
  for (const Thruster &t : this->thrusters)
    if (this->worked > 0.0 || std::abs(t.revolutions()) > 1.0)
    {
      this->worked += _f.dt;
      break;
    }
  for (Thruster &t : this->thrusters)
  {
    const double health = this->worked < fault.after ? 1.0 : t.config().position.y() > 0.0 ? fault.left : fault.right;
    const double power = fault.stop ? 0.0 : _f.set->motor.power * health;
    const Eigen::Vector3d r = t.config().position - this->mass.com, p = _f.world(r);
    const double z = p.z() - _f.level;
    Eigen::Vector3d flow = _f.current;
    double eta = 0.0;
    if (_f.waves)
    {
      const SeaState::Sample s = _env.sea.at(p.x(), p.y(), z);
      eta = s.eta;
      flow += _f.inv * s.velocity();
    }
    t.step(_f.dt, (_f.at(r) - flow).dot(t.config().axis), eta - z, _f.rho, _f.set->motor, power);
    Vector6 &load = _f.of(Load::Thrust);
    load += t.thrust() * arm(r, t.config().axis);
    load.tail<3>() += t.torque() * t.config().axis;
  }
}

void BoatModel::solve(const BodyState &_s, Frame &_f)
{
  const Settings::Payload &cargo = _f.set->payload;
  Vector6 bias = Vector6::Zero();                       // merkezkac terimleri
  bias.head<3>() = this->mass.mass * _f.w.cross(_f.v);
  bias.tail<3>() = _f.w.cross(this->mass.inertia * _f.w);
  Vector6 gravity = Vector6::Zero();
  gravity.head<3>() = -this->mass.mass * kGravity * _f.up;

  Matrix6 rigid = Matrix6::Zero();
  rigid.topLeftCorner<3, 3>() = this->mass.mass * Eigen::Matrix3d::Identity();
  rigid.bottomRightCorner<3, 3>() = this->mass.inertia;

  if (cargo.mass > 0.0)
  {
    const Eigen::Vector3d r = Eigen::Vector3d(cargo.x, cargo.y, cargo.z) - this->mass.com;
    const Eigen::Vector3d force = -cargo.mass * (kGravity * _f.up + _f.w.cross(_f.at(r)));
    _f.of(Load::Payload).head<3>() += force;
    _f.of(Load::Payload).tail<3>() += r.cross(force);
    for (int k = 0; k < 3; ++k)
    {
      const Vector6 j = arm(r, Eigen::Vector3d::Unit(k));
      _f.cargo.noalias() += cargo.mass * j * j.transpose();
    }
  }

  Vector6 sum = gravity - bias;
  for (const Vector6 &l : _f.load)
    sum += l;
  Matrix6 turn = Matrix6::Zero();                       // govde ekseninden dunyaya
  turn.topLeftCorner<3, 3>() = turn.bottomRightCorner<3, 3>() = _f.rot;
  Vector6 velocity;
  velocity << _f.rot * _f.v, _s.angular;
  const Vector6 pushed = turn.transpose() * this->outside.acceleration(velocity);
  const Vector6 contact = rigid * pushed;
  const Matrix6 total = rigid + _f.added + _f.cargo + _f.dt * _f.damping;
  const Vector6 acc = total.ldlt().solve(sum + contact);
  if (!acc.allFinite())
  {
    this->outForce.setZero();
    this->outTorque.setZero();
    this->reset();
    return;
  }
  // Fizik motoru M a = F + yercekimi - merkezkac + carpma cozer. Ayni ivmeyi versin diye F geriye hesaplanir
  const Vector6 apply = rigid * acc + bias - gravity - contact;
  Vector6 rate = acc - pushed;
  rate.head<3>() += _f.w.cross(_f.v);
  this->outside.expect(velocity + _f.dt * turn * rate, _f.dt);
  this->outForce = _f.rot * apply.head<3>();
  this->outTorque = _f.rot * (apply.tail<3>() + this->mass.com.cross(apply.head<3>()));

  this->diag.loads = _f.load;
  this->diag.loads[static_cast<std::size_t>(Load::Inertia)] -= _f.added * acc;
  this->diag.acceleration = acc;
  this->diag.addedMass = _f.added;
}

double BoatModel::equilibriumHeight(double _density, double _extraMass) const
{
  // Batan hacim, basinc integralinin kendisiyle bulunur (duz duran tekne)
  const auto displaced = [&](double _z) {
    double v = 0.0;
    for (const HullTriangle &t : this->model.triangles)
    {
      double d[3];
      int wet = 0;
      for (int k = 0; k < 3; ++k)
        wet += (d[k] = -(this->model.vertices[t.v[k]].z() + _z)) > 0;
      if (wet == 0)
        continue;
      double head = (d[0] + d[1] + d[2]) / 3.0;
      if (wet != 3)
      {
        int k = 0;
        while ((d[k] > 0) != (wet == 1))
          ++k;
        const double a = d[(k + 1) % 3], b = d[(k + 2) % 3];
        const double tip = d[k] / (d[k] - a) * d[k] / (d[k] - b) * d[k] / 3.0;
        head = wet == 1 ? tip : head - tip;
      }
      v -= t.normal.z() * t.area * head * this->model.parts[t.part].fill;
    }
    return v;
  };
  double lo = -3.0, hi = 3.0;
  for (int i = 0; i < 50; ++i)
  {
    const double mid = 0.5 * (lo + hi);
    (displaced(mid) * _density > this->mass.mass + _extraMass ? lo : hi) = mid;
  }
  return 0.5 * (lo + hi);
}
}  // namespace ituas
