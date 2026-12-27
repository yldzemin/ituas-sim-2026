#include "BuoyModel.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Dense>

namespace ituas
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kAirDensity = 1.225;
constexpr double kAddedSide = 0.8;      // yanal eklenmis kutle / itilen su
constexpr double kRollDamping = 0.05;   // yalpa sonumu / kritik sonum (samandiralarda olculen 0.03-0.08)
}  // namespace

BuoyModel::BuoyModel(const Config &_c, const MassProperties &_m) : cfg(_c), mass(_m)
{
  if (this->cfg.profile.size() < 2)
    throw std::runtime_error("samandira profili en az iki (z, yaricap) cifti olmali");
  for (std::size_t i = 0; i + 1 < this->cfg.profile.size(); ++i)
  {
    const Eigen::Vector2d a = this->cfg.profile[i], b = this->cfg.profile[i + 1];
    if (b.x() <= a.x())
      throw std::runtime_error("samandira profilinde z artmali");
    const int n = std::max(1, static_cast<int>(std::ceil((b.x() - a.x()) / 0.1)));
    for (int k = 0; k < n; ++k)
    {
      const double w = (k + 0.5) / n;
      this->slices.push_back({a.x() + w * (b.x() - a.x()), (b.x() - a.x()) / n, a.y() + w * (b.y() - a.y())});
    }
    this->widest = std::max({this->widest, a.y(), b.y()});
  }
}

double BuoyModel::radiusAt(double _z) const
{
  const auto &p = this->cfg.profile;
  if (_z < p.front().x() || _z > p.back().x())
    return 0.0;
  for (std::size_t i = 1; i < p.size(); ++i)
    if (_z <= p[i].x())
      return p[i - 1].y() + (_z - p[i - 1].x()) / (p[i].x() - p[i - 1].x()) * (p[i].y() - p[i - 1].y());
  return 0.0;
}

double BuoyModel::designVolume() const
{
  double v = 0.0;
  for (const Slice &s : this->slices)
    v += kPi * s.r * s.r * std::clamp(0.5 * s.h - s.z, 0.0, s.h);
  return v;
}

void BuoyModel::step(const BodyState &_s, const Environment &_env, double _dt)
{
  const Settings &set = _env.settings();
  const double rho = _env.water.density, level = set.water.level;
  const Eigen::Matrix3d rot = _s.rotation.normalized().toRotationMatrix();
  const Eigen::Vector3d axis = rot.col(2), com = rot * this->mass.com;
  const Eigen::Vector3d center = _s.position + com;                 // agirlik merkezi, dunya
  const Eigen::Vector3d v = _s.velocity + _s.angular.cross(com);
  const Eigen::Vector3d keel = rot * Eigen::Vector3d(0, 0, this->cfg.profile.front().x()) - com;

  // Su durumu: su cizgisindeki yukseklik ve egim, batan kismin ortasinda hiz ve ivme
  const double x = _s.position.x(), y = _s.position.y();
  const Eigen::Vector2d stream = _env.current.at(x, y);
  Eigen::Vector3d flow(stream.x(), stream.y(), 0.0), accel(0, 0, 0);
  double eta = 0.0;
  Eigen::Vector2d slope(0, 0);
  if (set.force.waves && _env.sea.maxElevation() > 1e-6)
  {
    const double d = std::max(0.5 * this->widest, 0.05);
    const SeaState::Sample s = _env.sea.at(x, y, 0.5 * std::min(0.0, center.z() + keel.z() - level));
    eta = s.eta;
    slope = {(_env.sea.elevation(x + d, y) - eta) / d, (_env.sea.elevation(x, y + d) - eta) / d};
    flow += s.velocity();
    accel = s.acceleration();
  }

  Matrix6 added = Matrix6::Zero(), damping = Matrix6::Zero();
  Vector6 load = Vector6::Zero();
  const auto cross = [](const Eigen::Vector3d &_r) {
    Eigen::Matrix<double, 3, 6> j;                                  // V = j * (v, w)
    j << 1, 0, 0, 0, _r.z(), -_r.y(), 0, 1, 0, -_r.z(), 0, _r.x(), 0, 0, 1, _r.y(), -_r.x(), 0;
    return j;
  };
  const Eigen::Matrix3d along = axis * axis.transpose(), across = Eigen::Matrix3d::Identity() - along;
  const Eigen::Vector2d wind10 = _env.wind.reference10();
  const double tilt = std::sqrt(std::max(0.0, 1.0 - axis.z() * axis.z()));
  double wetVolume = 0.0;
  Eigen::Vector3d buoyancyArm(0, 0, 0);
  for (const Slice &s : this->slices)
  {
    const Eigen::Vector3d r = axis * s.z + _s.position - center;
    const Eigen::Vector3d p = center + r;
    const double depth = level + eta + slope.x() * (p.x() - x) + slope.y() * (p.y() - y) - p.z();
    const double half = 0.5 * s.h * std::abs(axis.z()) + s.r * tilt + 1e-4;
    const double wet = std::clamp(0.5 + 0.5 * depth / half, 0.0, 1.0);
    const Eigen::Vector3d speed = v + _s.angular.cross(r);
    const auto j = cross(r);
    if (wet > 0.0)
    {
      const double vol = kPi * s.r * s.r * s.h * wet;
      wetVolume += vol;
      buoyancyArm += vol * r;
      const double ma = set.force.addedMass ? kAddedSide * rho * vol : 0.0;
      const Eigen::Vector3d rel = across * (flow - speed);
      const double cd = 0.5 * rho * this->cfg.dragSide * 2.0 * s.r * s.h * wet * rel.norm();
      load += j.transpose() * (rho * vol * (Eigen::Vector3d(0, 0, kGravity) + accel) + ma * across * accel
        + cd * rel);
      added.noalias() += j.transpose() * (ma * across) * j;
      damping.noalias() += j.transpose() * (2.0 * cd * across) * j;
    }
    if (wet < 1.0 && set.force.wind)
    {
      const Eigen::Vector2d w = wind10 * WindField::profile(-depth);
      const Eigen::Vector3d rel = across * (Eigen::Vector3d(w.x(), w.y(), 0.0) - speed);
      load += j.transpose() * (0.5 * kAirDensity * set.force.windScale * 2.0 * s.r * s.h * (1.0 - wet)
        * rel.norm() * rel);
    }
  }
  if (wetVolume > 1e-9)
  {
    // Su cizgisi alaninin dogrultma momenti
    const double atAxis = level + eta - _s.position.z();
    const double rw = std::abs(axis.z()) > 0.2 ? this->radiusAt(atAxis / axis.z()) : 0.0;
    const Eigen::Vector3d normal = Eigen::Vector3d(-slope.x(), -slope.y(), 1.0).normalized();
    const double righting = rho * kGravity * kPi * std::pow(rw, 4) / 4.0;
    load.tail<3>() += righting * axis.cross(normal);
    // Yalpa sonumu: yuzey surtunmesi ve kenar girdaplari
    const double arm = buoyancyArm.dot(axis) / wetVolume;
    const double stiffness = std::max(0.0, righting + rho * kGravity * wetVolume * arm);
    const double c = 2.0 * kRollDamping * std::sqrt(stiffness * this->mass.inertia(0, 0));
    load.tail<3>() -= c * across * _s.angular;
    damping.bottomRightCorner<3, 3>() += c * across;
    // Dusey: eklenmis kutle, girdap direnci ve cikardigi dalgalarin sonumu
    const auto j = cross(keel);
    const Eigen::Vector3d rel = along * (flow - v - _s.angular.cross(keel));
    const double ma = set.force.addedMass ? 4.0 / 3.0 * rho * std::pow(this->widest, 3) : 0.0;
    double cd = 0.5 * rho * this->cfg.dragEnd * kPi * this->widest * this->widest * rel.norm();
    if (set.force.radiation && rw > 0.0)
    {
      const double area = kPi * rw * rw, stiff = rho * kGravity * area;
      const double w = std::sqrt(stiff / (this->mass.mass + ma)), k = w * w / kGravity;
      const double excite = stiff * std::exp(-k * wetVolume / area);
      cd += k * w * excite * excite / (2.0 * rho * kGravity * kGravity);
    }
    load += j.transpose() * (ma * along * accel + cd * rel);
    added.noalias() += j.transpose() * (ma * along) * j;
    damping.noalias() += j.transpose() * (2.0 * cd * along) * j;
  }

  if (this->cfg.moored)
  {
    const double bed = level - set.water.depth;
    if (!this->anchored)
    {
      this->anchor = {center.x() + keel.x(), center.y() + keel.y(), bed};
      this->anchored = true;
    }
    this->anchor.z() = bed;
    const Eigen::Vector3d d = center + keel - this->anchor;
    const double height = std::max(d.z(), 0.1), length = this->cfg.slack * (set.water.depth
      + this->cfg.profile.front().x());
    Eigen::Vector3d pull(-d.x(), -d.y(), 0.0);
    pull *= 0.5 * this->cfg.chainWeight / height;                   // sarkan zincirin geri cekmesi
    pull.z() -= this->cfg.chainWeight;                              // ve agirligi: samandirayi asagi ceker, dik tutar
    const double stretch = d.norm() - length;
    if (stretch > 0.0)
    {
      const Eigen::Vector3d dir = d.normalized();
      const double speed = (v + _s.angular.cross(keel)).dot(dir);
      const double k = 25.0 * this->mass.mass, c = 8.0 * this->mass.mass;
      pull -= std::max(0.0, k * stretch + c * speed) * dir;
    }
    load += cross(keel).transpose() * pull;
  }

  // Ortuk cozum (BoatModel::solve ile ayni yontem, dunya ekseninde)
  const Eigen::Matrix3d inertia = rot * this->mass.inertia * rot.transpose();
  Matrix6 rigid = Matrix6::Zero();
  rigid.topLeftCorner<3, 3>() = this->mass.mass * Eigen::Matrix3d::Identity();
  rigid.bottomRightCorner<3, 3>() = inertia;
  Vector6 bias = Vector6::Zero();
  bias.head<3>() = Eigen::Vector3d(0, 0, this->mass.mass * kGravity);
  bias.tail<3>() = _s.angular.cross(inertia * _s.angular);
  Vector6 velocity;
  velocity << v, _s.angular;
  const Vector6 pushed = this->outside.acceleration(velocity), contact = rigid * pushed;
  const Vector6 acc = (rigid + added + _dt * damping).ldlt().solve(load + contact - bias);
  if (!acc.allFinite())
  {
    this->outForce.setZero();
    this->outTorque.setZero();
    this->outside.reset();
    return;
  }
  const Vector6 apply = rigid * acc + bias - contact;
  this->outside.expect(velocity + _dt * (acc - pushed), _dt);
  this->outForce = apply.head<3>();
  this->outTorque = apply.tail<3>() + com.cross(this->outForce);
}
}  // namespace ituas
