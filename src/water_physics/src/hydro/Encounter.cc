#include "Encounter.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ituas
{
namespace
{
constexpr double kAcceleration = 0.4;   // m/s^2
constexpr double kTurnRate = 0.6;       // rad/s
constexpr double kSmoothing = 1.0;      // s, hedefin hizi icin
constexpr double kHome = 3.0;           // m, hedef baslangicina bu kadar yaklasinca yeni deneme

double wrap(double _a) {return std::remainder(_a, 2.0 * M_PI);}
double direction(const Eigen::Vector2d &_v) {return std::atan2(_v.y(), _v.x());}
}  // namespace

Encounter::Encounter(const Config &_c) : cfg(_c)
{
  if (this->cfg.path.size() < 2 || !(this->cfg.speed > 0.0))
    throw std::runtime_error("engel tekneye en az iki noktali yol ve arti hiz gerekli");
  double way = 0.0;
  for (std::size_t i = 1; i + 1 < this->cfg.path.size(); ++i)
    way += (this->cfg.path[i] - this->cfg.path[i - 1]).norm();
  way += (this->cfg.meet - this->cfg.path[this->cfg.path.size() - 2]).norm();
  this->duration = way / this->cfg.speed + 0.5 * this->cfg.speed / kAcceleration;   // hizlanirken kaybettigi sure
  this->reset();
}

void Encounter::reset()
{
  this->state = State::Waiting;
  this->next = 1;
  this->steady = this->cfg.path.size() == 2;
  this->place = this->cfg.path[0];
  this->yaw = direction(this->cfg.path[1] - this->cfg.path[0]);
  this->now = this->rate = 0.0;
  this->left = (this->cfg.path.back() - this->cfg.path[this->cfg.path.size() - 2]).norm();
  this->seen = false;
  this->velocity.setZero();
}

double Encounter::interception(const Eigen::Vector2d &_target) const
{
  // |r + v t| = hiz * t denkleminin en kucuk arti cozumu; yoksa dogrudan hedefe
  const Eigen::Vector2d r = _target - this->place;
  const double a = this->velocity.squaredNorm() - this->cfg.speed * this->cfg.speed;
  const double b = r.dot(this->velocity), c = r.squaredNorm(), d = b * b - a * c;
  double t = 0.0;
  if (std::abs(a) < 1e-6)
    t = b < 0.0 ? -0.5 * c / b : 0.0;
  else if (d >= 0.0)
  {
    const double p = (-b - std::sqrt(d)) / a, q = (-b + std::sqrt(d)) / a;
    t = std::min(p, q) > 0.0 ? std::min(p, q) : std::max({p, q, 0.0});
  }
  return direction(r + this->velocity * t);
}

void Encounter::step(const Eigen::Vector2d &_target, double _dt)
{
  if (this->seen)
    this->velocity += std::min(1.0, _dt / kSmoothing) * ((_target - this->last) / _dt - this->velocity);
  this->last = _target;
  this->seen = true;

  if (this->state == State::Waiting)
  {
    const Eigen::Vector2d way = this->cfg.meet - _target;
    const double closing = this->velocity.dot(way.normalized());
    if (closing > 0.2 && way.norm() < closing * this->duration)
      this->state = State::Driving;
    return;
  }
  if (this->state == State::Passed && (_target - this->cfg.home).norm() < kHome)
  {
    this->reset();
    return;
  }

  const bool driving = this->state == State::Driving, last = this->next + 1 == this->cfg.path.size();
  this->now = std::clamp(this->now + (driving ? 1.0 : -1.0) * kAcceleration * _dt, 0.0, this->cfg.speed);
  double course = this->yaw;
  if (driving && !last)
    course = direction(this->cfg.path[this->next] - this->place);
  else if (driving && !this->steady)
    course = this->interception(_target);
  const double error = wrap(course - this->yaw);
  this->rate = std::clamp(error / _dt, -kTurnRate, kTurnRate);
  this->yaw = wrap(this->yaw + this->rate * _dt);
  const double moved = this->now * _dt;
  this->place += moved * Eigen::Vector2d(std::cos(this->yaw), std::sin(this->yaw));
  if (!driving)
    return;
  if (last)
  {
    this->steady = this->steady || std::abs(error) < kTurnRate * _dt;
    this->left -= moved;
    if (this->left <= 0.0)
      this->state = State::Passed;
  }
  else if ((this->cfg.path[this->next] - this->place).norm() < std::max(0.1, 2.0 * moved))
    ++this->next;
}
}  // namespace ituas
