#include "Environment.hh"

#include <algorithm>
#include <cmath>

// Dalga toplamlari her adimda ~500 nokta icin hesaplanir. x86'da AVX2 varsa otomatik kullanilir,
// yoksa (ya da Jetson gibi ARM islemcilerde) ayni kodun standart hali calisir.
#if defined(__x86_64__) && defined(__GNUC__) && !defined(__clang__)
#define ITUAS_SIMD __attribute__((target_clones("arch=haswell", "default")))
#else
#define ITUAS_SIMD
#endif
#define ITUAS_INLINE inline __attribute__((always_inline))

namespace ituas
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

ITUAS_INLINE float wrapPi(float _x)
{
  const float q = _x * 0.15915494f;
  return _x - 6.2831853f * static_cast<float>(static_cast<int>(q + (q >= 0.0f ? 0.5f : -0.5f)));
}

// [-pi, pi] araliginda en buyuk hata ~5e-7
ITUAS_INLINE float fastSin(float _x)
{
  const float t = _x * _x;
  return _x * (9.999999993e-01f + t * (-1.666666593e-01f + t * (8.333321295e-03f + t * (-1.984053409e-04f
         + t * (2.753584995e-06f + t * (-2.472881169e-08f + t * 1.361309892e-10f))))));
}

ITUAS_INLINE float fastCos(float _x)
{
  const float t = _x * _x;
  return 9.999999891e-01f + t * (-4.999998910e-01f + t * (4.166648922e-02f + t * (-1.388780360e-03f
         + t * (2.476988356e-05f + t * (-2.707903082e-07f + t * 1.724509174e-09f)))));
}

// x <= 0 icin, en buyuk hata ~7e-6
ITUAS_INLINE float fastExpNeg(float _x)
{
  const float y = (_x < -16.0f ? -16.0f : _x) * 0.0625f;
  float e = 9.999995697e-01f + y * (9.999686065e-01f + y * (4.996268705e-01f + y * (1.650294177e-01f
            + y * (3.835793257e-02f + y * 5.107308054e-03f))));
  e *= e;
  e *= e;
  e *= e;
  return e * e;
}

ITUAS_SIMD float phaseKernel(int _n, const float *_a, const float *_kx, const float *_ky,
  const float *_psi, float _x, float _y, float *_c, float *_s)
{
  float eta = 0.0f;
#pragma omp simd reduction(+:eta)
  for (int i = 0; i < _n; ++i)
  {
    const float p = wrapPi(_psi[i] + _kx[i] * _x + _ky[i] * _y);
    _c[i] = _a[i] * fastCos(p);
    _s[i] = _a[i] * fastSin(p);
    eta += _c[i];
  }
  return eta;
}

ITUAS_SIMD void depthKernel(int _n, const float *_c, const float *_s, const float *_k, const float *_gk,
  const float *_gko, const float *_e0, const float *_norm, const float *_dx, const float *_dy,
  float _z, float *_out)
{
  float head = 0, u = 0, v = 0, w = 0, ax = 0, ay = 0, az = 0;
#pragma omp simd reduction(+:head, u, v, w, ax, ay, az)
  for (int i = 0; i < _n; ++i)
  {
    const float e1 = fastExpNeg(_k[i] * _z);
    const float e2 = _e0[i] / e1;
    const float fc = (e1 + e2) * _norm[i];  // cosh(k(z+h)) / cosh(kh)
    const float fs = (e1 - e2) * _norm[i];  // sinh(k(z+h)) / cosh(kh)
    const float cc = fc * _c[i], cs = fc * _s[i];
    head += cc;
    u += _gko[i] * _dx[i] * cc;
    v += _gko[i] * _dy[i] * cc;
    w += _gko[i] * fs * _s[i];
    ax += _gk[i] * _dx[i] * cs;
    ay += _gk[i] * _dy[i] * cs;
    az -= _gk[i] * fs * _c[i];
  }
  _out[0] = head; _out[1] = u; _out[2] = v; _out[3] = w; _out[4] = ax; _out[5] = ay; _out[6] = az;
}

/// Ornstein-Uhlenbeck: ortalamasi 0, standart sapmasi 1, hafizasi _tau saniye olan gurultu
double wander(double _x, double _dt, double _tau, std::mt19937 &_rng)
{
  const double keep = std::exp(-_dt / _tau);
  return _x * keep + std::sqrt(1.0 - keep * keep) * std::normal_distribution<double>(0.0, 1.0)(_rng);
}

double jonswap(double _w, double _wp, double _gamma)
{
  const double sigma = _w <= _wp ? 0.07 : 0.09;
  const double r = std::exp(-0.5 * std::pow((_w - _wp) / (sigma * _wp), 2));
  return std::pow(_w, -5.0) * std::exp(-1.25 * std::pow(_wp / _w, 4)) * std::pow(_gamma, r);
}
}  // namespace

//////////////////////////////////////////////////////////////////////////////////////////////// Su
WaterProperties WaterProperties::at(double _t, double _s)
{
  // Yogunluk: UNESCO 1981 (atmosfer basinci). Viskozite: Vogel denklemi + tuz duzeltmesi
  const double fresh = 999.842594 + _t * (6.793952e-2 + _t * (-9.09529e-3 + _t * (1.001685e-4
    + _t * (-1.120083e-6 + _t * 6.536332e-9))));
  const double a = 0.824493 + _t * (-4.0899e-3 + _t * (7.6438e-5 + _t * (-8.2467e-7 + _t * 5.3875e-9)));
  const double b = -5.72466e-3 + _t * (1.0227e-4 - _t * 1.6546e-6);
  WaterProperties p;
  p.density = fresh + a * _s + b * std::pow(_s, 1.5) + 4.8314e-4 * _s * _s;
  p.viscosity = 2.414e-5 * std::pow(10.0, 247.8 / (_t + 133.15)) * (1.0 + 0.0021 * _s) / p.density;
  return p;
}

///////////////////////////////////////////////////////////////////////////////////////////// Dalga
bool SeaState::Spec::operator==(const Spec &_o) const
{
  const auto eq = [](double _a, double _b) {return std::abs(_a - _b) < 1e-6;};
  return this->regular == _o.regular && eq(this->period, _o.period) && eq(this->direction, _o.direction)
    && eq(this->spread, _o.spread) && eq(this->gamma, _o.gamma) && eq(this->depth, _o.depth)
    && this->seed == _o.seed;
}

double SeaState::waveNumber(double _omega, double _depth)
{
  const double deep = _omega * _omega / kGravity;
  double kh = deep * _depth;
  if (kh > 20.0)
    return deep;
  const double target = kh;
  kh = std::max(kh, std::sqrt(kh));                 // Newton icin iyi bir baslangic
  for (int i = 0; i < 30; ++i)
  {
    const double th = std::tanh(kh);
    const double step = (kh * th - target) / (th + kh * (1.0 - th * th));
    kh -= step;
    if (std::abs(step) < 1e-12 * kh)
      break;
  }
  return kh / _depth;
}

void SeaState::request(const Settings::Waves &_w, double _windSpeed, double _windDirDeg, double _depth)
{
  Spec s;
  s.regular = _w.regular;
  s.period = _w.period;
  s.direction = _w.direction;
  s.spread = _w.regular ? 0.0 : _w.spread;
  s.gamma = _w.gamma;
  s.depth = _depth;
  s.seed = static_cast<std::uint32_t>(std::llround(std::abs(_w.seed)));
  double h = _w.height;
  if (_w.fromWind && !_w.regular)
  {
    // Sinirli mesafede ruzgarin olusturdugu deniz (JONSWAP buyume bagintilari)
    const double u = std::max(_windSpeed, 1.0);
    const double x = kGravity * _w.fetch / (u * u);
    h = _windSpeed < 1.0 ? 0.0 : std::min(1.6e-3 * std::sqrt(x), 0.2433) * u * u / kGravity;
    s.period = std::max(0.4, std::min(0.286 * std::cbrt(x), 8.134) * u / kGravity);
    s.direction = _windDirDeg;
  }
  // Bu periyotta fiziksel olarak mumkun en yuksek dalga: daha diki kirilir
  const double k = waveNumber(2.0 * kPi / s.period, _depth);
  const double limit = std::min((s.regular ? 0.12 : 0.07) * 2.0 * kPi / k, 0.6 * _depth);
  this->wantedHeight = _w.enabled ? std::min(h, limit) : 0.0;
  this->wanted = s;
}

SeaState::Train SeaState::build(const Spec &_spec)
{
  Train t;
  t.spec = _spec;
  const double wp = 2.0 * kPi / _spec.period;
  const double dir = _spec.direction * kDeg;
  if (_spec.regular)
  {
    const double k = waveNumber(wp, _spec.depth);
    t.unit.push_back({0.5, k * std::cos(dir), k * std::sin(dir), wp, 0.0});
    t.k.push_back(k);
    return t;
  }
  std::mt19937 rng(_spec.seed * 7919u + 17u);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  std::normal_distribution<double> nrm(0.0, 1.0);
  // Frekanslar geometrik aralikli ve rastgele kaydirilmis: deniz kisa surede kendini tekrar etmez.
  // Tekneden cok kucuk dalgalar (boy < 0.25 m) kuvvet uretmedigi icin alinmaz.
  const double lo = 0.6 * wp, hi = std::max(std::min(4.5 * wp, 15.7), 1.6 * wp);
  const double ratio = std::pow(hi / lo, 1.0 / kPerTrain);
  std::vector<double> energy, w, z;
  double sum = 0.0, mean = 0.0, var = 0.0;
  for (int i = 0; i < kPerTrain; ++i)
  {
    const double a = lo * std::pow(ratio, i), b = a * ratio;
    w.push_back(a + (b - a) * uni(rng));
    energy.push_back(jonswap(w.back(), wp, _spec.gamma) * (b - a));
    z.push_back(nrm(rng));
    sum += energy.back();
    mean += energy.back() * z.back();
  }
  mean /= sum;
  for (int i = 0; i < kPerTrain; ++i)
    var += energy[i] * (z[i] - mean) * (z[i] - mean);
  const double sd = std::sqrt(var / sum);
  for (int i = 0; i < kPerTrain; ++i)
  {
    // Yon dagilimi tam istenen ortalama ve sapmaya getirilir
    const double off = std::clamp(_spec.spread * (z[i] - mean) / sd, -85.0, 85.0) * kDeg;
    const double k = waveNumber(w[i], _spec.depth);
    const double amp = std::sqrt(2.0 * energy[i] / sum / 16.0);     // Hs = 4 sqrt(m0) = 1 m
    t.unit.push_back({amp, k * std::cos(dir + off), k * std::sin(dir + off), w[i], 2.0 * kPi * uni(rng)});
    t.k.push_back(k);
  }
  return t;
}

void SeaState::update(double _t, const Eigen::Vector2d &_drift)
{
  double dt = this->started ? std::clamp(_t - this->lastTime, 0.0, 0.1) : 0.0;
  this->lastTime = _t;
  if (!this->started)
  {
    this->trains[0] = build(this->wanted);
    this->trains[1] = Train();
    this->fade = 1.0;
    this->started = true;
  }
  if (this->fade >= 1.0 && !(this->wanted == this->trains[0].spec))
  {
    const double now = this->trains[0].level;
    if (now > 1e-4)
    {
      this->trains[1] = std::move(this->trains[0]);
      this->fade = 0.0;
    }
    this->trains[0] = build(this->wanted);
    this->trains[0].level = now;
  }
  if (this->wanted == this->trains[0].spec)
    this->trains[0].goal = this->wantedHeight;
  this->trains[0].level += (this->trains[0].goal - this->trains[0].level) * (1.0 - std::exp(-dt / 0.8));
  if (this->trains[0].goal == 0.0 && this->trains[0].level < 1e-5)
    this->trains[0].level = 0.0;

  // Eski ve yeni deniz iliskisiz oldugundan sin/cos agirlikla toplam enerji sabit kalir
  this->fade = std::min(1.0, this->fade + dt / 2.5);
  const double s = this->fade * this->fade * (3.0 - 2.0 * this->fade) * 0.5 * kPi;
  this->trains[0].weight = std::sin(s);
  this->trains[1].weight = this->fade >= 1.0 ? 0.0 : std::cos(s);

  this->n = 0;
  this->bound = 0.0;
  this->current.clear();
  this->depth = static_cast<float>(this->trains[0].spec.depth);
  for (const Train &tr : this->trains)
  {
    const double scale = tr.weight * tr.level;
    if (scale < 1e-6)
      continue;
    for (std::size_t i = 0; i < tr.unit.size() && this->n < kMax; ++i)
    {
      const Component &c = tr.unit[i];
      const double k0 = tr.k[i];
      const double phase = std::remainder(c.phase - c.kx * _drift.x() - c.ky * _drift.y(), 2.0 * kPi);
      const int j = this->n++;
      this->amp[j] = static_cast<float>(c.amplitude * scale);
      this->kx[j] = static_cast<float>(c.kx);
      this->ky[j] = static_cast<float>(c.ky);
      this->k[j] = static_cast<float>(k0);
      this->dirx[j] = static_cast<float>(c.kx / k0);
      this->diry[j] = static_cast<float>(c.ky / k0);
      this->psi[j] = static_cast<float>(std::remainder(phase - c.omega * _t, 2.0 * kPi));
      this->gk[j] = static_cast<float>(kGravity * k0);
      this->gko[j] = static_cast<float>(kGravity * k0 / c.omega);
      this->e0[j] = static_cast<float>(std::exp(-2.0 * k0 * tr.spec.depth));
      this->norm[j] = 1.0f / (1.0f + this->e0[j]);
      this->bound += this->amp[j];
      this->current.push_back({c.amplitude * scale, c.kx, c.ky, c.omega, phase});
    }
  }
}

SeaState::Sample SeaState::at(double _x, double _y, double _z) const
{
  Sample s;
  if (this->n == 0)
    return s;
  alignas(32) float c[kMax], d[kMax];
  float out[7];
  s.eta = phaseKernel(this->n, this->amp, this->kx, this->ky, this->psi, static_cast<float>(_x),
    static_cast<float>(_y), c, d);
  // Wheeler germesi: [-h, eta] su sutunu [-h, 0]'a tasinir, boylece yuzeyde basinc tam sifir olur
  const float z = static_cast<float>(_z);
  const float zs = z >= s.eta ? 0.0f : this->depth * (z - s.eta) / (this->depth + s.eta);
  depthKernel(this->n, c, d, this->k, this->gk, this->gko, this->e0, this->norm, this->dirx, this->diry,
    zs, out);
  s.head = out[0]; s.u = out[1]; s.v = out[2]; s.w = out[3];
  s.ax = out[4]; s.ay = out[5]; s.az = out[6];
  return s;
}

double SeaState::elevation(double _x, double _y) const
{
  alignas(32) float c[kMax], s[kMax];
  return this->n == 0 ? 0.0 : phaseKernel(this->n, this->amp, this->kx, this->ky, this->psi,
    static_cast<float>(_x), static_cast<float>(_y), c, s);
}

std::vector<SeaState::Component> SeaState::components() const {return this->current;}

void SeaState::reset()
{
  this->started = false;
  this->n = 0;
  this->bound = 0.0;
  this->current.clear();
}

//////////////////////////////////////////////////////////////////////////////////////////// Akinti
CurrentField::CurrentField()
{
  std::mt19937 gen(4242);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  for (Mode &m : this->modes)
  {
    const double k = 2.0 * kPi / (0.6 * std::pow(3.5, uni(gen)));   // boylar: 0.6 .. 2.1 x girdap boyu
    const double a = 2.0 * kPi * uni(gen);
    m = {k * std::cos(a), k * std::sin(a), k * (uni(gen) - 0.5), 2.0 * kPi * uni(gen)};
  }
}

void CurrentField::update(double, double _dt, const Settings::Current &_c, const Eigen::Vector2d &_wind)
{
  Eigen::Vector2d goal = _c.windDrift * _wind;
  if (_c.enabled)
    goal += _c.speed * Eigen::Vector2d(std::cos(_c.direction * kDeg), std::sin(_c.direction * kDeg));
  else
    goal.setZero();
  const double follow = 1.0 - std::exp(-_dt / 1.0);
  this->base += (goal - this->base) * follow;
  this->eddy += ((_c.enabled ? _c.eddy : 0.0) - this->eddy) * follow;
  this->eddySize = _c.eddySize;
  this->noise = wander(this->noise, _dt, 25.0, this->rng);
  this->uniform = this->base * std::max(0.0, 1.0 + _c.variation * this->noise);
  this->travelled += this->uniform * _dt;
  this->time += this->eddy / this->eddySize * _dt;                  // girdaplar kendi hizlariyla evrilir
}

Eigen::Vector2d CurrentField::at(double _x, double _y) const
{
  Eigen::Vector2d v = this->uniform;
  if (this->eddy < 1e-4)
    return v;
  // Iraksamasiz (su sikismaz) rastgele alan: hiz her zaman dalga vektorune dik
  const double x = (_x - this->travelled.x()) / this->eddySize, y = (_y - this->travelled.y()) / this->eddySize;
  const double a = this->eddy * std::sqrt(2.0 / kModes);
  for (const Mode &m : this->modes)
  {
    const double c = a * std::cos(m.kx * x + m.ky * y + m.omega * this->time + m.phase)
      / std::hypot(m.kx, m.ky);
    v += Eigen::Vector2d(-m.ky * c, m.kx * c);
  }
  return v;
}

void CurrentField::reset()
{
  this->base.setZero();
  this->uniform.setZero();
  this->travelled.setZero();
  this->noise = this->eddy = this->time = 0.0;
  this->rng.seed(7);
}

//////////////////////////////////////////////////////////////////////////////////////////// Ruzgar
double WindField::profile(double _height)
{
  return std::pow(std::clamp(_height, 0.05, 200.0) / 10.0, 0.12);   // acik su ustu us profili
}

void WindField::update(double _dt, const Settings::Wind &_w)
{
  const double speed = _w.enabled ? _w.speed : 0.0;
  const Eigen::Vector2d dir(std::cos(_w.direction * kDeg), std::sin(_w.direction * kDeg));
  this->base += (speed * dir - this->base) * (1.0 - std::exp(-_dt / 1.5));
  this->along = wander(this->along, _dt, _w.gustTime, this->rng);
  this->across = wander(this->across, _dt, 0.6 * _w.gustTime, this->rng);
  this->turn = wander(this->turn, _dt, 60.0, this->rng);
  const double mean = this->base.norm();
  const Eigen::Vector2d side(-this->base.y(), this->base.x());
  const Eigen::Vector2d v = this->base * std::max(0.0, 1.0 + _w.gust * this->along)
    + side * (0.75 * _w.gust * this->across);
  const double a = mean > 1e-6 ? this->turn * _w.meander * kDeg : 0.0;
  this->reference = {std::cos(a) * v.x() - std::sin(a) * v.y(), std::sin(a) * v.x() + std::cos(a) * v.y()};
}

void WindField::reset()
{
  this->base.setZero();
  this->reference.setZero();
  this->along = this->across = this->turn = 0.0;
  this->rng.seed(11);
}

//////////////////////////////////////////////////////////////////////////////////////////// Ortam
std::shared_ptr<Environment> Environment::shared(const void *_world)
{
  static std::mutex guard;
  static std::map<const void *, std::weak_ptr<Environment>> all;
  std::lock_guard<std::mutex> lock(guard);
  auto env = all[_world].lock();
  if (!env)
  {
    env = std::make_shared<Environment>();
    all[_world] = env;
  }
  return env;
}

bool Environment::set(const std::string &_key, double _value)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  if (!this->pending.set(_key, _value))
    return false;
  this->dirty = true;
  return true;
}

Settings Environment::requested() const
{
  std::lock_guard<std::mutex> lock(this->mutex);
  return this->pending;
}

void Environment::reset()
{
  this->sea.reset();
  this->current.reset();
  this->wind.reset();
}

void Environment::update(double _t)
{
  // Eklentiler ayni adimi farkli yuvarlayabilir: 0.1 us'den kucuk fark ayni adim sayilir
  if (std::abs(_t - this->time) < 1e-7)
    return;
  if (_t < this->time)
    this->reset();
  const double dt = this->time < 0.0 || _t < this->time ? 0.0 : std::min(_t - this->time, 0.1);
  this->time = _t;
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    if (this->dirty)
    {
      this->active = this->pending;
      this->dirty = false;
      ++this->changes;
      this->water = WaterProperties::at(this->active.water.temperature, this->active.water.salinity);
      this->sea.request(this->active.waves, this->active.wind.enabled ? this->active.wind.speed : 0.0,
        this->active.wind.direction, this->active.water.depth);
    }
  }
  this->wind.update(dt, this->active.wind);
  this->current.update(_t, dt, this->active.current, this->wind.reference10());
  this->sea.update(_t, this->current.drift());
}

Eigen::Vector3d Environment::waterVelocity(const Eigen::Vector3d &_p) const
{
  const Eigen::Vector2d c = this->current.at(_p.x(), _p.y());
  return this->sea.at(_p.x(), _p.y(), _p.z() - this->active.water.level).velocity()
    + Eigen::Vector3d(c.x(), c.y(), 0.0);
}
}  // namespace ituas
