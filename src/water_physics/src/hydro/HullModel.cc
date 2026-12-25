#include "HullModel.hh"

#include <algorithm>
#include <cmath>
#include <complex>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <Eigen/Dense>

#include "Environment.hh"

namespace ituas
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr int kRows = 22;         // batma tablosu satiri
constexpr int kSide = 13;         // panel yonteminde kesitin bir yanindaki nokta sayisi

/// Yuzerin x = sabit kesiti: her z icin en dis y degerleri
class Outline
{
  public: Outline(const HullModel &_h, int _part, double _x)
  {
    for (const HullTriangle &t : _h.triangles)
    {
      if (t.part != _part)
        continue;
      Eigen::Vector2d hit[3];
      int n = 0;
      for (int k = 0; k < 3 && n < 3; ++k)
      {
        const Eigen::Vector3d &a = _h.vertices[t.v[k]], &b = _h.vertices[t.v[(k + 1) % 3]];
        if ((a.x() < _x) == (b.x() < _x))
          continue;
        const double w = (_x - a.x()) / (b.x() - a.x());
        hit[n++] = (a + w * (b - a)).tail<2>();
      }
      if (n >= 2)
      {
        this->seg.push_back({hit[0], hit[1]});
        this->lo = std::min({this->lo, hit[0].y(), hit[1].y()});
        this->hi = std::max({this->hi, hit[0].y(), hit[1].y()});
      }
    }
  }

  public: bool empty() const {return this->seg.size() < 3 || this->hi - this->lo < 1e-4;}

  /// z seviyesindeki [y_min, y_max]; kesit disindaysa genislik sifir
  public: Eigen::Vector2d at(double _z) const
  {
    const double z = std::clamp(_z, this->lo + 1e-6, this->hi - 1e-6);
    double a = 1e9, b = -1e9;
    for (const auto &s : this->seg)
    {
      const double z0 = s[0].y(), z1 = s[1].y();
      if (std::min(z0, z1) > z || std::max(z0, z1) < z)
        continue;
      const double w = std::abs(z1 - z0) > 1e-12 ? (z - z0) / (z1 - z0) : 0.5;
      const double y = s[0].x() + w * (s[1].x() - s[0].x());
      a = std::min(a, y);
      b = std::max(b, y);
    }
    return a > b ? Eigen::Vector2d(0, 0) : Eigen::Vector2d(a, b);
  }

  public: double lo{1e9}, hi{-1e9};
  private: std::vector<std::array<Eigen::Vector2d, 2>> seg;
};

/// Birim siddette kaynak panelinin _p noktasindaki hizi ve potansiyeli
void panel(const Eigen::Vector2d &_p, const Eigen::Vector2d &_a, const Eigen::Vector2d &_b,
  Eigen::Vector2d &_vel, double &_phi)
{
  const double len = (_b - _a).norm();
  const Eigen::Vector2d t = (_b - _a) / len, m(-t.y(), t.x());
  const double x = (_p - _a).dot(t), y = (_p - _a).dot(m);
  const double r1 = x * x + y * y + 1e-30, r2 = (x - len) * (x - len) + y * y + 1e-30;
  const double ang = std::atan2(y, x - len) - std::atan2(y, x);
  _vel = (t * 0.5 * std::log(r1 / r2) + m * ang) / (2.0 * kPi);
  _phi = (x * std::log(r1) - (x - len) * std::log(r2) - 2.0 * len + 2.0 * y * ang) / (4.0 * kPi);
}

}  // namespace

////////////////////////////////////////////////////////////////////////////////////////////////////
double sectionAddedMass(const std::vector<Eigen::Vector2d> &_contour, int _axis, double _image)
{
  std::vector<Eigen::Vector2d> p;
  for (const auto &q : _contour)                    // sifir boylu panelleri at (sivri omurga)
    if (p.empty() || (q - p.back()).norm() > 1e-7)
      p.push_back(q);
  const int n = static_cast<int>(p.size()) - 1;
  if (n < 4)
    return 0.0;
  Eigen::MatrixXd vn(n, n), phi(n, n);
  Eigen::VectorXd rhs(n), len(n);
  for (int i = 0; i < n; ++i)
  {
    const Eigen::Vector2d c = 0.5 * (p[i] + p[i + 1]), d = p[i + 1] - p[i];
    len[i] = d.norm();
    const Eigen::Vector2d normal(d.y() / len[i], -d.x() / len[i]);
    rhs[i] = normal[_axis];
    for (int j = 0; j < n; ++j)
    {
      Eigen::Vector2d v, vi;
      double f, fi;
      panel(c, p[j], p[j + 1], v, f);
      panel(c, {p[j].x(), -p[j].y()}, {p[j + 1].x(), -p[j + 1].y()}, vi, fi);
      vn(i, j) = (i == j ? 0.5 : v.dot(normal)) + _image * vi.dot(normal);
      phi(i, j) = f + _image * fi;
    }
  }
  const Eigen::VectorXd pot = phi * vn.partialPivLu().solve(rhs);
  return std::max(0.0, -(pot.array() * rhs.array() * len.array()).sum());
}

////////////////////////////////////////////////////////////////////////////////////////////////////
SectionState HullStrip::at(double _area) const
{
  const double a = std::clamp(_area, 0.0, this->rows.back().area);
  std::size_t i = 1;
  while (i + 1 < this->rows.size() && this->rows[i].area < a)
    ++i;
  const SectionState &p = this->rows[i - 1], &q = this->rows[i];
  // V kesitte alan batmanin karesiyle artar: kokte ara deger almak daha dogru
  const double s0 = std::sqrt(p.area), s1 = std::sqrt(q.area);
  const double w = s1 > s0 ? (std::sqrt(a) - s0) / (s1 - s0) : 0.0;
  const auto mix = [w](double _u, double _v) {return _u + w * (_v - _u);};
  return {a, mix(p.draft, q.draft), mix(p.beam, q.beam), mix(p.yc, q.yc), mix(p.zc, q.zc),
    mix(p.ayFast, q.ayFast), mix(p.aySlow, q.aySlow), mix(p.azFast, q.azFast), mix(p.dAz, q.dAz)};
}

double HullBody::draftFor(double _volume) const
{
  const auto it = std::lower_bound(this->volume.begin(), this->volume.end(), _volume);
  const double step = (this->top - this->keel) / (this->volume.size() - 1);
  if (it == this->volume.begin())
    return 0.0;
  if (it == this->volume.end())
    return this->top - this->keel;
  const std::size_t i = it - this->volume.begin();
  return step * (i - 1 + (_volume - this->volume[i - 1]) / (this->volume[i] - this->volume[i - 1]));
}

double WaveDrag::at(double _speed, double _draft) const
{
  if (this->table.empty() || _draft <= 0.0)
    return 0.0;
  double scale = 1.0, u = _speed, d = _draft;
  if (u < this->speeds.front())
  {
    scale = std::pow(u / this->speeds.front(), 6.0);     // cok yavasta dalga direnci hizla yok olur
    u = this->speeds.front();
  }
  if (d < this->drafts.front())
  {
    scale *= std::pow(d / this->drafts.front(), 2.0);
    d = this->drafts.front();
  }
  const auto find = [](const std::vector<double> &_v, double _x, std::size_t &_i, double &_w) {
    _i = std::clamp<std::size_t>(std::upper_bound(_v.begin(), _v.end(), _x) - _v.begin(), 1, _v.size() - 1);
    _w = std::clamp((_x - _v[_i - 1]) / (_v[_i] - _v[_i - 1]), 0.0, 1.0);
  };
  std::size_t i, j;
  double a, b;
  find(this->speeds, u, i, a);
  find(this->drafts, d, j, b);
  const std::size_t n = this->drafts.size();
  const auto v = [&](std::size_t _i, std::size_t _j) {return this->table[_i * n + _j];};
  return scale * ((1 - a) * ((1 - b) * v(i - 1, j - 1) + b * v(i - 1, j))
    + a * ((1 - b) * v(i, j - 1) + b * v(i, j)));
}

////////////////////////////////////////////////////////////////////////////////////////////////////
void HullModel::addTriangle(int _a, int _b, int _c, int _part)
{
  const Eigen::Vector3d n = (this->vertices[_b] - this->vertices[_a]).cross(
    this->vertices[_c] - this->vertices[_a]);
  const double len = n.norm();
  if (len < 1e-14)
    return;
  this->triangles.push_back({{_a, _b, _c}, _part, -1, n / len, 0.5 * len, false});
}

void HullModel::addBox(const std::string &_name, const Eigen::Vector3d &_center,
  const Eigen::Vector3d &_size, double _cd, double _fill)
{
  static const int faces[12][3] = {{0, 2, 3}, {0, 3, 1}, {4, 5, 7}, {4, 7, 6}, {0, 1, 5}, {0, 5, 4},
    {2, 6, 7}, {2, 7, 3}, {0, 4, 6}, {0, 6, 2}, {1, 3, 7}, {1, 7, 5}};
  const int base = static_cast<int>(this->vertices.size()), part = static_cast<int>(this->parts.size());
  this->parts.push_back({_name, false, _cd, _fill, _center});
  for (int i = 0; i < 8; ++i)
    this->vertices.push_back(_center + _size.cwiseProduct(Eigen::Vector3d(
      (i & 1) ? 0.5 : -0.5, (i & 2) ? 0.5 : -0.5, (i & 4) ? 0.5 : -0.5)));
  for (const auto &f : faces)
    this->addTriangle(base + f[0], base + f[1], base + f[2], part);
}

void HullModel::addCylinder(const std::string &_name, const Eigen::Vector3d &_center, double _radius,
  double _length, double _cd, double _fill)
{
  constexpr int kSides = 16, kLayers = 6;
  const int base = static_cast<int>(this->vertices.size()), part = static_cast<int>(this->parts.size());
  this->parts.push_back({_name, false, _cd, _fill, _center});
  // Cokgen dairenin icinde kalir: alani koruyacak kadar buyut
  const double r = _radius * std::sqrt(2.0 * kPi / kSides / std::sin(2.0 * kPi / kSides));
  for (int j = 0; j <= kLayers; ++j)
    for (int i = 0; i < kSides; ++i)
    {
      const double a = 2.0 * kPi * i / kSides;
      this->vertices.push_back(_center + Eigen::Vector3d(r * std::cos(a), r * std::sin(a),
        _length * (static_cast<double>(j) / kLayers - 0.5)));
    }
  this->vertices.push_back(_center - Eigen::Vector3d(0, 0, 0.5 * _length));
  this->vertices.push_back(_center + Eigen::Vector3d(0, 0, 0.5 * _length));
  const int bottom = base + kSides * (kLayers + 1);
  for (int i = 0; i < kSides; ++i)
  {
    const int k = (i + 1) % kSides;
    for (int j = 0; j < kLayers; ++j)
    {
      const int a = base + j * kSides + i, b = base + j * kSides + k;
      this->addTriangle(a, b, b + kSides, part);
      this->addTriangle(a, b + kSides, a + kSides, part);
    }
    this->addTriangle(bottom, base + k, base + i, part);
    this->addTriangle(bottom + 1, base + kLayers * kSides + i, base + kLayers * kSides + k, part);
  }
}

HullModel HullModel::load(const std::string &_path, double _scale)
{
  if (!(_scale > 0.0))
    throw std::runtime_error("govde olcegi sifirdan buyuk olmali");
  std::ifstream in(_path);
  if (!in)
    throw std::runtime_error("govde dosyasi acilamadi: " + _path);
  HullModel h;
  std::string line;
  int number = 0;
  while (std::getline(in, line))
  {
    ++number;
    std::istringstream s(line);
    std::string tag;
    s >> tag;
    const auto fail = [&](const std::string &_why) {
      throw std::runtime_error(_path + ":" + std::to_string(number) + ": " + _why);
    };
    if (tag == "#@")
    {
      std::string word, name, kind;
      HullPart p;
      if (!(s >> word >> name >> kind >> p.cd >> p.fill) || word != "parca"
        || (kind != "hull" && kind != "bluff"))
        fail("'#@ parca ad hull|bluff direnc doluluk' bekleniyordu");
      p.name = name;
      p.slender = kind == "hull";
      h.parts.push_back(p);
    }
    else if (tag == "v")
    {
      Eigen::Vector3d v;
      if (!(s >> v.x() >> v.y() >> v.z()))
        fail("kose okunamadi");
      h.vertices.push_back(_scale * v);
    }
    else if (tag == "f")
    {
      int id[3];
      std::string w;
      for (int &k : id)
      {
        if (!(s >> w))
          fail("ucgen okunamadi");
        k = std::stoi(w) - 1;                       // "12/3/4" bicimi de olur
        if (k < 0 || k >= static_cast<int>(h.vertices.size()))
          fail("gecersiz kose numarasi");
      }
      if (h.parts.empty())
        fail("ucgenden once '#@ parca' satiri olmali (tools/hull_mesh.py ile uretin)");
      h.addTriangle(id[0], id[1], id[2], static_cast<int>(h.parts.size()) - 1);
    }
  }
  if (h.triangles.empty())
    throw std::runtime_error(_path + ": ucgen yok");
  std::vector<double> total(h.parts.size(), 0.0);
  for (const HullTriangle &t : h.triangles)
  {
    h.parts[t.part].center += t.area * (h.vertices[t.v[0]] + h.vertices[t.v[1]] + h.vertices[t.v[2]]) / 3.0;
    total[t.part] += t.area;
  }
  for (std::size_t i = 0; i < h.parts.size(); ++i)
    h.parts[i].center /= std::max(total[i], 1e-12);
  h.buildStrips();
  h.findSheltered();
  h.buildWaveDrag();
  return h;
}

void HullModel::findSheltered()
{
  for (const HullBody &b : this->bodies)
  {
    const Outline transom(*this, b.part, b.aft + 1e-3 * b.length());
    if (transom.empty())
      continue;
    for (HullTriangle &t : this->triangles)
    {
      if (this->parts[t.part].slender)
        continue;
      const Eigen::Vector3d c = (this->vertices[t.v[0]] + this->vertices[t.v[1]] + this->vertices[t.v[2]]) / 3.0;
      const Eigen::Vector2d y = transom.at(c.z());
      t.sheltered = t.sheltered || (c.x() < b.aft && c.x() > b.aft - (transom.hi - transom.lo)
        && c.z() > transom.lo && c.z() < transom.hi && c.y() > y[0] && c.y() < y[1]);
    }
  }
}

void HullModel::buildStrips()
{
  for (int part = 0; part < static_cast<int>(this->parts.size()); ++part)
  {
    if (!this->parts[part].slender)
      continue;
    // Istasyonlar: agin kendi kesitleri. Boylece her ucgen tek bir dilime ait olur
    std::vector<double> xs;
    HullBody body;
    body.part = part;
    body.keel = 1e9;
    body.top = -1e9;
    for (const HullTriangle &t : this->triangles)
      if (t.part == part)
        for (int k : t.v)
        {
          xs.push_back(this->vertices[k].x());
          body.keel = std::min(body.keel, this->vertices[k].z());
          body.top = std::max(body.top, this->vertices[k].z());
        }
    std::sort(xs.begin(), xs.end());
    body.aft = xs.front();
    body.fwd = xs.back();
    xs.erase(std::unique(xs.begin(), xs.end(), [&](double _a, double _b) {
      return _b - _a < 1e-3 * body.length();}), xs.end());
    if (xs.size() < 5 || xs.size() > 80)
    {
      xs.clear();
      for (int i = 0; i <= 20; ++i)
        xs.push_back(body.aft + body.length() * i / 20.0);
    }

    body.first = static_cast<int>(this->strips.size());
    for (std::size_t i = 0; i + 1 < xs.size(); ++i)
    {
      HullStrip s;
      s.x = 0.5 * (xs[i] + xs[i + 1]);
      s.dx = xs[i + 1] - xs[i];
      s.body = static_cast<int>(this->bodies.size());
      const Outline cut(*this, part, s.x);
      if (cut.empty())
        continue;
      s.keel = cut.lo;
      s.top = cut.hi;
      s.rows.push_back({});
      s.rows[0].zc = s.keel;
      const Eigen::Vector2d bottom = cut.at(s.keel);
      s.rows[0].yc = 0.5 * (bottom[0] + bottom[1]);
      double area = 0.0, my = 0.0, mz = 0.0;
      for (int r = 1; r < kRows; ++r)
      {
        const double q = static_cast<double>(r) / (kRows - 1), p = static_cast<double>(r - 1) / (kRows - 1);
        const double z0 = s.keel + (s.top - s.keel) * p * p, z1 = s.keel + (s.top - s.keel) * q * q;
        constexpr int kSub = 12;
        for (int j = 0; j < kSub; ++j)
        {
          const double z = z0 + (z1 - z0) * (j + 0.5) / kSub;
          const Eigen::Vector2d y = cut.at(z);
          const double da = (y[1] - y[0]) * (z1 - z0) / kSub;
          area += da;
          my += da * 0.5 * (y[0] + y[1]);
          mz += da * z;
        }
        // Panel yontemi icin kesit cevresi: su cizgisi -> omurga -> su cizgisi
        std::vector<Eigen::Vector2d> pts(2 * kSide);
        for (int j = 0; j < kSide; ++j)
        {
          const double d = 0.5 * (1.0 - std::cos(kPi * j / (kSide - 1)));
          const double z = z1 - (z1 - s.keel) * d;
          const Eigen::Vector2d y = cut.at(z);
          pts[j] = {y[0], z - z1};
          pts[2 * kSide - 1 - j] = {y[1], z - z1};
        }
        SectionState row;
        row.area = area;
        row.draft = z1 - s.keel;
        const Eigen::Vector2d w = cut.at(z1);
        row.beam = w[1] - w[0];
        row.yc = my / std::max(area, 1e-12);
        row.zc = mz / std::max(area, 1e-12);
        row.ayFast = sectionAddedMass(pts, 0, -1.0);
        row.aySlow = sectionAddedMass(pts, 0, 1.0);
        row.azFast = sectionAddedMass(pts, 1, -1.0);
        s.rows.push_back(row);
      }
      for (int r = 1; r < kRows; ++r)
      {
        const SectionState &a = s.rows[r - 1], &b = s.rows[std::min(r + 1, kRows - 1)];
        s.rows[r].dAz = std::max(0.0, (b.azFast - a.azFast) / std::max(b.draft - a.draft, 1e-9));
      }
      this->strips.push_back(std::move(s));
    }
    body.last = static_cast<int>(this->strips.size()) - 1;
    if (body.last - body.first < 3)
      throw std::runtime_error("yuzer icin yeterli kesit yok: " + this->parts[part].name);

    double ySum = 0.0, aSum = 0.0;
    constexpr int kLevels = 40;
    body.volume.assign(kLevels + 1, 0.0);
    for (int i = body.first; i <= body.last; ++i)
    {
      const HullStrip &s = this->strips[i];
      ySum += s.rows.back().yc * s.rows.back().area * s.dx;
      aSum += s.rows.back().area * s.dx;
      for (int l = 1; l <= kLevels; ++l)
      {
        const double draft = body.keel + (body.top - body.keel) * l / kLevels - s.keel;
        if (draft <= 0.0)
          continue;
        std::size_t r = 1;
        while (r + 1 < s.rows.size() && s.rows[r].draft < draft)
          ++r;
        const double w = std::clamp((draft - s.rows[r - 1].draft)
          / (s.rows[r].draft - s.rows[r - 1].draft), 0.0, 1.0);
        body.volume[l] += s.dx * (s.rows[r - 1].area + w * (s.rows[r].area - s.rows[r - 1].area));
      }
    }
    body.y = ySum / aSum;
    for (int l = 1; l <= kLevels; ++l)                 // ters arama icin kesin artan olsun
      body.volume[l] = std::max(body.volume[l], body.volume[l - 1] + 1e-12);

    for (HullTriangle &t : this->triangles)
    {
      if (t.part != part)
        continue;
      const double x = (this->vertices[t.v[0]].x() + this->vertices[t.v[1]].x()
        + this->vertices[t.v[2]].x()) / 3.0;
      t.strip = body.first;
      for (int i = body.first; i <= body.last; ++i)
        if (std::abs(x - this->strips[i].x) < std::abs(x - this->strips[t.strip].x) - 1e-12
          && std::abs(x - this->strips[i].x) <= 0.5 * this->strips[i].dx + 1e-9)
          t.strip = i;
    }
    this->bodies.push_back(body);
  }
}

void HullModel::buildWaveDrag()
{
  if (this->bodies.empty())
    return;
  // Michell (1898): R = 4 rho g^2 / (pi U^2) * int |H(l)|^2 l^2 / sqrt(l^2 - 1) dl,
  // H = iint df/dx exp(nu l^2 z) exp(i nu l x) dx dz, nu = g / U^2, f: yarim genislik.
  // Katamaranda yuzerlerin dalgalari yan mesafeye bagli fazla toplanir (girisim).
  // Ayna kicta kapanis kaynagi konmaz: su kictan duz ayrilir.
  constexpr int kLayers = 40, kAngles = 700;
  constexpr double kUmax = 4.2;
  const double len = this->bodies[0].length();
  const double keel = this->bodies[0].keel, height = this->bodies[0].top - keel, dz = height / kLayers;
  WaveDrag &w = this->waveDrag;
  // Froude sayisi: 0.7'ye kadar sik (direnc egrisi orada inisli cikisli), sonra seyrek
  for (double fn = 0.18; fn < 1.75; fn += fn < 0.45 ? 0.01 : fn < 0.7 ? 0.025 : 0.1)
    w.speeds.push_back(std::sqrt(kGravity * len) * fn);
  std::vector<int> layer;
  for (int l : {3, 5, 7, 9, 12, 15, 18, 22, 26, 31})   // batma: yuksekligin %7.5 .. %78'i
  {
    layer.push_back(l);
    w.drafts.push_back(l * dz);
  }
  struct Side {double y; std::vector<double> x, slope;};   // slope[kesit * kLayers + katman]
  std::vector<Side> sides;
  for (const HullBody &b : this->bodies)
  {
    Side s;
    s.y = b.y;
    for (int i = b.first; i <= b.last; ++i)
      s.x.push_back(this->strips[i].x - 0.5 * this->strips[i].dx);
    s.x.push_back(this->strips[b.last].x + 0.5 * this->strips[b.last].dx);
    std::vector<std::vector<double>> f;
    for (std::size_t i = 0; i < s.x.size(); ++i)
    {
      const double eps = 1e-3 * b.length();
      const Outline cut(*this, b.part, s.x[i] + (i == 0 ? eps : i + 1 == s.x.size() ? -eps : 0.1 * eps));
      std::vector<double> half(kLayers, 0.0);
      for (int l = 0; l < kLayers && !cut.empty(); ++l)
      {
        const double z = keel + (l + 0.5) * dz;
        if (z > cut.lo && z < cut.hi)
        {
          const Eigen::Vector2d y = cut.at(z);
          half[l] = 0.5 * (y[1] - y[0]);
        }
      }
      f.push_back(half);
    }
    for (std::size_t i = 0; i + 1 < s.x.size(); ++i)
      for (int l = 0; l < kLayers; ++l)
        s.slope.push_back((f[i + 1][l] - f[i][l]) / (s.x[i + 1] - s.x[i]));
    sides.push_back(std::move(s));
  }

  w.table.assign(w.speeds.size() * w.drafts.size(), 0.0);
  const double du = kUmax / kAngles;
  std::vector<double> col;
  for (std::size_t iu = 0; iu < w.speeds.size(); ++iu)
  {
    const double speed = w.speeds[iu], nu = kGravity / (speed * speed);
    for (int ia = 0; ia <= kAngles; ++ia)
    {
      const double lam = std::cosh(ia * du), kap = nu * lam * lam, a = nu * lam;
      const double ky = nu * lam * std::sqrt(std::max(0.0, lam * lam - 1.0));
      const double decay = std::exp(-kap * dz), fresh = (1.0 - decay) / kap;
      std::vector<std::complex<double>> plus(layer.size()), minus(layer.size());
      for (const Side &s : sides)
      {
        const std::size_t cells = s.x.size() - 1;
        std::vector<std::complex<double>> along(cells);
        std::complex<double> prev = std::polar(1.0, a * s.x[0]);
        for (std::size_t i = 0; i < cells; ++i)
        {
          const std::complex<double> next = std::polar(1.0, a * s.x[i + 1]);
          along[i] = (next - prev) / std::complex<double>(0.0, a);
          prev = next;
        }
        const std::complex<double> shift = std::polar(1.0, ky * s.y);
        col.assign(cells, 0.0);
        std::size_t next = 0;
        for (int l = 0; l < kLayers && next < layer.size(); ++l)
        {
          for (std::size_t i = 0; i < cells; ++i)
            col[i] = col[i] * decay + s.slope[i * kLayers + l] * fresh;
          if (l + 1 == layer[next])
          {
            std::complex<double> sum = 0.0;
            for (std::size_t i = 0; i < cells; ++i)
              sum += col[i] * along[i];
            plus[next] += sum * shift;
            minus[next] += sum * std::conj(shift);
            ++next;
          }
        }
      }
      const double weight = (ia == 0 || ia == kAngles ? 0.5 : 1.0) * du * lam * lam
        * 4.0 * kGravity * kGravity / (kPi * speed * speed);
      for (std::size_t d = 0; d < layer.size(); ++d)
        w.table[iu * layer.size() + d] += weight * 0.5 * (std::norm(plus[d]) + std::norm(minus[d]));
    }
  }
}
}  // namespace ituas
