// Govdenin geometrisi ve bundan bir kez, acilista hesaplanan hidrodinamik ozellikler.
//
// Tek girdi tools/hull_mesh.py'nin urettigi OBJ dosyasidir. Hicbir katsayi elle girilmez:
//   * eklenmis kutle      -> her dilimin gercek kesitinde 2B panel yontemi
//   * dalga yapma direnci -> Michell ince gemi integrali (yuzerler arasi girisim dahil)
// Tablolar batma miktarina gore oldugundan tekne agirligi degisince yeniden uretmek gerekmez.
#ifndef ITUAS_HYDRO_HULLMODEL_HH_
#define ITUAS_HYDRO_HULLMODEL_HH_

#include <string>
#include <vector>

#include <Eigen/Core>

namespace ituas
{
/// Agin kapali bir parcasi: ince govde (yuzer) ya da kunt cisim (kutu, motor, ayak)
struct HullPart
{
  std::string name;
  bool slender{false};
  double cd{1.0};    // kunt cismin direnc katsayisi
  double fill{1.0};  // hacmin su iten orani
  Eigen::Vector3d center{0, 0, 0};
};

struct HullTriangle
{
  int v[3];
  int part;
  int strip;                // ince govdede dilim numarasi, kunt parcada -1
  Eigen::Vector3d normal;   // disari
  double area;
  bool sheltered{false};    // ayna kicin hemen arkasinda: ileri giderken olu suda kalir
};

/// Bir dilimin belirli bir batma durumundaki ozellikleri (birim boy basina, rho'ya bolunmus)
struct SectionState
{
  double area{0};     // batan kesit alani
  double draft{0};    // omurgadan su cizgisine
  double beam{0};     // su cizgisi genisligi
  double yc{0}, zc{0};  // batan alanin merkezi (govde ekseninde)
  double ayFast{0};   // yanal eklenmis kutle, hizli hareket (yuzeyde phi = 0)
  double aySlow{0};   // yanal eklenmis kutle, yavas hareket (yuzey duvar gibi)
  double azFast{0};   // dusey eklenmis kutle, hizli hareket
  double dAz{0};      // d(azFast) / d(draft): suya carpma kuvvetinin kaynagi
};

/// Yuzerin boyuna bir dilimi
class HullStrip
{
  public: double x{0}, dx{0};      // dilim ortasi ve boyu
  public: double keel{0}, top{0};  // kesitin z araligi
  public: int body{0};
  public: std::vector<SectionState> rows;
  /// Batan kesit alanina gore ara deger
  public: SectionState at(double _area) const;
};

/// Bir yuzer (katamaranda iki tane)
struct HullBody
{
  int part{0};
  int first{0}, last{0};           // dilim araligi (kictan pruvaya)
  double aft{0}, fwd{0}, y{0}, keel{0}, top{0};
  std::vector<double> volume;      // esit aralikli batmalar icin hacim
  double length() const {return this->fwd - this->aft;}
  double draftFor(double _volume) const;
};

/// Dalga yapma direnci tablosu (Michell). Butun yuzerler icin toplam, rho'ya bolunmus
class WaveDrag
{
  public: double at(double _speed, double _draft) const;
  public: std::vector<double> speeds, drafts;
  public: std::vector<double> table;   // [hiz * drafts.size() + batma]
};

class HullModel
{
  /// Dosyayi okur ve butun tablolari hesaplar. Hata durumunda std::runtime_error
  /// _scale: butun olculer bu katsayiyla carpilir
  public: static HullModel load(const std::string &_path, double _scale = 1.0);

  /// Basit bir kutu (samandira gibi yuzen cisimler icin): kunt parca olarak eklenir
  public: void addBox(const std::string &_name, const Eigen::Vector3d &_center,
    const Eigen::Vector3d &_size, double _cd, double _fill);
  /// Dikey eksenli silindir
  public: void addCylinder(const std::string &_name, const Eigen::Vector3d &_center, double _radius,
    double _length, double _cd, double _fill);

  public: std::vector<Eigen::Vector3d> vertices;
  public: std::vector<HullTriangle> triangles;
  public: std::vector<HullPart> parts;
  public: std::vector<HullStrip> strips;
  public: std::vector<HullBody> bodies;
  public: WaveDrag waveDrag;

  public: void addTriangle(int _a, int _b, int _c, int _part);
  private: void buildStrips();
  private: void findSheltered();
  private: void buildWaveDrag();
};

/// 2B kesitin birim boy basina eklenmis kutlesi / rho (sabit kaynakli panel yontemi).
/// _contour: bir su cizgisinden omurgaya, oradan diger su cizgisine (y, z); su yuzeyi z = 0.
/// _axis: 0 yanal, 1 dusey. _image: -1 serbest yuzey (hizli hareket), +1 duvar (yavas hareket)
double sectionAddedMass(const std::vector<Eigen::Vector2d> &_contour, int _axis, double _image);
}  // namespace ituas

#endif
