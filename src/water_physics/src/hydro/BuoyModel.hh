// Samandira gibi kucuk, dik eksenli (donel simetrik) yuzen cisimler.
//
// Cisim dalga boyuna gore kucuk oldugundan su durumu tek noktada orneklenir (Morison denklemi);
// boylece onlarca samandira ayni anda hesaplanabilir. Tekne icin BoatModel kullanilir.
#ifndef ITUAS_HYDRO_BUOYMODEL_HH_
#define ITUAS_HYDRO_BUOYMODEL_HH_

#include <vector>

#include <Eigen/Core>

#include "BoatModel.hh"

namespace ituas
{
class BuoyModel
{
  public: struct Config
  {
    std::vector<Eigen::Vector2d> profile;   // (z, yaricap), asagidan yukari
    double dragSide{1.0};                   // yandan direnc katsayisi
    double dragEnd{1.0};                    // dusey direnc katsayisi
    bool moored{true};                      // dibe zincirle bagli
    double chainWeight{30.0};               // N, zincirin sudaki agirligi
    double slack{1.06};                     // zincir boyu / dip mesafesi
  };

  public: BuoyModel(const Config &_c, const MassProperties &_m);
  public: void step(const BodyState &_s, const Environment &_env, double _dt);
  public: const Eigen::Vector3d &force() const {return this->outForce;}      // dunya, link orijininde
  public: const Eigen::Vector3d &torque() const {return this->outTorque;}
  /// z = 0 su cizgisindeyken itilen hacim: agirligi buna esit olmayan samandira batar ya da kalkar
  public: double designVolume() const;
  public: void reset()
  {
    this->anchored = false;
    this->outside.reset();
  }

  private: struct Slice {double z, h, r;};
  private: double radiusAt(double _z) const;
  private: Config cfg;
  private: MassProperties mass;
  private: std::vector<Slice> slices;
  private: double widest{0};
  private: bool anchored{false};
  private: Eigen::Vector3d anchor{0, 0, 0};
  private: OutsideForce outside;
  private: Eigen::Vector3d outForce{0, 0, 0}, outTorque{0, 0, 0};
};
}  // namespace ituas

#endif
