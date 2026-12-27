// Engel teknenin yolu (Njord gorev 3): baska bir tekneyle carpisma rotasina girer.
//
// Yolun basinda bekler. Hedefin bulusma noktasina varis suresi kendininkine inince kalkar ve hizini korur. Yolda kose
// varsa kosede hedefin o anki hizina gore rota secer, sonra dumduz gider. Gecince durur; hedef baslangicina donunce
// o da basa doner ve yeni deneme icin bekler. Gazebo'dan bagimsizdir.
#ifndef ITUAS_HYDRO_ENCOUNTER_HH_
#define ITUAS_HYDRO_ENCOUNTER_HH_

#include <vector>

#include <Eigen/Core>

namespace ituas
{
class Encounter
{
  public: struct Config
  {
    std::vector<Eigen::Vector2d> path;       // ilki bekledigi yer
    Eigen::Vector2d meet{0, 0};              // yolun, hedefin rotasini kestigi yer
    Eigen::Vector2d home{0, 0};              // hedefin baslangici
    double speed{1.286};                     // m/s
  };

  public: explicit Encounter(const Config &_c);
  public: void step(const Eigen::Vector2d &_target, double _dt);
  public: void reset();

  public: const Eigen::Vector2d &position() const {return this->place;}
  public: double heading() const {return this->yaw;}
  public: double speed() const {return this->now;}
  public: double turning() const {return this->rate;}
  public: bool waiting() const {return this->state == State::Waiting;}

  private: enum class State {Waiting, Driving, Passed};
  private: double interception(const Eigen::Vector2d &_target) const;

  private: Config cfg;
  private: double duration{0};               // s, kalkistan bulusma noktasina
  private: State state{State::Waiting};
  private: std::size_t next{1};              // yolda siradaki nokta
  private: bool steady{false};               // son rotasini buldu, artik donmez
  private: Eigen::Vector2d place{0, 0};
  private: double yaw{0}, now{0}, rate{0}, left{0};
  private: bool seen{false};
  private: Eigen::Vector2d last{0, 0}, velocity{0, 0};   // hedefin son yeri ve suzulmus hizi
};
}  // namespace ituas

#endif
