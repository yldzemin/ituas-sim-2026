// Model eklentisi: engel tekne. Yolu Encounter verir; bu eklenti govdeyi o yolda ve dalganin ustunde tutar.
//
//   <plugin filename="libItuasVessel.so" name="ituas::Vessel">
//     <target>boat</target>                 carpisma rotasina girecegi model
//     <path>20 -20  20 15</path>            x y ciftleri, dunya; ilki bekledigi yer
//     <meet>20 0</meet>                     hedefin rotasini kestigi yer
//     <home>0 0</home>                      hedefin baslangici: oraya donunce engel tekne de basa doner
//     <speed>1.286</speed>                  m/s
//   </plugin>
#include <chrono>
#include <memory>
#include <sstream>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/eigen3/Conversions.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <sdf/Element.hh>

#include "../hydro/Encounter.hh"
#include "../hydro/Environment.hh"

namespace ituas
{
class Vessel : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemReset
{
  private: static constexpr double kStiffness = 3.0;    // rad/s, yola donus hizi (kritik sonumlu)
  private: static constexpr double kLost = 3.0;         // m, bundan uzaksa surerek degil tasinarak doner

  public: void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(_entity);
    this->link = gz::sim::Link(this->model.Links(_ecm).empty() ? gz::sim::kNullEntity : this->model.Links(_ecm)[0]);
    this->target = _sdf->Get<std::string>("target", "boat").first;
    this->env = Environment::shared(&_ecm);
    const auto inertial = _ecm.ComponentData<gz::sim::components::Inertial>(this->link.Entity());
    try
    {
      if (!inertial)
        throw std::runtime_error("link bulunamadi");
      this->mass = inertial->MassMatrix().Mass();
      this->inertia = inertial->Moi();
      Encounter::Config c;
      std::istringstream in(_sdf->Get<std::string>("path"));
      for (double x, y; in >> x >> y;)
        c.path.push_back({x, y});
      const auto meet = _sdf->Get<gz::math::Vector2d>("meet"), home = _sdf->Get<gz::math::Vector2d>("home");
      c.meet = {meet.X(), meet.Y()};
      c.home = {home.X(), home.Y()};
      c.speed = _sdf->Get("speed", c.speed).first;
      this->route = std::make_unique<Encounter>(c);
      this->link.EnableVelocityChecks(_ecm, true);
    }
    catch (const std::exception &e)
    {
      gzerr << "[Vessel] " << this->model.Name(_ecm) << ": " << e.what() << std::endl;
    }
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->route || _info.paused)
      return;
    using Seconds = std::chrono::duration<double>;
    const double dt = Seconds(_info.dt).count();
    const auto pose = this->link.WorldPose(_ecm);
    if (!pose || dt <= 0.0)
      return;
    this->env->update(Seconds(_info.simTime - _info.dt).count());
    if (this->boat == gz::sim::kNullEntity)
      this->boat = _ecm.EntityByComponents(gz::sim::components::Name(this->target), gz::sim::components::Model());
    // Bir sey onu yolundan ittiyse beklesin: yoksa yol kacip gider
    const Eigen::Vector2d off(pose->Pos().X() - this->route->position().x(), pose->Pos().Y() - this->route->position().y());
    if (this->boat != gz::sim::kNullEntity && (off.norm() < 0.5 || off.norm() > kLost))
    {
      const auto at = gz::sim::worldPose(this->boat, _ecm).Pos();
      this->route->step({at.X(), at.Y()}, dt);
    }

    const auto goal = this->Goal();
    if ((goal.Pos() - pose->Pos()).Length() > kLost)
    {
      this->model.SetWorldPoseCmd(_ecm, goal);
      return;
    }
    const gz::math::Vector3d forward(std::cos(this->route->heading()), std::sin(this->route->heading()), 0.0);
    const auto velocity = this->link.WorldLinearVelocity(_ecm).value_or(gz::math::Vector3d::Zero);
    const auto spin = this->link.WorldAngularVelocity(_ecm).value_or(gz::math::Vector3d::Zero);
    const auto turn = goal.Rot() * pose->Rot().Inverse();
    const double k = kStiffness * kStiffness, c = 2.0 * kStiffness;
    auto push = (goal.Pos() - pose->Pos()) * k + (forward * this->route->speed() - velocity) * c;
    push.Z() += kGravity;
    const auto twist = turn.Euler() * k + (gz::math::Vector3d(0, 0, this->route->turning()) - spin) * c;
    const auto rot = gz::math::Matrix3d(pose->Rot());
    this->link.AddWorldWrench(_ecm, push * this->mass, rot * this->inertia * rot.Transposed() * twist);
  }

  public: void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
  {
    if (this->route)
      this->route->reset();
    this->boat = gz::sim::kNullEntity;
  }

  /// Yoldaki yeri; yukseklik ve egim dalgadan
  private: gz::math::Pose3d Goal() const
  {
    const auto &p = this->route->position();
    const double yaw = this->route->heading(), reach = 0.7;
    const Eigen::Vector2d ahead(reach * std::cos(yaw), reach * std::sin(yaw)), side(-ahead.y(), ahead.x());
    const auto height = [this](const Eigen::Vector2d &_p) {return this->env->sea.elevation(_p.x(), _p.y());};
    const double bow = height(p + ahead), stern = height(p - ahead), port = height(p + side), starboard = height(p - side);
    return {p.x(), p.y(), this->env->settings().water.level + 0.25 * (bow + stern + port + starboard),
      std::atan2(port - starboard, 2 * reach), -std::atan2(bow - stern, 2 * reach), yaw};
  }

  private: std::shared_ptr<Environment> env;
  private: gz::sim::Model model{gz::sim::kNullEntity};
  private: gz::sim::Link link{gz::sim::kNullEntity};
  private: gz::sim::Entity boat{gz::sim::kNullEntity};
  private: std::string target;
  private: double mass{0};
  private: gz::math::Matrix3d inertia;
  private: std::unique_ptr<Encounter> route;
};
}  // namespace ituas

GZ_ADD_PLUGIN(ituas::Vessel, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
  gz::sim::ISystemReset)
