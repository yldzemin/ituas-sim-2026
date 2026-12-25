// Model eklentisi: samandira. Dalgayla oynar, akinti ve ruzgarla zincirinin izin verdigi kadar suruklenir,
// carpinca yer degistirir.
//
//   <plugin filename="libItuasBuoy.so" name="ituas::Buoy">
//     <link>link</link>
//     <profile>-0.51 0.10  -0.36 0.20  0.0 0.30  0.3 0.05</profile>   z yaricap ciftleri, asagidan yukari
//     <moored>true</moored>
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
#include <gz/sim/components/Inertial.hh>
#include <sdf/Element.hh>

#include "../hydro/BuoyModel.hh"

namespace ituas
{
using gz::math::eigen3::convert;

class Buoy : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemReset
{
  public: void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &) override
  {
    const gz::sim::Model model(_entity);
    this->env = Environment::shared(&_ecm);
    this->link = gz::sim::Link(model.LinkByName(_ecm, _sdf->Get<std::string>("link", "link").first));
    const auto inertial = _ecm.ComponentData<gz::sim::components::Inertial>(this->link.Entity());
    try
    {
      if (!inertial)
        throw std::runtime_error("link bulunamadi");
      BuoyModel::Config c;
      std::istringstream in(_sdf->Get<std::string>("profile"));
      for (double z, r; in >> z >> r;)
        c.profile.push_back({z, r});
      c.moored = _sdf->Get("moored", c.moored).first;
      c.slack = _sdf->Get("slack", c.slack).first;
      c.chainWeight = _sdf->Get("chain_weight", c.chainWeight).first;
      this->buoy = std::make_unique<BuoyModel>(c, MassProperties{inertial->MassMatrix().Mass(),
        convert(inertial->Pose().Pos()), convert(inertial->Moi())});
      this->link.EnableVelocityChecks(_ecm, true);
    }
    catch (const std::exception &e)
    {
      gzerr << "[Buoy] " << model.Name(_ecm) << ": " << e.what() << std::endl;
    }
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->buoy || _info.paused)
      return;
    using Seconds = std::chrono::duration<double>;
    const double dt = Seconds(_info.dt).count();
    const auto pose = this->link.WorldPose(_ecm);
    if (!pose || dt <= 0.0)
      return;
    this->env->update(Seconds(_info.simTime - _info.dt).count());
    BodyState s;
    s.position = convert(pose->Pos());
    s.rotation = convert(pose->Rot());
    s.velocity = convert(this->link.WorldLinearVelocity(_ecm).value_or(gz::math::Vector3d::Zero));
    s.angular = convert(this->link.WorldAngularVelocity(_ecm).value_or(gz::math::Vector3d::Zero));
    this->buoy->step(s, *this->env, dt);
    this->link.AddWorldWrench(_ecm, convert(this->buoy->force()), convert(this->buoy->torque()));
  }

  public: void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
  {
    if (this->buoy)
      this->buoy->reset();
  }

  private: std::shared_ptr<Environment> env;
  private: gz::sim::Link link{gz::sim::kNullEntity};
  private: std::unique_ptr<BuoyModel> buoy;
};
}  // namespace ituas

GZ_ADD_PLUGIN(ituas::Buoy, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
  gz::sim::ISystemReset)
