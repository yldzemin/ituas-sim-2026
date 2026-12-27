// Model eklentisi: teknenin (ya da samandira gibi yuzen bir cismin) butun su, hava ve itki kuvvetleri.
//
//   <plugin filename="libItuasBoatHydro.so" name="ituas::BoatHydro">
//     <link>base_link</link>
//     <hull>package://sim_files/urdf/hull/ship_hull.obj</hull>
//     <hull_scale>1</hull_scale>            istege bagli: gorsel mesh olceklendiyse ayni katsayi
//     <thruster>
//       <joint>left_prop_joint</joint>        komut: /model/<ad>/joint/<joint>/cmd_thrust (Newton)
//       <diameter>0.06</diameter>
//       <thrust_coefficient>0.1746</thrust_coefficient>   T = kt * rho * n^2 * D^4, n: devir/s
//       <max_forward>30</max_forward>
//       <max_reverse>30</max_reverse>
//       <spin>1</spin>                        1: sag donuslu pervane, -1: sol
//     </thruster>
//   </plugin>
//
// <hull> yerine basit cisimler de verilebilir (samandira):
//     <cylinder><radius>0.15</radius><length>0.4</length><center>0 0 0</center><cd>0.9</cd></cylinder>
//     <box><size>1 1 0.2</size><center>0 0 0</center><cd>1.1</cd></box>
//
// Yayin: /model/<ad>/hydro (gz.msgs.Param, saniyede 10): batma, suya gore hiz, her kuvvetin degeri...
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/math/eigen3/Conversions.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/param.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/ChildLinkName.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

#include "../hydro/BoatModel.hh"

namespace ituas
{
using gz::math::eigen3::convert;

class BoatHydro : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate, public gz::sim::ISystemReset
{
  private: struct Channel
  {
    std::string joint;
    gz::sim::Entity entity{gz::sim::kNullEntity};
    std::atomic<double> command{0.0};
    std::atomic<bool> fresh{false};       // son adimdan beri komut geldi
    double heard{0.0};                    // s, son komutun geldigi simulasyon ani
  };

  public: void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(_entity);
    this->sdf = _sdf->Clone();
    this->name = this->model.Name(_ecm);
    this->env = Environment::shared(&_ecm);
    const auto linkName = _sdf->Get<std::string>("link", "base_link").first;
    this->link = gz::sim::Link(this->model.LinkByName(_ecm, linkName));
    if (!this->link.Valid(_ecm))
    {
      gzerr << "[BoatHydro] " << this->name << " icinde '" << linkName << "' linki yok" << std::endl;
      return;
    }
    this->link.EnableVelocityChecks(_ecm, true);
    try
    {
      this->Build(_ecm);
    }
    catch (const std::exception &e)
    {
      gzerr << "[BoatHydro] " << this->name << ": " << e.what() << std::endl;
      this->boat.reset();
    }
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->boat || _info.paused)
      return;
    using Seconds = std::chrono::duration<double>;
    const double dt = Seconds(_info.dt).count(), t = Seconds(_info.simTime - _info.dt).count();
    const auto pose = this->link.WorldPose(_ecm);
    if (!pose || dt <= 0.0)
      return;
    this->env->update(t);

    BodyState s;
    s.position = convert(pose->Pos());
    s.rotation = convert(pose->Rot());
    s.velocity = convert(this->link.WorldLinearVelocity(_ecm).value_or(gz::math::Vector3d::Zero));
    s.angular = convert(this->link.WorldAngularVelocity(_ecm).value_or(gz::math::Vector3d::Zero));
    for (std::size_t i = 0; i < this->channels.size(); ++i)
    {
      Channel &c = *this->channels[i];
      if (c.fresh.exchange(false) || t < c.heard)
        c.heard = t;
      const double limit = this->env->settings().motor.timeout;     // kontrol yazilimi cokerse tekne kacmasin
      this->boat->thrusters[i].command(limit > 0.0 && t - c.heard > limit ? 0.0 : c.command.load());
    }
    this->boat->step(s, *this->env, dt);
    this->link.AddWorldWrench(_ecm, convert(this->boat->force()), convert(this->boat->torque()));

    for (std::size_t i = 0; i < this->channels.size(); ++i)
    {
      const Thruster &th = this->boat->thrusters[i];
      _ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(this->channels[i]->entity,
        {2.0 * M_PI * th.revolutions() * th.config().hand});
    }
    if (t >= this->nextState || t < this->nextState - 1.0)
    {
      this->nextState = t + 0.1;
      this->PublishState(t);
    }
  }

  public: void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
  {
    if (this->boat)
      this->boat->reset();
    for (auto &c : this->channels)
      c->command = 0.0;
  }

  private: void Build(gz::sim::EntityComponentManager &_ecm)
  {
    const auto base = _ecm.ComponentData<gz::sim::components::Pose>(this->link.Entity()).value();

    HullModel hull;
    if (this->sdf->HasElement("hull"))
    {
      std::string uri = this->sdf->Get<std::string>("hull");
      if (uri.rfind("package://", 0) == 0)
        uri = "model://" + uri.substr(10);
      const std::string path = gz::common::findFile(uri);
      if (path.empty())
        throw std::runtime_error("govde dosyasi bulunamadi: " + uri + " (GZ_SIM_RESOURCE_PATH dogru mu?)");
      hull = HullModel::load(path, this->sdf->Get("hull_scale", 1.0).first);
    }
    for (auto e = this->sdf->FindElement("box"); e; e = e->GetNextElement("box"))
      hull.addBox("box", convert(e->Get("center", gz::math::Vector3d::Zero).first),
        convert(e->Get<gz::math::Vector3d>("size")), e->Get("cd", 1.1).first, e->Get("fill", 1.0).first);
    for (auto e = this->sdf->FindElement("cylinder"); e; e = e->GetNextElement("cylinder"))
      hull.addCylinder("cylinder", convert(e->Get("center", gz::math::Vector3d::Zero).first),
        e->Get<double>("radius"), e->Get<double>("length"), e->Get("cd", 0.9).first, e->Get("fill", 1.0).first);
    if (hull.triangles.empty())
      throw std::runtime_error("<hull>, <box> ya da <cylinder> verilmeli");

    // Pervane gibi ayri linkler de tekneyle birlikte tasinir: toplam kutle ve atalet hesaplanir
    MassProperties m;
    m.mass = 0.0;
    m.inertia.setZero();
    std::vector<std::pair<double, Eigen::Vector3d>> points;
    for (const gz::sim::Entity e : this->model.Links(_ecm))
    {
      const auto inertial = _ecm.ComponentData<gz::sim::components::Inertial>(e);
      const auto pose = _ecm.ComponentData<gz::sim::components::Pose>(e);
      if (!inertial || !pose)
        continue;
      const gz::math::Pose3d rel = base.Inverse() * *pose;
      const double mass = inertial->MassMatrix().Mass();
      const Eigen::Matrix3d rot = convert(rel.Rot()).toRotationMatrix();
      points.push_back({mass, convert(rel.CoordPositionAdd(inertial->Pose().Pos()))});
      m.mass += mass;
      m.com += mass * points.back().second;
      m.inertia += rot * convert(inertial->Moi()) * rot.transpose();
    }
    if (m.mass <= 0.0)
      throw std::runtime_error("modelin kutlesi yok");
    m.com /= m.mass;
    for (const auto &[mass, r] : points)
    {
      const Eigen::Vector3d d = r - m.com;
      m.inertia += mass * (d.squaredNorm() * Eigen::Matrix3d::Identity() - d * d.transpose());
    }

    std::vector<Thruster> thrusters;
    for (auto e = this->sdf->FindElement("thruster"); e; e = e->GetNextElement("thruster"))
      thrusters.push_back(this->BuildThruster(e, base, _ecm));

    this->boat = std::make_unique<BoatModel>(std::move(hull), m, std::move(thrusters));
    this->statePub = this->node.Advertise<gz::msgs::Param>(gz::transport::TopicUtils::AsValidTopic(
      "/model/" + this->name + "/hydro"));
    gzmsg << "[BoatHydro] " << this->name << ": " << m.mass << " kg, " << this->boat->hull().triangles.size()
          << " ucgen, dengede link yuksekligi " << this->boat->equilibriumHeight(1000.0) << " m" << std::endl;
  }

  private: Thruster BuildThruster(const sdf::ElementConstPtr &_e, const gz::math::Pose3d &_base,
    gz::sim::EntityComponentManager &_ecm)
  {
    Thruster::Config c;
    c.joint = _e->Get<std::string>("joint");
    c.diameter = _e->Get("diameter", c.diameter).first;
    c.kt = _e->Get("thrust_coefficient", c.kt).first;
    c.kq = _e->Get("torque_coefficient", c.kq).first;
    c.j0 = _e->Get("zero_thrust_advance", c.j0).first;
    c.maxForward = _e->Get("max_forward", c.maxForward).first;
    c.maxReverse = _e->Get("max_reverse", c.maxReverse).first;
    c.lag = _e->Get("time_constant", c.lag).first;
    c.deadZone = _e->Get("dead_zone", c.deadZone).first;
    c.hand = _e->Get("spin", c.hand).first < 0.0 ? -1.0 : 1.0;

    auto channel = std::make_unique<Channel>();
    channel->joint = c.joint;
    channel->entity = this->model.JointByName(_ecm, c.joint);
    const auto axis = _ecm.ComponentData<gz::sim::components::JointAxis>(channel->entity);
    const auto child = _ecm.ComponentData<gz::sim::components::ChildLinkName>(channel->entity);
    if (!axis || !child)
      throw std::runtime_error("pervane joint'i yok ya da donmuyor: " + c.joint);
    const auto pose = _ecm.ComponentData<gz::sim::components::Pose>(this->model.LinkByName(_ecm, *child));
    if (!pose)
      throw std::runtime_error("pervane linki yok: " + *child);
    const gz::math::Pose3d rel = _base.Inverse() * *pose;
    c.position = convert(rel.Pos());
    c.axis = convert(rel.Rot().RotateVector(axis->Xyz())).normalized();

    const std::string topic = gz::transport::TopicUtils::AsValidTopic(
      "/model/" + this->name + "/joint/" + c.joint + "/cmd_thrust");
    Channel *raw = channel.get();
    this->node.Subscribe<gz::msgs::Double>(topic, [raw](const gz::msgs::Double &_msg) {
      if (!std::isfinite(_msg.data()))
        return;
      raw->command = _msg.data();
      raw->fresh = true;
    });
    this->channels.push_back(std::move(channel));
    return Thruster(c);
  }

  private: void PublishState(double _t)
  {
    if (!this->statePub.HasConnections())
      return;
    const BoatModel::Diagnostics &d = this->boat->diagnostics();
    gz::msgs::Param msg;
    const auto num = [&](const std::string &_key, double _v) {
      auto &any = (*msg.mutable_params())[_key];
      any.set_type(gz::msgs::Any::DOUBLE);
      any.set_double_value(_v);
    };
    num("time", _t);
    num("draft", d.draft);
    num("volume", d.volume);
    num("speed_through_water", d.speedThroughWater);
    num("water_height", d.waterHeight);
    num("current.x", d.current.x());
    num("current.y", d.current.y());
    num("wind.x", d.wind.x());
    num("wind.y", d.wind.y());
    // Kirilma siniri ve ruzgar hesabindan sonra denizde gercekten olan dalga
    num("waves.height", this->env->sea.height());
    num("waves.period", this->env->sea.period());
    num("waves.direction", this->env->sea.direction());
    for (std::size_t i = 0; i < this->channels.size(); ++i)
    {
      const std::string key = "thruster." + this->channels[i]->joint;
      num(key + ".thrust", this->boat->thrusters[i].thrust());
      num(key + ".rpm", 60.0 * this->boat->thrusters[i].revolutions());
      num(key + ".immersion", this->boat->thrusters[i].immersion());
    }
    for (int i = 0; i < static_cast<int>(Load::Count); ++i)
    {
      // Govde ekseninde: x ileri, y sola, z yukari
      const Vector6 &l = d.of(static_cast<Load>(i));
      const std::string key = loadName(static_cast<Load>(i));
      auto &force = (*msg.mutable_params())["force." + key];
      force.set_type(gz::msgs::Any::VECTOR3D);
      force.mutable_vector3d_value()->set_x(l[0]);
      force.mutable_vector3d_value()->set_y(l[1]);
      force.mutable_vector3d_value()->set_z(l[2]);
      auto &torque = (*msg.mutable_params())["torque." + key];
      torque.set_type(gz::msgs::Any::VECTOR3D);
      torque.mutable_vector3d_value()->set_x(l[3]);
      torque.mutable_vector3d_value()->set_y(l[4]);
      torque.mutable_vector3d_value()->set_z(l[5]);
    }
    this->statePub.Publish(msg);
  }

  private: gz::sim::Model model{gz::sim::kNullEntity};
  private: gz::sim::Link link{gz::sim::kNullEntity};
  private: std::string name;
  private: sdf::ElementPtr sdf;
  private: std::shared_ptr<Environment> env;
  private: std::unique_ptr<BoatModel> boat;
  private: std::vector<std::unique_ptr<Channel>> channels;
  private: double nextState{0.0};
  private: gz::transport::Node::Publisher statePub;
  private: gz::transport::Node node;           // en sonda: yok edilirken once abonelikler kapansin
};
}  // namespace ituas

GZ_ADD_PLUGIN(ituas::BoatHydro, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
  gz::sim::ISystemReset)
