// Model eklentisi: modelin o an hangi modellere degdigini yayinlar. Hakem carpmalari buradan sayar.
//
//   <plugin filename="libItuasTouch.so" name="ituas::Touch"/>
//
// Yayin: /model/<ad>/contacts (gz.msgs.Contacts). Degdigi her model icin bir kayit: collision1 bu modelin, collision2
// digerinin adi, position temas yeri (dunya), wrench ona uygulanan kuvvet. Temas baslayinca ve bitince hemen, surerken
// saniyede 10, temas yokken saniyede 1 kez (bos liste): dinleyen "temas yok" ile "yayin yok"u ayirt edebilir.
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/contacts.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace ituas
{
class Touch : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate, public gz::sim::ISystemReset
{
  private: static constexpr double kTouching = 0.1, kIdle = 1.0;       // s, yayin araliklari

  private: struct Contact
  {
    gz::math::Vector3d position, force;
  };

  public: void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &,
    gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(_entity);
    this->name = this->model.Name(_ecm);
    for (const gz::sim::Entity link : this->model.Links(_ecm))
      for (const gz::sim::Entity shape : gz::sim::Link(link).Collisions(_ecm))
        this->shapes.push_back(shape);
    this->publisher = this->node.Advertise<gz::msgs::Contacts>(gz::transport::TopicUtils::AsValidTopic(
      "/model/" + this->name + "/contacts"));
  }

  /// Fizik motoru temaslari yalnizca bu bileseni olan sekillere yazar; sifirlama (reset) bileseni siler
  public: void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &_ecm) override
  {
    if (this->shapes.empty() || _ecm.Component<gz::sim::components::ContactSensorData>(this->shapes.front()))
      return;
    for (const gz::sim::Entity shape : this->shapes)
      _ecm.CreateComponent(shape, gz::sim::components::ContactSensorData());
  }

  public: void PostUpdate(const gz::sim::UpdateInfo &_info, const gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;
    std::map<std::string, Contact> now;
    for (const gz::sim::Entity shape : this->shapes)
    {
      const auto *found = _ecm.Component<gz::sim::components::ContactSensorData>(shape);
      if (!found)
        continue;
      for (const auto &c : found->Data().contact())
        this->Add(c, _ecm, now);
    }
    bool changed = now.size() != this->last.size();
    for (const auto &[other, contact] : now)
      changed = changed || !this->last.count(other);
    const double t = std::chrono::duration<double>(_info.simTime).count();
    if (changed || t >= this->next || t < this->next - kIdle)
    {
      this->next = t + (now.empty() ? kIdle : kTouching);
      this->Publish(_info, now);
    }
    this->last = std::move(now);
  }

  public: void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
  {
    this->last.clear();
    this->next = 0.0;
  }

  /// Ayni modele birden cok yerden degiliyorsa kuvvetler toplanir, ilk yer alinir
  private: void Add(const gz::msgs::Contact &_c, const gz::sim::EntityComponentManager &_ecm,
    std::map<std::string, Contact> &_now) const
  {
    const gz::sim::Entity other = gz::sim::topLevelModel(_c.collision2().id(), _ecm);
    if (other == gz::sim::kNullEntity || other == this->model.Entity() || !_c.position_size())
      return;
    const auto [at, first] = _now.try_emplace(gz::sim::Model(other).Name(_ecm));
    if (first)
      at->second.position = gz::msgs::Convert(_c.position(0));
    for (const auto &wrench : _c.wrench())
      at->second.force += gz::msgs::Convert(wrench.body_2_wrench().force());
  }

  private: void Publish(const gz::sim::UpdateInfo &_info, const std::map<std::string, Contact> &_now)
  {
    if (!this->publisher.HasConnections())
      return;
    gz::msgs::Contacts msg;
    *msg.mutable_header()->mutable_stamp() = gz::sim::convert<gz::msgs::Time>(_info.simTime);
    for (const auto &[other, contact] : _now)
    {
      auto *c = msg.add_contact();
      c->mutable_collision1()->set_name(this->name);
      c->mutable_collision2()->set_name(other);
      gz::msgs::Set(c->add_position(), contact.position);
      gz::msgs::Set(c->add_wrench()->mutable_body_2_wrench()->mutable_force(), contact.force);
    }
    this->publisher.Publish(msg);
  }

  private: gz::sim::Model model{gz::sim::kNullEntity};
  private: std::string name;
  private: std::vector<gz::sim::Entity> shapes;
  private: std::map<std::string, Contact> last;
  private: double next{0.0};
  private: gz::transport::Node::Publisher publisher;
  private: gz::transport::Node node;
};
}  // namespace ituas

GZ_ADD_PLUGIN(ituas::Touch, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
  gz::sim::ISystemPostUpdate, gz::sim::ISystemReset)
