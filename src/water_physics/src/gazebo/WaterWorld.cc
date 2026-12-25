// Dunya eklentisi: ortak ortami (su, dalga, akinti, ruzgar) yonetir.
//
//   <plugin filename="libItuasWaterWorld.so" name="ituas::WaterWorld">
//     <param name="waves.height">0.2</param>
//     <param name="wind.speed">4</param>
//     <bounds>0 0 100 60</bounds>   istege bagli, yalnizca goruntu: suyun gorunecegi dikdortgenin
//   </plugin>                       merkezi (x y) ve yari boylari (m)
//
// Ayar anahtarlarinin tamami: hydro/Settings.hh
//
// Konular:
//   /ituas/physics/set        gz.msgs.Param     ayar degistirir (anahtar -> sayi / bool)
//   /ituas/physics/settings   gz.msgs.Param     gecerli ayarlar (saniyede bir ve her degisiklikte)
//   /ituas/water/surface      gz.msgs.Double_V  su yuzeyinin bilesenleri (WaterSurface gorseli icin)
//   /vrx/debug/wind/speed, /vrx/debug/wind/direction   gz.msgs.Float
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <type_traits>

#include <gz/common/Console.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/float.pb.h>
#include <gz/msgs/param.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

#include "../hydro/Environment.hh"

namespace ituas
{
class WaterWorld : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
  public: void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &) override
  {
    this->env = Environment::shared(&_ecm);
    for (auto e = _sdf->FindElement("param"); e; e = e->GetNextElement("param"))
    {
      const std::string key = e->Get<std::string>("name");
      if (!this->env->set(key, e->Get<double>()))
        gzerr << "[WaterWorld] bilinmeyen ayar ya da gecersiz deger: " << key << std::endl;
    }
    if (_sdf->HasElement("bounds"))
    {
      std::istringstream in(_sdf->Get<std::string>("bounds"));
      for (double &b : this->bounds)
        in >> b;
      if (!in)
        gzerr << "[WaterWorld] <bounds> dort sayi olmali: x y yari_x yari_y" << std::endl;
    }
    this->settingsPub = this->node.Advertise<gz::msgs::Param>("/ituas/physics/settings");
    this->surfacePub = this->node.Advertise<gz::msgs::Double_V>("/ituas/water/surface");
    this->speedPub = this->node.Advertise<gz::msgs::Float>("/vrx/debug/wind/speed");
    this->directionPub = this->node.Advertise<gz::msgs::Float>("/vrx/debug/wind/direction");
    this->node.Subscribe("/ituas/physics/set", &WaterWorld::OnSet, this);
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &) override
  {
    using Seconds = std::chrono::duration<double>;
    if (!_info.paused)
    {
      this->time = Seconds(_info.simTime - _info.dt).count();
      this->env->update(this->time);
    }
    // Yayin duvar saatiyle: simulasyon duraklatilmisken acilan arayuz de veriyi alsin
    const auto now = std::chrono::steady_clock::now();
    if (now - this->lastSurface > std::chrono::milliseconds(50))
    {
      this->lastSurface = now;
      this->PublishSurface();
    }
    if (now - this->lastSettings > std::chrono::seconds(1) || this->changed.exchange(false))
    {
      this->lastSettings = now;
      gz::msgs::Param msg;
      const Settings current = this->env->requested();
      Settings::visit(current, [&msg](const char *_key, const auto &_field) {
        auto &any = (*msg.mutable_params())[_key];
        if constexpr (std::is_same_v<std::decay_t<decltype(_field)>, bool>)
        {
          any.set_type(gz::msgs::Any::BOOLEAN);
          any.set_bool_value(_field);
        }
        else
        {
          any.set_type(gz::msgs::Any::DOUBLE);
          any.set_double_value(_field);
        }
      });
      this->settingsPub.Publish(msg);
    }
  }

  private: void PublishSurface()
  {
    // [zaman, su seviyesi, ruzgar x, ruzgar y, sinir (4 sayi), (genlik, kx, ky, omega, faz) ...]
    // eta(x, y, t) = toplam genlik * cos(kx x + ky y - omega (t - zaman) + faz)
    const Eigen::Vector2d wind = this->env->wind.reference10(), drift = this->env->current.mean();
    gz::msgs::Double_V msg;
    for (double v : {this->time, this->env->settings().water.level, wind.x(), wind.y()})
      msg.add_data(v);
    for (double b : this->bounds)
      msg.add_data(b);
    for (const SeaState::Component &c : this->env->sea.components())
    {
      msg.add_data(c.amplitude);
      msg.add_data(c.kx);
      msg.add_data(c.ky);
      msg.add_data(c.omega + c.kx * drift.x() + c.ky * drift.y());
      msg.add_data(std::remainder(c.phase - c.omega * this->time, 2.0 * M_PI));
    }
    this->surfacePub.Publish(msg);
    gz::msgs::Float speed, direction;
    speed.set_data(static_cast<float>(wind.norm()));
    direction.set_data(static_cast<float>(std::atan2(wind.y(), wind.x()) * 180.0 / M_PI));
    this->speedPub.Publish(speed);
    this->directionPub.Publish(direction);
  }

  private: void OnSet(const gz::msgs::Param &_msg)
  {
    for (const auto &[key, any] : _msg.params())
    {
      double value = any.double_value();
      if (any.type() == gz::msgs::Any::BOOLEAN)
        value = any.bool_value() ? 1.0 : 0.0;
      else if (any.type() == gz::msgs::Any::INT32)
        value = any.int_value();
      if (!this->env->set(key, value))
        gzwarn << "[WaterWorld] bilinmeyen ayar ya da gecersiz deger: " << key << std::endl;
    }
    this->changed = true;
  }

  private: std::shared_ptr<Environment> env;
  private: double time{0.0};
  private: double bounds[4] = {0.0, 0.0, 1e6, 1e6};
  private: std::atomic<bool> changed{true};
  private: std::chrono::steady_clock::time_point lastSurface, lastSettings;
  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher settingsPub, surfacePub, speedPub, directionPub;
};
}  // namespace ituas

GZ_ADD_PLUGIN(ituas::WaterWorld, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
