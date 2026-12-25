// Gorsel eklentisi: su yuzeyi. Fizigin kullandigi dalga bilesenlerinin aynisini cizer
// (/ituas/water/surface), yani ekranda gorunen tepe teknenin altindaki tepedir.
//
// Izgara takip edilen modelin (tekne) cevresinde sik, uzakta seyrektir ve onunla birlikte kayar.
// Hem Gazebo penceresinde hem de kamera sensorunun goruntusunde calisir.
//
//   <plugin filename="libItuasWaterSurface.so" name="ituas::WaterSurface">
//     <follow>boat</follow>
//     <cell>0.06</cell>                 merkezdeki izgara araligi (m)
//     <extent>2000</extent>             kenarin merkeze uzakligi (m)
//     <deep_color>...</deep_color> <shallow_color>...</shallow_color>
//   </plugin>
//
// Gunesin yonu dunyadaki yonlu isiktan (directional light), gorunur alan WaterWorld'un <bounds> ayarindan gelir.
#include <chrono>
#include <cmath>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Event.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/common/Util.hh>
#include <gz/math/Color.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/Mesh.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/ShaderParams.hh>
#include <gz/rendering/Visual.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/SourceFilePath.hh>
#include <gz/sim/rendering/Events.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>
#include <sdf/Light.hh>

namespace ituas
{
class WaterSurface : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
  private: static constexpr int kMaxWaves = 80;    // golgelendiricideki dizi boyu ile ayni
  private: static constexpr int kHeader = 8, kFields = 5;

  public: void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &_events) override
  {
    this->entity = _entity;
    this->follow = _sdf->Get<std::string>("follow", "").first;
    this->cell = _sdf->Get("cell", this->cell).first;
    this->extent = _sdf->Get("extent", this->extent).first;
    this->deep = _sdf->Get("deep_color", this->deep).first;
    this->shallow = _sdf->Get("shallow_color", this->shallow).first;
    const auto path = _ecm.ComponentData<gz::sim::components::SourceFilePath>(
      gz::sim::topLevelModel(_entity, _ecm));
    this->folder = path.value_or("");

    this->node.Subscribe("/ituas/water/surface", &WaterSurface::OnSurface, this);
    // Cizim islemleri yalnizca cizim is parcaciginda yapilabilir
    this->updateLink = _events.Connect<gz::sim::events::SceneUpdate>([this] {this->OnRender();});
    this->teardownLink = _events.Connect<gz::sim::events::RenderTeardown>([this] {
      this->material.reset();
      this->visual.reset();
      this->scene.reset();
    });
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->follow.empty() && !_ecm.HasEntity(this->target))
      this->target = _ecm.EntityByComponents(gz::sim::components::Name(this->follow),
        gz::sim::components::Model());
    std::lock_guard<std::mutex> lock(this->mutex);
    _ecm.Each<gz::sim::components::Light, gz::sim::components::Pose>([this](const gz::sim::Entity &,
      const gz::sim::components::Light *_light, const gz::sim::components::Pose *_pose) {
        if (_light->Data().Type() != sdf::LightType::DIRECTIONAL)
          return true;
        this->sun = _pose->Data().Rot().RotateVector(_light->Data().Direction()).Normalized();
        return false;
      });
    this->time = std::chrono::duration<double>(_info.simTime).count();
    if (_ecm.HasEntity(this->target))
    {
      const auto p = gz::sim::worldPose(this->target, _ecm).Pos();
      this->center.Set(p.X(), p.Y());
    }
  }

  private: void OnSurface(const gz::msgs::Double_V &_msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->surface.assign(_msg.data().begin(), _msg.data().end());
  }

  private: std::string File(const std::string &_name) const
  {
    return gz::common::findFile(_name.find("://") != std::string::npos ? _name
      : gz::sim::asFullPath(_name, this->folder));
  }

  /// Merkezde esit aralikli, disariya dogru geometrik buyuyen izgara. uv0.x: yerel aralik
  private: gz::rendering::MeshPtr BuildGrid()
  {
    const std::string name = "ituas_water_grid";
    auto *manager = gz::common::MeshManager::Instance();
    if (!manager->HasMesh(name))
    {
      std::vector<double> half{0.0};
      double step = this->cell;
      while (half.back() < this->extent)
      {
        if (half.back() > 6.0)
          step *= 1.06;
        half.push_back(half.back() + step);
      }
      std::vector<double> axis, space;
      const int n = static_cast<int>(half.size());
      for (int i = -(n - 1); i < n; ++i)
      {
        const int k = std::abs(i);
        axis.push_back(i < 0 ? -half[k] : half[k]);
        space.push_back(k + 1 < n ? half[k + 1] - half[k] : step);
      }
      gz::common::SubMesh sub;
      sub.SetPrimitiveType(gz::common::SubMesh::TRIANGLES);
      const unsigned int m = static_cast<unsigned int>(axis.size());
      for (unsigned int j = 0; j < m; ++j)
        for (unsigned int i = 0; i < m; ++i)
        {
          sub.AddVertex(axis[i], axis[j], 0.0);
          sub.AddNormal(0, 0, 1);
          sub.AddTexCoord(std::max(space[i], space[j]), 0.0);
        }
      for (unsigned int j = 0; j + 1 < m; ++j)
        for (unsigned int i = 0; i + 1 < m; ++i)
        {
          const unsigned int a = j * m + i;
          for (unsigned int k : {a, a + 1, a + m + 1, a, a + m + 1, a + m})
            sub.AddIndex(k);
        }
      auto *mesh = new gz::common::Mesh();          // sahipligi MeshManager'a gecer
      mesh->SetName(name);
      mesh->AddSubMesh(sub);
      manager->AddMesh(mesh);
    }
    return this->scene->CreateMesh(manager->MeshByName(name));
  }

  private: bool Prepare()
  {
    if (this->material)
      return true;
    if (!this->scene)
      this->scene = gz::rendering::sceneFromFirstRenderEngine();
    if (!this->scene || !this->scene->IsInitialized())
      return false;
    std::list<gz::rendering::NodePtr> nodes{this->scene->RootVisual()};
    while (!nodes.empty() && !this->visual)
    {
      const auto n = nodes.front();
      nodes.pop_front();
      if (!n)
        continue;
      if (n->HasUserData("gazebo-entity"))
      {
        const auto data = n->UserData("gazebo-entity");
        const auto *id = std::get_if<std::uint64_t>(&data);
        if (id && *id == this->entity)
          this->visual = std::dynamic_pointer_cast<gz::rendering::Visual>(n);
      }
      for (unsigned int i = 0; i < n->ChildCount(); ++i)
        nodes.push_back(n->ChildByIndex(i));
    }
    if (!this->visual)
      return false;

    const std::string vs = this->File("materials/programs/water_vs_330.glsl");
    const std::string fs = this->File("materials/programs/water_fs_330.glsl");
    const std::string bump = this->File("model://coast_waves/materials/textures/wave_normals.dds");
    const std::string sky = this->File("model://coast_waves/materials/textures/skybox_lowres.dds");
    if (vs.empty() || fs.empty() || bump.empty() || sky.empty())
    {
      if (!this->warned)
        gzerr << "[WaterSurface] golgelendirici ya da doku dosyasi bulunamadi" << std::endl;
      this->warned = true;
      return false;
    }
    while (this->visual->GeometryCount() > 0)      // SDF'teki yer tutucu geometri
      this->visual->RemoveGeometryByIndex(0);
    this->visual->AddGeometry(this->BuildGrid());
    auto mat = this->scene->CreateMaterial();
    mat->SetVertexShader(vs);
    mat->SetFragmentShader(fs);
    this->visual->SetMaterial(mat);
    this->scene->DestroyMaterial(mat);
    this->material = this->visual->Material();
    if (!this->material)
      return false;

    auto &v = *this->material->VertexShaderParams();
    v["worldviewproj_matrix"] = 1;                  // degerlerini Ogre doldurur
    v["camera_position_object_space"] = 1;
    v["waves"].InitializeBuffer(4 * kMaxWaves);
    v["center"].InitializeBuffer(2);
    auto &f = *this->material->FragmentShaderParams();
    f["bumpMap"].SetTexture(bump, gz::rendering::ShaderParam::PARAM_TEXTURE, 0u);
    f["cubeMap"].SetTexture(sky, gz::rendering::ShaderParam::PARAM_TEXTURE_CUBE, 1u);
    const auto color = [&f](const char *_name, const gz::math::Color &_c) {
      float d[3] = {_c.R(), _c.G(), _c.B()};
      f[_name].InitializeBuffer(3);
      f[_name].UpdateBuffer(d);
    };
    color("deepColor", this->deep);
    color("shallowColor", this->shallow);
    f["toSun"].InitializeBuffer(3);
    f["bounds"].InitializeBuffer(4);
    f["wind"].InitializeBuffer(2);
    f["waves"].InitializeBuffer(4 * kMaxWaves);
    return true;
  }

  private: void OnRender()
  {
    if (!this->Prepare())
      return;
    double t;
    gz::math::Vector2d c;
    gz::math::Vector3d light;
    std::vector<double> data;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      t = this->time;
      c = this->center;
      light = this->sun;
      data = this->surface;
    }
    // Izgara, araliginin tam katlariyla kayar: yakindaki noktalar dunyada sabit kalir
    const double snap = 4.0 * this->cell;
    c.Set(std::round(c.X() / snap) * snap, std::round(c.Y() / snap) * snap);

    std::vector<float> waves(4 * kMaxWaves, 0.0f);
    int count = 0;
    float level = 0.0f, wind[2] = {0.0f, 0.0f}, bounds[4] = {0.0f, 0.0f, 1e6f, 1e6f};
    if (data.size() >= kHeader)
    {
      const double age = t - data[0];
      level = static_cast<float>(data[1]);
      wind[0] = static_cast<float>(data[2]);
      wind[1] = static_cast<float>(data[3]);
      for (int i = 0; i < 4; ++i)
        bounds[i] = static_cast<float>(data[4 + i]);
      for (std::size_t i = kHeader; i + kFields <= data.size() && count < kMaxWaves; i += kFields, ++count)
      {
        const double kx = data[i + 1], ky = data[i + 2];
        waves[4 * count] = static_cast<float>(data[i]);
        waves[4 * count + 1] = static_cast<float>(kx);
        waves[4 * count + 2] = static_cast<float>(ky);
        waves[4 * count + 3] = static_cast<float>(std::remainder(
          kx * c.X() + ky * c.Y() - data[i + 3] * age + data[i + 4], 2.0 * M_PI));
      }
    }
    float centerV[2] = {static_cast<float>(c.X()), static_cast<float>(c.Y())};
    auto &v = *this->material->VertexShaderParams();
    v["waves"].UpdateBuffer(waves.data());
    v["count"] = count;
    v["center"].UpdateBuffer(centerV);
    v["level"] = level;
    auto &f = *this->material->FragmentShaderParams();
    f["waves"].UpdateBuffer(waves.data());
    f["count"] = count;
    f["wind"].UpdateBuffer(wind);
    f["bounds"].UpdateBuffer(bounds);
    float toSun[3] = {static_cast<float>(-light.X()), static_cast<float>(-light.Y()),
      static_cast<float>(-light.Z())};
    f["toSun"].UpdateBuffer(toSun);
    f["time"] = static_cast<float>(std::fmod(t, 3600.0));
  }

  private: gz::sim::Entity entity{gz::sim::kNullEntity}, target{gz::sim::kNullEntity};
  private: std::string follow, folder;
  private: double cell{0.06}, extent{2000.0};
  private: gz::math::Color deep{0.004f, 0.026f, 0.021f}, shallow{0.026f, 0.100f, 0.072f};   // golet yesili
  private: std::mutex mutex;                        // time, center, surface, sun
  private: gz::math::Vector3d sun{-0.5, 0.1, -0.9}; // isigin gittigi yon
  private: double time{0.0};
  private: gz::math::Vector2d center{0, 0};
  private: std::vector<double> surface;
  private: bool warned{false};
  private: gz::rendering::ScenePtr scene;
  private: gz::rendering::VisualPtr visual;
  private: gz::rendering::MaterialPtr material;
  private: gz::common::ConnectionPtr updateLink, teardownLink;
  private: gz::transport::Node node;
};
}  // namespace ituas

GZ_ADD_PLUGIN(ituas::WaterSurface, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
