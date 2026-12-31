#include "Soil.hh"
#include "BenchmarkTimer.hh"

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <sdf/Element.hh>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <set>
#include <stdexcept>

namespace lunar
{
namespace fs = std::filesystem;
namespace sim = gz::sim;
using Vector = gz::math::Vector3d;
using Seconds = std::chrono::duration<double>;
static Vec vec(const Vector &v) { return {v.X(), v.Y(), v.Z()}; }
static Vector vector3(Vec v) { return {v.x, v.y, v.z}; }

class SoilSystem final : public sim::System, public sim::ISystemConfigure,
                         public sim::ISystemPreUpdate, public sim::ISystemReset
{
  struct Tire
  {
    sim::Link link;
    std::string name;
    Vector axis;
    double radius, width;
  };
  Mode mode{Mode::SCM};
  Raster grid{};
  Contact contact;
  std::vector<Tire> tires;
  fs::file_time_type stamp;
  std::string file, tracks, deformation;
  std::ofstream telemetry;
  BenchmarkTimer timing{"soil.csv"};
  double nextLoad{}, nextTelemetry{}, nextTracks{}, nextDeformation{};
  std::uint64_t tick{};
  bool offGrid{};

  void publishDeformation(double t)
  {
    try { contact.writeDeformation(deformation, t); }
    catch (const std::exception &e)
    {
      gzwarn << "LunarSoil deformation write: " << e.what() << '\n';
    }
  }

public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override
  {
    sim::Model model(entity);
    if (!model.Valid(ecm)) throw std::invalid_argument("LunarSoil requires a model");
    const auto name = sdf->Get<std::string>("mode", "scm").first;
    if (name == "bekker-wong") mode = Mode::BekkerWong;
    else if (name != "scm") throw std::invalid_argument("unknown LunarSoil mode: " + name);

    Soil s;
    s.kc = sdf->Get("kc", s.kc).first;
    s.kphi = sdf->Get("kphi", s.kphi).first;
    s.n = sdf->Get("n", s.n).first;
    s.cohesion = sdf->Get("cohesion", s.cohesion).first;
    s.phiDeg = sdf->Get("phi_deg", s.phiDeg).first;
    s.K = sdf->Get("shear_length", s.K).first;
    s.damping = sdf->Get("damping", s.damping).first;
    s.elastic = sdf->Get("elastic", s.elastic).first;
    s.cell = sdf->Get("cell", s.cell).first;
    s.steps = sdf->Get("steps", s.steps).first;
    s.peak0 = sdf->Get("peak0", s.peak0).first;
    s.peak1 = sdf->Get("peak1", s.peak1).first;
    s.exitRatio = sdf->Get("exit_ratio", s.exitRatio).first;
    contact = Contact(s);
    file = sdf->Get<std::string>("heightmap", "").first;
    stamp = fs::last_write_time(file);
    grid = Raster::load(file);
    const auto axis = sdf->Get<Vector>("axis", Vector(0, 1, 0)).first;
    const auto radius = sdf->Get("radius", Wheel{}.radius).first;
    const auto width = sdf->Get("width", Wheel{}.width).first;
    std::set<std::string> seen;
    for (auto node = sdf->FindElement("wheel"); node; node = node->GetNextElement("wheel"))
    {
      const auto wheel = node->Get<std::string>();
      sim::Link link(model.LinkByName(ecm, wheel));
      if (!link.Valid(ecm) || !seen.insert(wheel).second)
        throw std::invalid_argument("missing or duplicate LunarSoil wheel: " + wheel);
      link.EnableVelocityChecks(ecm);
      const auto localAxis = vec(node->Get("axis", axis).first).unit();
      const auto r = node->Get("radius", radius).first;
      const auto b = node->Get("width", width).first;
      if (!(r > 0 && b > 0)) throw std::invalid_argument("invalid LunarSoil wheel dimensions");
      tires.push_back({link, wheel, vector3(localAxis), r, b});
    }
    if (tires.empty()) throw std::invalid_argument("LunarSoil requires wheel link names");
    if (mode == Mode::SCM)
    {
      tracks = sdf->Get<std::string>("tracks", "").first;
      deformation = sdf->Get<std::string>("deformation", "").first;
      if (!deformation.empty()) publishDeformation(0);
    }
    const auto path = sdf->Get<std::string>("telemetry", "").first;
    if (!path.empty())
    {
      telemetry.open(path);
      if (!telemetry) throw std::runtime_error("cannot open soil telemetry: " + path);
      telemetry << "time_s,wheel,x,y,z,fx,fy,fz,tx,ty,tz,sinkage,samples\n"
                << std::setprecision(12);
    }
    gzmsg << "LunarSoil: " << name << " on " << tires.size() << " wheels\n";
  }

  void Reset(const sim::UpdateInfo &, sim::EntityComponentManager &) override
  {
    tick = 0;
    nextLoad = nextTelemetry = nextTracks = nextDeformation = 0;
    contact.reset();
    if (!deformation.empty()) publishDeformation(0);
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override
  {
    const double dt = Seconds(info.dt).count(), t = Seconds(info.simTime).count();
    if (dt < 0) Reset(info, ecm);
    if (info.paused || dt <= 0) return;
    const auto begin = timing.start();
    if (t >= nextLoad)
    {
      nextLoad = t + .1;
      try
      {
        const auto modified = fs::last_write_time(file);
        if (modified != stamp)
        {
          grid = Raster::load(file);
          stamp = modified;
        }
      }
      catch (const std::exception &e)
      {
        gzwarn << "LunarSoil retaining previous raster: " << e.what() << '\n';
      }
    }
    ++tick;
    bool missing = false;
    const bool log = telemetry.is_open() && t >= nextTelemetry;
    for (const auto &tire : tires)
    {
      const auto v = tire.link.WorldLinearVelocity(ecm), w = tire.link.WorldAngularVelocity(ecm);
      if (!v || !w) continue;
      const auto pose = sim::worldPose(tire.link.Entity(), ecm);
      const auto center = vec(pose.Pos());
      const Wheel wheel{center, vec(pose.Rot().RotateVector(tire.axis)), vec(*v), vec(*w),
                        tire.radius, tire.width};
      const auto solve = timing.start();
      const Reaction result = contact.step(mode, grid, wheel, tire.link.Entity(), tick, dt);
      timing.contact(solve);
      missing = missing || result.outside;
      const auto f = result.force, m = result.torque;
      if (result.samples) tire.link.AddWorldWrench(ecm, vector3(f), vector3(m));
      if (log)
        telemetry << t << ',' << tire.name << ',' << center.x << ',' << center.y << ','
                  << center.z << ',' << f.x << ',' << f.y << ',' << f.z << ','
                  << m.x << ',' << m.y << ',' << m.z << ',' << result.sinkage << ','
                  << result.samples << '\n';
    }
    if (missing && !offGrid)
      gzerr << "LunarSoil: wheel outside raster. Contact is unavailable beyond its edge.\n";
    offGrid = missing;
    if (log)
    {
      telemetry.flush();
      nextTelemetry = t + .05;
    }
    if (!tracks.empty() && t >= nextTracks)
    {
      try { contact.writeTracks(tracks); }
      catch (const std::exception &e) { gzwarn << "LunarSoil track write: " << e.what() << '\n'; }
      nextTracks = t + .5;
    }
    if (!deformation.empty() && t >= nextDeformation)
    {
      publishDeformation(t);
      nextDeformation = t + .2;
    }
    timing.finish(t, begin);
  }
};
}

GZ_ADD_PLUGIN(lunar::SoilSystem, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
