#include "BenchmarkTimer.hh"

#include <gz/plugin/RegisterMore.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/rendering/Events.hh>

#include <atomic>
#include <memory>

namespace lunar
{
namespace sim = gz::sim;

// Only the benchmark world's SDF requests this observer. Its update span
// includes the soil and rocker callbacks. Other PostUpdate systems can run
// concurrently, so this is not the time to complete a whole simulation tick.
class BenchmarkSystem final : public sim::System, public sim::ISystemConfigure,
                              public sim::ISystemConfigurePriority,
                              public sim::ISystemPreUpdate, public sim::ISystemPostUpdate
{
  BenchmarkTimer server{"server.csv"};
  BenchmarkTimer::Clock::time_point begin;

  // Keep the render-thread state alive through in-flight callbacks on teardown.
  struct Render
  {
    BenchmarkTimer timer{"render.csv", 0};
    std::atomic<double> latest{0};
    BenchmarkTimer::Clock::time_point start;
    double stamp{};
  };
  std::shared_ptr<Render> render;
  gz::common::ConnectionPtr pre, post;

public:
  PriorityType ConfigurePriority() override { return sim::systems::kUserCommandsPriority - 1; }

  void Configure(const sim::Entity &, const std::shared_ptr<const sdf::Element> &,
                 sim::EntityComponentManager &, sim::EventManager &events) override
  {
    // Regular PreRender/PostRender subscriptions force rendering at physics
    // frequency. Older Jetty releases have no passive hooks, so omit this file.
#if GZ_SIM_MAJOR_VERSION > 10 || GZ_SIM_MINOR_VERSION >= 8
    if (!server.enabled()) return;
    render = std::make_shared<Render>();
    pre = events.Connect<sim::events::OnDemandPreRender>([r = render]
    {
      r->stamp = r->latest.load(std::memory_order_relaxed);
      r->start = r->timer.start();
    });
    post = events.Connect<sim::events::OnDemandPostRender>([r = render]
    {
      r->timer.finish(r->stamp, r->start);
    });
#endif
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &) override
  {
    if (info.paused || info.dt.count() <= 0) return;
    begin = server.start();
    if (render)
      render->latest.store(BenchmarkTimer::Seconds(info.simTime).count(), std::memory_order_relaxed);
  }

  void PostUpdate(const sim::UpdateInfo &info, const sim::EntityComponentManager &) override
  {
    if (info.paused || info.dt.count() <= 0) return;
    server.finish(BenchmarkTimer::Seconds(info.simTime).count(), begin);
  }
};
}

GZ_ADD_PLUGIN(lunar::BenchmarkSystem, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemConfigurePriority, gz::sim::ISystemPreUpdate,
              gz::sim::ISystemPostUpdate)
