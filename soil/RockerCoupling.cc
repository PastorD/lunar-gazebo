#include "BenchmarkTimer.hh"

#include <gz/plugin/RegisterMore.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace lunar
{
namespace sim = gz::sim;

// Use a differential with finite compliance. Couple both joints
// passively by storing elastic energy in the *sum* of their rotations.
// Both generalized forces have the same sign as -dV/dq for V = k(qL+qR)^2/2.
class RockerCoupling final : public sim::System, public sim::ISystemConfigure,
                             public sim::ISystemPreUpdate, public sim::ISystemReset
{
  sim::Joint left, right;
  double stiffness{200000}, damping{2500}, limit{1500}, nextLog{};
  std::ofstream telemetry;
  BenchmarkTimer timing{"rocker.csv"};

public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override
  {
    sim::Model model(entity);
    left.ResetEntity(model.JointByName(ecm, sdf->Get<std::string>("left", "rocker_left_joint").first));
    right.ResetEntity(model.JointByName(ecm, sdf->Get<std::string>("right", "rocker_right_joint").first));
    if (!left.Valid(ecm) || !right.Valid(ecm) || left.Entity() == right.Entity())
      throw std::invalid_argument("RockerCoupling requires two distinct rocker joints");
    for (auto *joint : {&left, &right})
    {
      joint->EnablePositionCheck(ecm);
      joint->EnableVelocityCheck(ecm);
    }
    stiffness = sdf->Get("stiffness", stiffness).first;
    damping = sdf->Get("damping", damping).first;
    limit = sdf->Get("max_effort", limit).first;
    if (!(stiffness > 0 && damping >= 0 && limit > 0 && std::isfinite(stiffness+damping+limit)))
      throw std::invalid_argument("invalid RockerCoupling parameters");
    const auto path = sdf->Get<std::string>("telemetry", "").first;
    if (!path.empty())
    {
      telemetry.open(path);
      if (!telemetry) throw std::runtime_error("cannot open rocker telemetry: " + path);
      telemetry << "time_s,left_rad,right_rad,sum_rad,torque_nm\n";
    }
  }

  void Reset(const sim::UpdateInfo &, sim::EntityComponentManager &) override { nextLog = 0; }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override
  {
    using Seconds = std::chrono::duration<double>;
    if (info.paused || Seconds(info.dt).count() <= 0) return;
    const auto begin = timing.start();
    auto ql = left.Position(ecm), qr = right.Position(ecm);
    auto vl = left.Velocity(ecm), vr = right.Velocity(ecm);
    if (!ql || !qr || !vl || !vr || ql->size() != 1 || qr->size() != 1
        || vl->size() != 1 || vr->size() != 1) return;
    const double sum = ql->front()+qr->front();
    const double rate = vl->front()+vr->front();
    const double torque = std::clamp(-stiffness*sum-damping*rate, -limit, limit);
    left.SetForce(ecm, {torque});
    right.SetForce(ecm, {torque});
    const double t = Seconds(info.simTime).count();
    if (telemetry.is_open() && t >= nextLog)
    {
      telemetry << t << ',' << ql->front() << ',' << qr->front() << ',' << sum << ','
                << torque << std::endl;
      nextLog = t + .05;
    }
    timing.finish(t, begin);
  }
};
}
GZ_ADD_PLUGIN(lunar::RockerCoupling, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
