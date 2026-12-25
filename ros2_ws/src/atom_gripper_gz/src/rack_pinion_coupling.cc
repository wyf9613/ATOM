// Bilateral 1:1 mechanical rack-and-pinion coupling System plugin for Gazebo Sim (DART).
// Enforces q_follower = multiplier * q_leader + offset via equal-and-opposite
// internal coupling forces (+Fc on follower, -multiplier * Fc on leader) so
// momentum is conserved and external contact forces transfer bidirectionally
// across both fingers while only the leader joint is actuated.
//
// Includes conditional-integration anti-windup so sustained unilateral stalls
// or actuator force limits cannot wind up the coupling integrator.
//
// Declare this plugin AFTER any leader JointPositionController /
// JointTrajectoryController in the SDF <model> so its PreUpdate adds the
// internal reaction force on top of the leader actuator command.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>

namespace atom {

class RackPinionCoupling final
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override {
    gz::sim::Model model(_entity);
    if (!model.Valid(_ecm)) return;

    auto readStr = [&](const char *tag, const std::string &def) {
      return _sdf->HasElement(tag) ? _sdf->Get<std::string>(tag) : def;
    };
    auto readDbl = [&](const char *tag, double def) {
      return _sdf->HasElement(tag) ? _sdf->Get<double>(tag) : def;
    };

    const std::string leaderName = readStr("leader_joint", "left_finger_joint");
    const std::string followerName = readStr("follower_joint", "right_finger_joint");
    this->multiplier = readDbl("multiplier", 1.0);
    this->offset = readDbl("offset", 0.0);
    this->kp = readDbl("stiffness", 9000.0);
    this->kd = readDbl("damping", 20.0);
    this->ki = readDbl("integral_gain", 200000.0);
    this->maxIntForce = readDbl("max_integral_force", 25.0);
    this->maxForce = readDbl("max_force", 40.0);

    this->leader = model.JointByName(_ecm, leaderName);
    this->follower = model.JointByName(_ecm, followerName);
    if (this->leader == gz::sim::kNullEntity ||
        this->follower == gz::sim::kNullEntity ||
        this->leader == this->follower) {
      return;
    }

    for (auto j : {this->leader, this->follower}) {
      if (!_ecm.Component<gz::sim::components::JointPosition>(j))
        _ecm.CreateComponent(j, gz::sim::components::JointPosition());
      if (!_ecm.Component<gz::sim::components::JointVelocity>(j))
        _ecm.CreateComponent(j, gz::sim::components::JointVelocity());
    }
    this->valid = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override {
    if (!this->valid || _info.paused) return;

    const auto *posL = _ecm.Component<gz::sim::components::JointPosition>(this->leader);
    const auto *posR = _ecm.Component<gz::sim::components::JointPosition>(this->follower);
    const auto *velL = _ecm.Component<gz::sim::components::JointVelocity>(this->leader);
    const auto *velR = _ecm.Component<gz::sim::components::JointVelocity>(this->follower);

    const double qL = (posL && !posL->Data().empty()) ? posL->Data()[0] : 0.0;
    const double qR = (posR && !posR->Data().empty()) ? posR->Data()[0] : 0.0;
    const double vL = (velL && !velL->Data().empty()) ? velL->Data()[0] : 0.0;
    const double vR = (velR && !velR->Data().empty()) ? velR->Data()[0] : 0.0;

    const double dt = std::chrono::duration<double>(_info.dt).count();
    const double err = qR - (this->multiplier * qL + this->offset);
    const double derr = vR - this->multiplier * vL;

    const double pd = -this->kp * err - this->kd * derr;
    const double unsat = pd + this->intForce;

    if (dt > 0.0 && this->ki > 0.0) {
      const double dInt = -this->ki * err * dt;
      const bool satHigh = (unsat >= this->maxForce) && (dInt > 0.0);
      const bool satLow = (unsat <= -this->maxForce) && (dInt < 0.0);
      if (!satHigh && !satLow) {
        this->intForce = std::clamp(this->intForce + dInt,
                                    -this->maxIntForce, this->maxIntForce);
      }
    }

    const double fc = std::clamp(pd + this->intForce, -this->maxForce, this->maxForce);

    // Equal and opposite internal constraint force: +fc on follower, -m*fc on leader.
    addForce(_ecm, this->follower, fc);
    addForce(_ecm, this->leader, -this->multiplier * fc);
  }

 private:
  static void addForce(gz::sim::EntityComponentManager &_ecm,
                       gz::sim::Entity _joint, double _delta) {
    auto *cmd = _ecm.Component<gz::sim::components::JointForceCmd>(_joint);
    if (!cmd) {
      _ecm.CreateComponent(_joint, gz::sim::components::JointForceCmd({_delta}));
    } else if (cmd->Data().empty()) {
      cmd->Data().push_back(_delta);
    } else {
      cmd->Data()[0] += _delta;
    }
  }

  gz::sim::Entity leader{gz::sim::kNullEntity};
  gz::sim::Entity follower{gz::sim::kNullEntity};
  double multiplier{1.0};
  double offset{0.0};
  double kp{9000.0};
  double kd{20.0};
  double ki{200000.0};
  double maxIntForce{25.0};
  double maxForce{40.0};
  double intForce{0.0};
  bool valid{false};
};

}  // namespace atom

GZ_ADD_PLUGIN(atom::RackPinionCoupling,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
