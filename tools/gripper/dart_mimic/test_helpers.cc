// Test-only Gazebo Sim System plugins for A03 DART mimic validation:
//  1. atom::PulseInjector : applies exact world-frame force (force_y, force_z) on
//     one link during [start_step, end_step] (PULSE_20261223 & gravity-load hold).
//  2. atom::BenchTrace    : logs 1 kHz joint positions/velocities, optional gauge
//     pose, and live ContactSensorData bilateral contact counts & depths.
#include <chrono>
#include <fstream>
#include <iomanip>
#include <string>

#include <gz/math/Vector3.hh>
#include <gz/msgs/contacts.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

namespace atom {

class PulseInjector final : public gz::sim::System,
                            public gz::sim::ISystemConfigure,
                            public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override {
    gz::sim::Model model(_entity);
    if (!model.Valid(_ecm)) return;
    if (_sdf->HasElement("link_name"))
      this->link = model.LinkByName(_ecm, _sdf->Get<std::string>("link_name"));
    if (_sdf->HasElement("force_y"))
      this->forceY = _sdf->Get<double>("force_y");
    if (_sdf->HasElement("force_z"))
      this->forceZ = _sdf->Get<double>("force_z");
    if (_sdf->HasElement("start_step"))
      this->startStep = _sdf->Get<int>("start_step");
    if (_sdf->HasElement("end_step"))
      this->endStep = _sdf->Get<int>("end_step");
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override {
    if (_info.paused || this->link == gz::sim::kNullEntity) return;
    const int step = static_cast<int>(_info.iterations);
    if (step >= this->startStep && step <= this->endStep &&
        (this->forceY != 0.0 || this->forceZ != 0.0)) {
      gz::sim::Link l(this->link);
      l.AddWorldForce(_ecm, gz::math::Vector3d(0.0, this->forceY, this->forceZ));
    }
  }

 private:
  gz::sim::Entity link{gz::sim::kNullEntity};
  double forceY{0.0};
  double forceZ{0.0};
  int startStep{3};
  int endStep{6};
};

class BenchTrace final : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPostUpdate {
 public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override {
    gz::sim::Model model(_entity);
    if (!model.Valid(_ecm)) return;
    this->left = model.JointByName(_ecm, "left_finger_joint");
    this->right = model.JointByName(_ecm, "right_finger_joint");
    for (auto j : {this->left, this->right}) {
      if (j != gz::sim::kNullEntity) {
        if (!_ecm.Component<gz::sim::components::JointPosition>(j))
          _ecm.CreateComponent(j, gz::sim::components::JointPosition());
        if (!_ecm.Component<gz::sim::components::JointVelocity>(j))
          _ecm.CreateComponent(j, gz::sim::components::JointVelocity());
      }
    }
    if (_sdf->HasElement("output_file"))
      this->out.open(_sdf->Get<std::string>("output_file"));
    else
      this->out.open("trace.tsv");
    this->out << std::setprecision(12);
    if (_sdf->HasElement("gauge_model"))
      this->gaugeName = _sdf->Get<std::string>("gauge_model");
  }

  void PostUpdate(const gz::sim::UpdateInfo &_info,
                  const gz::sim::EntityComponentManager &_ecm) override {
    if (_info.paused || !this->out.is_open()) return;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime).count();
    auto get1 = [&](gz::sim::Entity j, bool vel) {
      if (j == gz::sim::kNullEntity) return 0.0;
      if (vel) {
        auto *c = _ecm.Component<gz::sim::components::JointVelocity>(j);
        return (c && !c->Data().empty()) ? c->Data()[0] : 0.0;
      }
      auto *c = _ecm.Component<gz::sim::components::JointPosition>(j);
      return (c && !c->Data().empty()) ? c->Data()[0] : 0.0;
    };
    this->out << _info.iterations << '\t' << ns
              << '\t' << get1(this->left, false) << '\t' << get1(this->right, false)
              << '\t' << get1(this->left, true) << '\t' << get1(this->right, true);
    if (!this->gaugeName.empty()) {
      if (this->gauge == gz::sim::kNullEntity) {
        this->gauge = _ecm.EntityByComponents(gz::sim::components::Name(this->gaugeName));
      }
      double gx = 0.0, gy = 0.0, gz_v = 0.0;
      if (this->gauge != gz::sim::kNullEntity) {
        auto *p = _ecm.Component<gz::sim::components::Pose>(this->gauge);
        if (p) {
          gx = p->Data().Pos().X();
          gy = p->Data().Pos().Y();
          gz_v = p->Data().Pos().Z();
        }
      }
      int leftPts = 0, rightPts = 0;
      double leftMaxDepth = 0.0, rightMaxDepth = 0.0;
      _ecm.Each<gz::sim::components::ContactSensorData>(
          [&](const gz::sim::Entity &_ent,
              const gz::sim::components::ContactSensorData *_data) -> bool {
            const auto *nm = _ecm.Component<gz::sim::components::Name>(_ent);
            const std::string ename = nm ? nm->Data() : "";
            for (int i = 0; i < _data->Data().contact_size(); ++i) {
              const auto &ct = _data->Data().contact(i);
              const std::string c1 = ct.collision1().name();
              const std::string c2 = ct.collision2().name();
              const bool isLeft = (ename == "left_3" || c1.find("left_3") != std::string::npos ||
                                   c2.find("left_3") != std::string::npos);
              const bool isRight = (ename == "right_3" || c1.find("right_3") != std::string::npos ||
                                    c2.find("right_3") != std::string::npos);
              for (int k = 0; k < ct.depth_size(); ++k) {
                const double d = ct.depth(k);
                if (isLeft) {
                  ++leftPts;
                  if (d > leftMaxDepth) leftMaxDepth = d;
                }
                if (isRight) {
                  ++rightPts;
                  if (d > rightMaxDepth) rightMaxDepth = d;
                }
              }
            }
            return true;
          });
      this->out << '\t' << gx << '\t' << gy << '\t' << gz_v
                << '\t' << leftPts << '\t' << rightPts
                << '\t' << leftMaxDepth << '\t' << rightMaxDepth;
    }
    this->out << '\n';
  }

 private:
  gz::sim::Entity left{gz::sim::kNullEntity};
  gz::sim::Entity right{gz::sim::kNullEntity};
  gz::sim::Entity gauge{gz::sim::kNullEntity};
  std::string gaugeName;
  std::ofstream out;
};

}  // namespace atom

GZ_ADD_PLUGIN(atom::PulseInjector,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)

GZ_ADD_PLUGIN(atom::BenchTrace,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPostUpdate)
