// 1 kHz telemetry logger for whole-robot mobile manipulation (TRACER 2.0 + UF850 + atom_gripper_gz).
// Logs 33 numeric columns with header:
//   step sim_ns bx by bz b_roll b_pitch b_yaw qL qR tx ty tz t_roll t_pitch t_yaw
//   left_pts right_pts left_depth right_depth guide_wall_pts guide_wall_depth
//   seat_pts seat_depth neighbor_pts neighbor_depth j1 j2 j3 j4 j5 j6 release_auth
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace atom {

class MobileTrace final : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate,
                          public gz::sim::ISystemPostUpdate {
 public:
  ~MobileTrace() override {
    if (this->out.is_open()) {
      this->out.flush();
      this->out.close();
    }
  }

  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override {
    this->modelEntity = _entity;
    gz::sim::Model model(_entity);
    if (!model.Valid(_ecm)) return;

    this->left = model.JointByName(_ecm, "left_finger_joint");
    this->right = model.JointByName(_ecm, "right_finger_joint");
    this->baseLink = model.LinkByName(_ecm, "base_link");
    if (this->baseLink != gz::sim::kNullEntity) {
      gz::sim::Link bl(this->baseLink);
      bl.EnableVelocityChecks(_ecm, true);
    }
    for (int i = 1; i <= 6; ++i) {
      this->arm[i - 1] = model.JointByName(_ecm, "joint" + std::to_string(i));
    }
    auto ensurePos = [&](gz::sim::Entity j) {
      if (j != gz::sim::kNullEntity && !_ecm.Component<gz::sim::components::JointPosition>(j))
        _ecm.CreateComponent(j, gz::sim::components::JointPosition());
    };
    ensurePos(this->left);
    ensurePos(this->right);
    for (auto j : this->arm) ensurePos(j);

    if (_sdf->HasElement("output_file"))
      this->out.open(_sdf->Get<std::string>("output_file"));
    else
      this->out.open("mobile_trace.tsv");
    this->out << std::setprecision(10);
    this->rowBuf << std::setprecision(10);
    if (this->out.is_open()) {
      this->out
          << "# columns: step sim_ns bx by bz b_roll b_pitch b_yaw qL qR "
          << "tx ty tz t_roll t_pitch t_yaw "
          << "left_pts right_pts left_depth right_depth "
          << "guide_wall_pts guide_wall_depth seat_pts seat_depth "
          << "neighbor_pts neighbor_depth j1 j2 j3 j4 j5 j6 release_auth\n";
      this->out.flush();
    }

    if (_sdf->HasElement("tube_model"))
      this->tubeName = _sdf->Get<std::string>("tube_model");
    if (_sdf->HasElement("initial_brake"))
      this->brakeEngaged = _sdf->Get<bool>("initial_brake");

    this->graspPub = this->gzNode.Advertise<gz::msgs::Vector3d>("/atom/mobile/grasp_status");
    this->gzNode.Subscribe("/atom/base/brake", &MobileTrace::OnBrake, this);
    // Purely offline audit recording of controller release authorization window.
    this->gzNode.Subscribe("/atom/manip/release_authorized", &MobileTrace::OnReleaseAuth, this);
  }

  void OnBrake(const gz::msgs::Boolean &_msg) {
    std::lock_guard<std::mutex> lk(this->mtx);
    if (_msg.data() && !this->brakeEngaged) {
      this->brakeLockPending = true;
    }
    this->brakeEngaged = _msg.data();
  }

  void OnReleaseAuth(const gz::msgs::Boolean &_msg) {
    std::lock_guard<std::mutex> lk(this->mtx);
    this->releaseAuthorized = _msg.data();
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override {
    if (_info.paused) return;
    bool engaged = false;
    bool lockNow = false;
    {
      std::lock_guard<std::mutex> lk(this->mtx);
      engaged = this->brakeEngaged;
      lockNow = this->brakeLockPending;
      this->brakeLockPending = false;
    }
    if (!engaged || this->baseLink == gz::sim::kNullEntity) return;

    const auto *pose = _ecm.Component<gz::sim::components::Pose>(this->modelEntity);
    if (!pose) return;
    const double x = pose->Data().Pos().X();
    const double y = pose->Data().Pos().Y();
    const double yaw = pose->Data().Rot().Yaw();

    if (lockNow || !this->brakeLockedInit) {
      this->lockX = x;
      this->lockY = y;
      this->lockYaw = yaw;
      this->brakeLockedInit = true;
    }

    gz::sim::Link bl(this->baseLink);
    auto vLin = bl.WorldLinearVelocity(_ecm);
    auto vAng = bl.WorldAngularVelocity(_ecm);
    const double vx = vLin ? vLin->X() : 0.0;
    const double vy = vLin ? vLin->Y() : 0.0;
    const double wz = vAng ? vAng->Z() : 0.0;

    auto wrap = [](double a) {
      while (a > M_PI) a -= 2.0 * M_PI;
      while (a < -M_PI) a += 2.0 * M_PI;
      return a;
    };

    const double ex = x - this->lockX;
    const double ey = y - this->lockY;
    const double eyaw = wrap(yaw - this->lockYaw);

    // Critically damped planar parking brake (zeta ~ 1.0 for M~75kg, Izz~6kg*m^2 at 1ms;
    // discrete eigenvalues strictly in (0,1), <0.05mm static flex under arm reaction wrenches,
    // disabled whenever /atom/base/brake is false during driving).
    const double fx = std::clamp(-3000000.0 * ex - 30000.0 * vx, -3000.0, 3000.0);
    const double fy = std::clamp(-3000000.0 * ey - 30000.0 * vy, -3000.0, 3000.0);
    const double tz = std::clamp(-400000.0 * eyaw - 3000.0 * wz, -1500.0, 1500.0);
    bl.AddWorldWrench(_ecm, gz::math::Vector3d(fx, fy, 0.0), gz::math::Vector3d(0.0, 0.0, tz));
  }

  void PostUpdate(const gz::sim::UpdateInfo &_info,
                  const gz::sim::EntityComponentManager &_ecm) override {
    if (_info.paused || !this->out.is_open()) return;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime).count();

    auto getPos = [&](gz::sim::Entity j) {
      if (j == gz::sim::kNullEntity) return 0.0;
      auto *c = _ecm.Component<gz::sim::components::JointPosition>(j);
      return (c && !c->Data().empty()) ? c->Data()[0] : 0.0;
    };

    double bx = 0.0, by = 0.0, bz = 0.0;
    double bRoll = 0.0, bPitch = 0.0, bYaw = 0.0;
    if (auto *p = _ecm.Component<gz::sim::components::Pose>(this->modelEntity)) {
      bx = p->Data().Pos().X();
      by = p->Data().Pos().Y();
      bz = p->Data().Pos().Z();
      bRoll = p->Data().Rot().Roll();
      bPitch = p->Data().Rot().Pitch();
      bYaw = p->Data().Rot().Yaw();
    }

    if (!this->tubeName.empty() && this->tubeEntity == gz::sim::kNullEntity) {
      this->tubeEntity = _ecm.EntityByComponents(gz::sim::components::Name(this->tubeName));
    }
    double tx = 0.0, ty = 0.0, tz = 0.0;
    double tRoll = 0.0, tPitch = 0.0, tYaw = 0.0;
    if (this->tubeEntity != gz::sim::kNullEntity) {
      if (auto *p = _ecm.Component<gz::sim::components::Pose>(this->tubeEntity)) {
        tx = p->Data().Pos().X();
        ty = p->Data().Pos().Y();
        tz = p->Data().Pos().Z();
        tRoll = p->Data().Rot().Roll();
        tPitch = p->Data().Rot().Pitch();
        tYaw = p->Data().Rot().Yaw();
      }
    }

    int leftPts = 0, rightPts = 0;
    double leftMaxDepth = 0.0, rightMaxDepth = 0.0;
    int guideWallPts = 0, seatPts = 0;
    double guideWallMaxDepth = 0.0, seatMaxDepth = 0.0;
    int neighborRackPts = 0, neighborOtherPts = 0;
    double neighborMaxDepth = 0.0;

    _ecm.Each<gz::sim::components::ContactSensorData>(
        [&](const gz::sim::Entity &_ent,
            const gz::sim::components::ContactSensorData *_data) -> bool {
          const auto *nm = _ecm.Component<gz::sim::components::Name>(_ent);
          const std::string ename = nm ? nm->Data() : "";
          const bool isRackSensor = (ename.find("rack_") != std::string::npos);
          const bool isRackGuide = (ename == "rack_guide_contact" ||
                                    ename.find("guide_contact") != std::string::npos);
          const bool isRackSeat = (ename == "rack_seat_contact" ||
                                   ename.find("seat_contact") != std::string::npos);
          const bool isRackNeighbor = (ename == "rack_neighbor_contact" ||
                                       ename.find("neighbor_contact") != std::string::npos);

          for (int i = 0; i < _data->Data().contact_size(); ++i) {
            const auto &ct = _data->Data().contact(i);
            const std::string &c1 = ct.collision1().name();
            const std::string &c2 = ct.collision2().name();

            // 1. Audit any unintended positive-depth contact with physical neighbor tubes
            //    from ANY robot link, finger, camera, or transfer_tube.
            if (isRackNeighbor ||
                c1.find("neighbor_tube") != std::string::npos ||
                c2.find("neighbor_tube") != std::string::npos) {
              for (int k = 0; k < ct.depth_size(); ++k) {
                const double d = ct.depth(k);
                if (d <= 0.0) continue;
                if (isRackNeighbor) {
                  ++neighborRackPts;
                } else {
                  ++neighborOtherPts;
                }
                if (d > neighborMaxDepth) neighborMaxDepth = d;
              }
              if (isRackNeighbor) continue;
            }

            // Remaining channels strictly track contacts involving the target transfer tube.
            if (!this->tubeName.empty() &&
                c1.find(this->tubeName) == std::string::npos &&
                c2.find(this->tubeName) == std::string::npos) {
              continue;
            }

            // 2. Guide-plate wall contact vs target tube.
            if (isRackGuide ||
                c1.find("guide_") != std::string::npos ||
                c2.find("guide_") != std::string::npos) {
              for (int k = 0; k < ct.depth_size(); ++k) {
                const double d = ct.depth(k);
                if (d <= 0.0) continue;
                ++guideWallPts;
                if (d > guideWallMaxDepth) guideWallMaxDepth = d;
              }
              continue;
            }

            // 3. Rack seat support contact vs target tube.
            if (isRackSeat ||
                c1.find("seat_col") != std::string::npos ||
                c2.find("seat_col") != std::string::npos) {
              for (int k = 0; k < ct.depth_size(); ++k) {
                const double d = ct.depth(k);
                if (d <= 0.0) continue;
                ++seatPts;
                if (d > seatMaxDepth) seatMaxDepth = d;
              }
              continue;
            }

            // 4. Left / right finger contact vs target tube (ignore rack sensors).
            if (isRackSensor) continue;
            const bool isLeft = (ename.find("left") != std::string::npos ||
                                 c1.find("left_3") != std::string::npos ||
                                 c2.find("left_3") != std::string::npos ||
                                 c1.find("left_v_") != std::string::npos ||
                                 c2.find("left_v_") != std::string::npos ||
                                 c1.find("left_finger") != std::string::npos ||
                                 c2.find("left_finger") != std::string::npos);
            const bool isRight = (ename.find("right") != std::string::npos ||
                                  c1.find("right_3") != std::string::npos ||
                                  c2.find("right_3") != std::string::npos ||
                                  c1.find("right_v_") != std::string::npos ||
                                  c2.find("right_v_") != std::string::npos ||
                                  c1.find("right_finger") != std::string::npos ||
                                  c2.find("right_finger") != std::string::npos);
            for (int k = 0; k < ct.depth_size(); ++k) {
              const double d = ct.depth(k);
              // Require strictly positive penetration depth.
              if (d <= 0.0) continue;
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

    // Avoid double-counting if both rack_neighbor_contact and a finger sensor report the same pair,
    // while still catching neighbor contacts even if only one sensor fires.
    const int neighborPts = std::max(neighborRackPts, neighborOtherPts);

    int relAuthInt = 0;
    {
      std::lock_guard<std::mutex> lk(this->mtx);
      relAuthInt = this->releaseAuthorized ? 1 : 0;
    }

    this->rowBuf.str("");
    this->rowBuf.clear();
    this->rowBuf << _info.iterations << '\t' << ns
                 << '\t' << bx << '\t' << by << '\t' << bz
                 << '\t' << bRoll << '\t' << bPitch << '\t' << bYaw
                 << '\t' << getPos(this->left) << '\t' << getPos(this->right)
                 << '\t' << tx << '\t' << ty << '\t' << tz
                 << '\t' << tRoll << '\t' << tPitch << '\t' << tYaw
                 << '\t' << leftPts << '\t' << rightPts
                 << '\t' << leftMaxDepth << '\t' << rightMaxDepth
                 << '\t' << guideWallPts << '\t' << guideWallMaxDepth
                 << '\t' << seatPts << '\t' << seatMaxDepth
                 << '\t' << neighborPts << '\t' << neighborMaxDepth;
    for (auto j : this->arm) this->rowBuf << '\t' << getPos(j);
    this->rowBuf << '\t' << relAuthInt << '\n';
    const std::string line = this->rowBuf.str();
    this->out.write(line.data(), static_cast<std::streamsize>(line.size()));
    this->out.flush();

    if (_info.iterations % 50 == 0) {
      gz::msgs::Vector3d gmsg;
      gmsg.set_x(static_cast<double>(leftPts));
      gmsg.set_y(static_cast<double>(rightPts));
      gmsg.set_z(getPos(this->left) * 1000.0);
      this->graspPub.Publish(gmsg);
    }
  }

 private:
  gz::transport::Node gzNode;
  gz::transport::Node::Publisher graspPub;
  std::mutex mtx;
  gz::sim::Entity modelEntity{gz::sim::kNullEntity};
  gz::sim::Entity baseLink{gz::sim::kNullEntity};
  gz::sim::Entity left{gz::sim::kNullEntity};
  gz::sim::Entity right{gz::sim::kNullEntity};
  gz::sim::Entity arm[6]{gz::sim::kNullEntity, gz::sim::kNullEntity, gz::sim::kNullEntity,
                         gz::sim::kNullEntity, gz::sim::kNullEntity, gz::sim::kNullEntity};
  gz::sim::Entity tubeEntity{gz::sim::kNullEntity};
  std::string tubeName{"transfer_tube"};
  bool brakeEngaged{true};
  bool brakeLockPending{true};
  bool brakeLockedInit{false};
  bool releaseAuthorized{false};
  double lockX{0.0};
  double lockY{0.0};
  double lockYaw{0.0};
  std::ostringstream rowBuf;
  std::ofstream out;
};

}  // namespace atom

GZ_ADD_PLUGIN(atom::MobileTrace,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate,
              gz::sim::ISystemPostUpdate)
