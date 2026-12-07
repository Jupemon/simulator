#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/plugin/Register.hh>
#include <chrono>
#include <cmath>
#include <map>
#include <string>
#include <vector>

using namespace gz;
using namespace sim;

namespace human_gait
{
class HumanGaitPlugin : public System, public ISystemConfigure, public ISystemPreUpdate
{
public:
  void Configure(const Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm, EventManager &) override
  {
    this->model = Model(_entity);
    this->modelName = this->model.Name(_ecm);
    if (_sdf) {
      if (_sdf->HasElement("gait_hz")) this->gaitHz = _sdf->Get<double>("gait_hz");
      if (_sdf->HasElement("speed_scale")) this->speedScale = _sdf->Get<double>("speed_scale");
      if (_sdf->HasElement("move_threshold")) this->moveThreshold = _sdf->Get<double>("move_threshold");
    }
    this->joints = {
      "torso_joint","head_joint",
      "upper_arm_l_joint","lower_arm_l_joint",
      "upper_arm_r_joint","lower_arm_r_joint",
      "upper_leg_l_joint","lower_leg_l_joint","foot_l_joint",
      "upper_leg_r_joint","lower_leg_r_joint","foot_r_joint"
    };
    for (auto &jn : this->joints) {
      auto e = this->model.JointByName(_ecm, jn);
      if (e != kNullEntity) this->jointEntities[jn] = e;
    }
    gzmsg << "HumanGaitPlugin configured for [" << this->modelName << "] joints=" << this->jointEntities.size() << std::endl;
  }

  void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    if (_info.paused) return;
    double t = std::chrono::duration<double>(_info.simTime).count();

    // Detect movement from model/link linear velocity (world frame)
    bool moving = false;
    double speed = 0.0;
    auto vel = _ecm.Component<components::WorldLinearVelocity>(this->model.Entity());
    if (vel) {
      auto &v = vel->Data();
      speed = std::sqrt(v.X()*v.X() + v.Y()*v.Y());
    }
    if (speed <= this->moveThreshold) {
      auto linkEntity = this->model.LinkByName(_ecm, "collision_link");
      if (linkEntity != kNullEntity) {
        auto lvel = _ecm.Component<components::WorldLinearVelocity>(linkEntity);
        if (lvel) {
          auto &v = lvel->Data();
          speed = std::max(speed, std::sqrt(v.X()*v.X() + v.Y()*v.Y()));
        }
      }
    }
    // Some motion systems command velocity instead of setting the state velocity.
    if (speed <= this->moveThreshold) {
      auto cmd = _ecm.Component<components::WorldLinearVelocityCmd>(this->model.Entity());
      if (cmd) {
        auto &v = cmd->Data();
        speed = std::max(speed, std::sqrt(v.X()*v.X() + v.Y()*v.Y()));
      }
    }
    if (speed <= this->moveThreshold) {
      auto linkEntity = this->model.LinkByName(_ecm, "collision_link");
      if (linkEntity != kNullEntity) {
        auto cmd = _ecm.Component<components::WorldLinearVelocityCmd>(linkEntity);
        if (cmd) {
          auto &v = cmd->Data();
          speed = std::max(speed, std::sqrt(v.X()*v.X() + v.Y()*v.Y()));
        }
      }
    }
    // Fallback: detect pose displacement (covers pose-teleport motion systems).
    if (speed <= this->moveThreshold) {
      const auto pose = worldPose(this->model.Entity(), _ecm);
      const auto &pos = pose.Pos();
      if (this->hasLastPos) {
        const double dtPose = (this->lastTime > 0.0) ? (t - this->lastTime) : 0.0;
        if (dtPose > 1e-4 && dtPose < 1.0) {
          const double dx = pos.X() - this->lastPosX;
          const double dy = pos.Y() - this->lastPosY;
          speed = std::max(speed, std::sqrt(dx * dx + dy * dy) / dtPose);
        }
      }
      this->lastPosX = pos.X();
      this->lastPosY = pos.Y();
      this->hasLastPos = true;
    }
    moving = speed > this->moveThreshold;
    if (moving) {
      this->currentAmp = std::min(1.0, std::max(0.2, speed * this->speedScale));
    } else {
      this->currentAmp *= 0.9;
    }

    // Advance phase only when moving
    if (moving) {
      if (this->lastTime > 0.0) {
        double dt = t - this->lastTime;
        if (dt > 0 && dt < 1.0) this->phase += dt * 2.0 * M_PI * this->gaitHz;
      }
      this->lastTime = t;
    } else {
      // settle back to idle smoothly
      this->phase *= 0.9;
      this->lastTime = t;
      this->currentAmp *= 0.9;
    }

    double s = std::sin(this->phase);
    double a = this->currentAmp;
    std::map<std::string,double> targets;
    targets["upper_leg_l_joint"] = 0.4 * s * a;
    targets["upper_leg_r_joint"] = -0.4 * s * a;
    targets["lower_leg_l_joint"] = 0.5 * std::max(0.0, s) * a;
    targets["lower_leg_r_joint"] = 0.5 * std::max(0.0, -s) * a;
    targets["foot_l_joint"] = (-0.25 * std::max(0.0, s) + 0.05 * std::max(0.0, -s)) * a;
    targets["foot_r_joint"] = (-0.25 * std::max(0.0, -s) + 0.05 * std::max(0.0, s)) * a;
    // Arms swing opposite legs for a natural gait.
    targets["upper_arm_l_joint"] = -0.6 * s * a;
    targets["upper_arm_r_joint"] = 0.6 * s * a;
    targets["lower_arm_l_joint"] = (-0.3 - 0.25 * s) * a;
    targets["lower_arm_r_joint"] = (-0.3 + 0.25 * s) * a;
    targets["torso_joint"] = 0.03 * std::sin(this->phase * 2.0) * a;
    targets["head_joint"] = -0.02 * std::sin(this->phase * 2.0) * a;

    for (auto &kv : targets) {
      auto it = this->jointEntities.find(kv.first);
      if (it == this->jointEntities.end()) continue;
      auto e = it->second;
      auto *cmd = _ecm.Component<components::JointPositionReset>(e);
      if (!cmd) {
        _ecm.CreateComponent(e, components::JointPositionReset({kv.second}));
      } else {
        cmd->Data() = {kv.second};
      }
    }
  }

private:
  Model model;
  std::string modelName;
  double gaitHz{0.8};
  double speedScale{0.8};
  double moveThreshold{0.05};
  double phase{0.0};
  double lastTime{0.0};
  double currentAmp{0.0};
  bool hasLastPos{false};
  double lastPosX{0.0};
  double lastPosY{0.0};
  std::vector<std::string> joints;
  std::map<std::string, Entity> jointEntities;
};
}

GZ_ADD_PLUGIN(human_gait::HumanGaitPlugin, System,
  human_gait::HumanGaitPlugin::ISystemConfigure,
  human_gait::HumanGaitPlugin::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(human_gait::HumanGaitPlugin, "human_gait::HumanGaitPlugin")
