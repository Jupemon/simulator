#include <gazebo_ros_actor_plugin/gazebo_ros_actor_command.h>

#include <algorithm>
#include <cmath>

#include <gz/sim/components/Model.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/rendering/Events.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Mesh.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Node.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/Skeleton.hh>
#include <gz/common/SkeletonAnimation.hh>

using namespace gazebo_ros_actor_plugin;

GazeboRosActorCommand::GazeboRosActorCommand()
  : modelEntity_(gz::sim::kNullEntity),
    groundRayEntity_(gz::sim::kNullEntity),
    driveEntity_(gz::sim::kNullEntity),
    animationFactor_(4.0),
    lastUpdate_(std::chrono::steady_clock::duration::zero()),
    lastPosePublish_(std::chrono::steady_clock::duration::zero()),
    followMode_("velocity"),
    targetVel_(gz::math::Pose3d::Zero),
    linVelocity_(1.0),
    angVelocity_(GZ_DTOR(10)),
    idx_(0),
    linTolerance_(0.1),
    angTolerance_(GZ_DTOR(5)),
    defaultRotation_(M_PI/2),
    pathCompletedLogged_(false),
    hasReceivedInitialPath_(false),
    groundFollow_(true),
    groundRayHeight_(50.0),
    groundRayDepth_(100.0),
    groundOffset_(0.0),
    maxGroundStep_(0.15),
    worldEntity_(gz::sim::kNullEntity),
    raycastReady_(false) {
  this->animSpeedFactor_ = this->animationFactor_;
}

void GazeboRosActorCommand::Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &_eventMgr) {

  this->modelEntity_ = _entity;

  auto modelComp = _ecm.Component<gz::sim::components::Model>(_entity);
  if (!modelComp)
  {
    gzerr << "GazeboRosActorCommand: Entity [" << _entity
          << "] is not a model. This plugin now controls model-based walkers." << std::endl;
    return;
  }

  gz::sim::Model model(_entity);
  this->modelName_ = model.Name(_ecm);
  if (this->modelName_.empty()) this->modelName_ = "walker";
  this->worldEntity_ = gz::sim::worldEntity(_ecm);

  if (_sdf->HasElement("follow_mode")) {
    this->followMode_ = _sdf->Get<std::string>("follow_mode");
  }
  if (_sdf->HasElement("vel_topic")) {
    this->velTopic_ = _sdf->Get<std::string>("vel_topic");
  }
  if (_sdf->HasElement("path_topic")) {
    this->pathTopic_ = _sdf->Get<std::string>("path_topic");
  }
  this->poseTopic_ = "/actor/pose";
  if (_sdf->HasElement("pose_topic")) {
    this->poseTopic_ = _sdf->Get<std::string>("pose_topic");
  }
  if (_sdf->HasElement("linear_tolerance")) {
    this->linTolerance_ = _sdf->Get<double>("linear_tolerance");
  }
  if (_sdf->HasElement("linear_velocity")) {
    this->linVelocity_ = _sdf->Get<double>("linear_velocity");
  }
  if (_sdf->HasElement("angular_tolerance")) {
    this->angTolerance_ = _sdf->Get<double>("angular_tolerance");
  }
  if (_sdf->HasElement("angular_velocity")) {
    this->angVelocity_ = _sdf->Get<double>("angular_velocity");
  }
  if (_sdf->HasElement("animation_factor")) {
    this->animationFactor_ = _sdf->Get<double>("animation_factor");
  }
  this->animSpeedFactor_ = this->animationFactor_;
  if (_sdf->HasElement("animation_speed_factor")) {
    this->animSpeedFactor_ = _sdf->Get<double>("animation_speed_factor");
  }
  if (_sdf->HasElement("animation_name")) {
    this->animName_ = _sdf->Get<std::string>("animation_name");
  }
  if (_sdf->HasElement("enable_animation")) {
    this->animEnabled_ = _sdf->Get<bool>("enable_animation");
  }
  if (_sdf->HasElement("default_rotation")) {
    this->defaultRotation_ = _sdf->Get<double>("default_rotation");
  }
  if (_sdf->HasElement("ground_follow")) {
    this->groundFollow_ = _sdf->Get<bool>("ground_follow");
  }
  if (_sdf->HasElement("ground_ray_height")) {
    this->groundRayHeight_ = _sdf->Get<double>("ground_ray_height");
  }
  if (_sdf->HasElement("ground_ray_depth")) {
    this->groundRayDepth_ = _sdf->Get<double>("ground_ray_depth");
  }
  if (_sdf->HasElement("ground_offset")) {
    this->groundOffset_ = _sdf->Get<double>("ground_offset");
  }
  if (_sdf->HasElement("max_ground_step")) {
    this->maxGroundStep_ = _sdf->Get<double>("max_ground_step");
  }
  if (_sdf->HasElement("ground_ray_entity")) {
    this->groundRayEntityName_ = _sdf->Get<std::string>("ground_ray_entity");
  }

  this->driveEntity_ = this->modelEntity_;

  if (this->groundFollow_) {
    this->groundRayEntity_ = this->driveEntity_;
    if (!this->groundRayEntityName_.empty()) {
      auto named = model.LinkByName(_ecm, this->groundRayEntityName_);
      if (named != gz::sim::kNullEntity) this->groundRayEntity_ = named;
    }

    auto raycastComp = _ecm.Component<gz::sim::components::RaycastData>(this->groundRayEntity_);
    if (nullptr == raycastComp) {
      gz::sim::components::RaycastDataInfo raycastInfo;
      // Cast from model center to avoid yaw-rotation sampling jitter on slopes.
      // Self-hits are filtered in UpdateGroundFollowing.
      raycastInfo.rays.push_back({gz::math::Vector3d(0.0, 0, this->groundRayHeight_),
                                  gz::math::Vector3d(0.0, 0, -this->groundRayDepth_)});
      gz::sim::components::RaycastResultInfo emptyResult;
      emptyResult.fraction = -1.0;
      raycastInfo.results.push_back(emptyResult);
      _ecm.CreateComponent(this->groundRayEntity_,
                           gz::sim::components::RaycastData(raycastInfo));
    }
    this->raycastReady_ = true;
    gzmsg << "Ground following enabled for walker model [" << this->modelName_
          << "], ray height=" << this->groundRayHeight_ << " depth=" << this->groundRayDepth_
          << " offset=" << this->groundOffset_ << std::endl;
  }

  // World pose will be queried via gz::sim::worldPose().
  if (!this->velTopic_.empty() &&
      !this->node_.Subscribe(this->velTopic_, &GazeboRosActorCommand::VelCallback, this)) {
    gzerr << "Failed to subscribe to velocity topic: " << this->velTopic_ << std::endl;
  }

  if (!this->pathTopic_.empty() &&
      !this->node_.Subscribe(this->pathTopic_, &GazeboRosActorCommand::PathCallback, this)) {
    gzerr << "Failed to subscribe to path topic: " << this->pathTopic_ << std::endl;
  }

  this->posePublisher_ = this->node_.Advertise<gz::msgs::Pose>(this->poseTopic_);
  if (!this->posePublisher_.Valid()) {
    gzerr << "Failed to advertise walker pose topic: " << this->poseTopic_ << std::endl;
  } else {
    gzmsg << "Publishing walker pose on " << this->poseTopic_ << std::endl;
  }

  this->eventMgr_ = &_eventMgr;
  if (this->animEnabled_) {
    this->renderConnection_ =
        _eventMgr.Connect<gz::sim::events::PreRender>(
            std::bind(&GazeboRosActorCommand::OnPreRender, this));
    this->postRenderConnection_ =
        _eventMgr.Connect<gz::sim::events::PostRender>(
            [this]() { static bool f=true; if(f){gzmsg<<"Walker animation: PostRender fired for ["<<this->modelName_<<"]"<<std::endl; f=false;} });
    _eventMgr.Connect<gz::sim::events::Render>(
        [this]() { static bool f=true; if(f){gzmsg<<"Walker animation: Render event fired for ["<<this->modelName_<<"]"<<std::endl; f=false;} });
  }

  gzmsg << "GazeboRosActorCommand configured for model [" << this->modelName_
        << "] follow_mode=" << this->followMode_
        << " animation=" << (this->animEnabled_ ? "enabled" : "disabled") << std::endl;

  this->lastUpdate_ = std::chrono::steady_clock::duration::zero();
}

void GazeboRosActorCommand::VelCallback(const gz::msgs::Twist &msg) {
  std::lock_guard<std::mutex> lock(this->mutex_);
  gz::math::Vector3d velCmd;
  velCmd.X() = msg.linear().x();
  velCmd.Z() = msg.angular().z();
  this->cmdQueue_.push(velCmd);
}

void GazeboRosActorCommand::PathCallback(const gz::msgs::Pose_V &msg) {
  std::lock_guard<std::mutex> lock(this->mutex_);
  std::vector<gz::math::Vector3d> poses;

  for (int i = 0; i < msg.pose_size(); ++i) {
    const auto& pose = msg.pose(i);
    double x = pose.position().x();
    double y = pose.position().y();

    gz::math::Quaterniond quat(
      pose.orientation().w(),
      pose.orientation().x(),
      pose.orientation().y(),
      pose.orientation().z()
    );
    double yaw = quat.Euler().Z();

    poses.push_back(gz::math::Vector3d(x, y, yaw));
  }

  if (!poses.empty()) {
    this->pathQueue_.push(poses);
    gzmsg << "New path received with " << poses.size() << " waypoints" << std::endl;
  } else {
    gzwarn << "Received empty path" << std::endl;
  }
}

std::optional<gz::math::Pose3d> GazeboRosActorCommand::ResolveWorldPose(
    gz::sim::EntityComponentManager &_ecm) const {
  if (this->modelEntity_ == gz::sim::kNullEntity) return std::nullopt;
  return gz::sim::worldPose(this->modelEntity_, _ecm);
}

void GazeboRosActorCommand::ApplyMotion(
    gz::sim::EntityComponentManager &_ecm,
    const gz::math::Pose3d &_currentPose,
    const gz::math::Pose3d &_newPose,
    double _dt) {
  if (this->modelEntity_ == gz::sim::kNullEntity) return;

  gz::math::Vector3d linVel(0, 0, 0);
  gz::math::Vector3d angVel(0, 0, 0);

  if (_dt > 1e-6) {
    linVel = (_newPose.Pos() - _currentPose.Pos()) / _dt;
    double yawErr = _newPose.Rot().Euler().Z() - _currentPose.Rot().Euler().Z();
    while (yawErr > M_PI) yawErr -= 2.0 * M_PI;
    while (yawErr < -M_PI) yawErr += 2.0 * M_PI;
    angVel.Z(yawErr / _dt);
  }

  gz::sim::Model model(this->modelEntity_);
  const gz::sim::Entity canonical = model.CanonicalLink(_ecm);
  const gz::sim::Entity target = (canonical != gz::sim::kNullEntity) ? canonical : this->modelEntity_;

  auto setComponent = [&_ecm](gz::sim::Entity entity, auto comp) {
    using CompT = decltype(comp);
    auto *existing = _ecm.Component<CompT>(entity);
    if (existing) {
      *existing = comp;
      _ecm.SetChanged(entity, CompT::typeId, gz::sim::ComponentState::OneTimeChange);
    } else {
      _ecm.CreateComponent(entity, comp);
    }
  };

  const gz::math::Vector3d localLin = _currentPose.Rot().Inverse() * linVel;
  const gz::math::Vector3d localAng = _currentPose.Rot().Inverse() * angVel;

  setComponent(target, gz::sim::components::WorldLinearVelocityCmd(linVel));
  setComponent(target, gz::sim::components::WorldAngularVelocityCmd(angVel));
  setComponent(target, gz::sim::components::LinearVelocityCmd(localLin));
  setComponent(target, gz::sim::components::AngularVelocityCmd(localAng));
  // Also set model-level commands for systems that read them.
  setComponent(this->modelEntity_, gz::sim::components::WorldLinearVelocityCmd(linVel));
  setComponent(this->modelEntity_, gz::sim::components::WorldAngularVelocityCmd(angVel));
}

void GazeboRosActorCommand::UpdateGroundFollowing(
    gz::sim::EntityComponentManager &_ecm,
    gz::math::Pose3d &_newPose) {
  if (!this->groundFollow_ || !this->raycastReady_) return;

  auto raycastComp = _ecm.Component<gz::sim::components::RaycastData>(this->groundRayEntity_);
  if (!raycastComp) return;

  auto &raycastData = raycastComp->Data();

  // Read previous raycast result (physics fills it after PreUpdate).
  if (raycastData.results.size() == raycastData.rays.size() && !raycastData.results.empty()) {
    const auto &result = raycastData.results[0];
    if (result.fraction >= 0.0 && result.fraction <= 1.0) {
      const gz::math::Pose3d rayEntityWorldPose = gz::sim::worldPose(this->groundRayEntity_, _ecm);

      // Ray and result are in entity frame.
      // Ignore self-hits: the walker's own collision is near link origin (z ~ -0.8..0.8 in link frame).
      // Real ground is around -0.9 in link frame at rest; allow some slope margin.
      const bool likelySelfHit = result.point.Z() > -0.15;
      if (!likelySelfHit) {
        const auto worldHit = rayEntityWorldPose.Rot() * result.point + rayEntityWorldPose.Pos();
        double targetWorldZ = worldHit.Z() + this->groundOffset_;

        if (this->maxGroundStep_ > 0.0) {
          const double currentZ = _newPose.Pos().Z();
          const double dz = targetWorldZ - currentZ;
          // Limit upward correction more aggressively to suppress one-frame spikes.
          const double upLimit = std::min(this->maxGroundStep_, 0.1);
          const double downLimit = this->maxGroundStep_;
          if (dz > upLimit) targetWorldZ = currentZ + upLimit;
          if (dz < -downLimit) targetWorldZ = currentZ - downLimit;
        }
        _newPose.Pos().Z(targetWorldZ);
      }
    }
  }

  // Keep a downward ray in entity frame for the next physics update.
  // Centered (no XY offset) so yaw rotation doesn't sample different terrain points.
  if (raycastData.rays.empty()) {
    raycastData.rays.push_back({gz::math::Vector3d(0.0, 0, this->groundRayHeight_),
                                gz::math::Vector3d(0.0, 0, -this->groundRayDepth_)});
    gz::sim::components::RaycastResultInfo emptyResult;
    emptyResult.fraction = -1.0;
    raycastData.results.push_back(emptyResult);
  } else {
    raycastData.rays[0].start = gz::math::Vector3d(0.0, 0, this->groundRayHeight_);
    raycastData.rays[0].end = gz::math::Vector3d(0.0, 0, -this->groundRayDepth_);
    if (raycastData.results.empty()) {
      gz::sim::components::RaycastResultInfo emptyResult;
      emptyResult.fraction = -1.0;
      raycastData.results.push_back(emptyResult);
    }
  }
  _ecm.SetChanged(this->groundRayEntity_,
                  gz::sim::components::RaycastData::typeId,
                  gz::sim::ComponentState::OneTimeChange);
}

void GazeboRosActorCommand::PublishPose(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &/*_ecm*/,
    const gz::math::Pose3d &_worldPose) {
  if (!this->posePublisher_.Valid() ||
      _info.simTime - this->lastPosePublish_ < std::chrono::milliseconds(100)) {
    return;
  }

  gz::msgs::Pose message;
  message.mutable_position()->set_x(_worldPose.Pos().X());
  message.mutable_position()->set_y(_worldPose.Pos().Y());
  message.mutable_position()->set_z(_worldPose.Pos().Z());
  message.mutable_orientation()->set_w(_worldPose.Rot().W());
  message.mutable_orientation()->set_x(_worldPose.Rot().X());
  message.mutable_orientation()->set_y(_worldPose.Rot().Y());
  message.mutable_orientation()->set_z(_worldPose.Rot().Z());
  if (!this->posePublisher_.Publish(message)) {
    gzwarn << "Failed to publish walker pose on " << this->poseTopic_ << std::endl;
  }
  this->lastPosePublish_ = _info.simTime;
}

void GazeboRosActorCommand::PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm) {

  GZ_PROFILE("GazeboRosActorCommand::PreUpdate");

  if (_info.paused) return;
  {
    static bool logged = false;
    if (!logged && this->eventMgr_) {
      gzmsg << "Walker animation: PreRender connections=" 
            << this->eventMgr_->ConnectionCount<gz::sim::events::PreRender>()
            << " for [" << this->modelName_ << "]" << std::endl;
      logged = true;
    }
  }

  const auto currentPoseOpt = this->ResolveWorldPose(_ecm);
  if (!currentPoseOpt) return;
  const gz::math::Pose3d currentPose = *currentPoseOpt;
  gz::math::Pose3d newPose = currentPose;
  // Keep the walker upright; physics/collisions can otherwise leave it tilted.
  newPose.Rot() = gz::math::Quaterniond(0, 0, currentPose.Rot().Euler().Z());

  std::chrono::duration<double> dt = _info.simTime - this->lastUpdate_;
  this->lastUpdate_ = _info.simTime;

  double distanceTraveled = 0.0;
  bool snapToFirstWaypoint = false;
  bool poseChanged = false;

  if (this->followMode_ == "path") {
    std::lock_guard<std::mutex> lock(this->mutex_);

    if (!this->pathQueue_.empty()) {
      while (this->pathQueue_.size() > 1) {
        this->pathQueue_.pop();
      }
      this->targetPoses_ = this->pathQueue_.front();
      this->pathQueue_.pop();

      this->idx_ = 0;
      this->pathCompletedLogged_ = false;
      if (!this->targetPoses_.empty()) {
        this->targetPose_ = this->targetPoses_.at(this->idx_);
        if (!this->hasReceivedInitialPath_) {
          this->hasReceivedInitialPath_ = true;
          snapToFirstWaypoint = true;
        }
        gzmsg << "New path loaded for walker [" << this->modelName_ << "] with "
              << this->targetPoses_.size() << " waypoints" << std::endl;
      } else {
        gzmsg << "Empty path received for walker [" << this->modelName_
              << "] - clearing active path" << std::endl;
      }
    }

    auto normalizeAngle = [](double a) {
      while (a > M_PI) a -= 2.0 * M_PI;
      while (a < -M_PI) a += 2.0 * M_PI;
      return a;
    };

    while (!this->targetPoses_.empty() && this->idx_ < static_cast<int>(this->targetPoses_.size())) {
      if (snapToFirstWaypoint) {
        newPose.Pos().X(this->targetPose_.X());
        newPose.Pos().Y(this->targetPose_.Y());
        poseChanged = true;
        break;
      }

      gz::math::Vector2d targetPos2d(this->targetPose_.X(), this->targetPose_.Y());
      gz::math::Vector2d currentPos2d(newPose.Pos().X(), newPose.Pos().Y());
      gz::math::Vector2d diff = targetPos2d - currentPos2d;
      double distance = diff.Length();

      if (distance < this->linTolerance_) {
        if (this->idx_ < static_cast<int>(this->targetPoses_.size()) - 1) {
          this->ChooseNewTarget();
          continue;
        }
        if (!this->pathCompletedLogged_) {
          gzmsg << "Path completed for walker [" << this->modelName_
                << "] - all waypoints reached" << std::endl;
          this->pathCompletedLogged_ = true;
        }
        break;
      }

      const double desiredYaw = std::atan2(diff.Y(), diff.X());
      const double currentYaw = newPose.Rot().Euler().Z();
      const double yawErr = normalizeAngle(desiredYaw - currentYaw);
      const double maxYawStep = this->angVelocity_ * dt.count();

      if (std::abs(yawErr) > this->angTolerance_) {
        const double yawStep = std::copysign(std::min(std::abs(yawErr), maxYawStep), yawErr);
        newPose.Rot() = gz::math::Quaterniond(0, 0, normalizeAngle(currentYaw + yawStep));
        poseChanged = true;
        break;
      }

      newPose.Rot() = gz::math::Quaterniond(0, 0, desiredYaw);
      diff.Normalize();
      const double step = std::min(this->linVelocity_ * dt.count(), distance);
      newPose.Pos().X() += diff.X() * step;
      newPose.Pos().Y() += diff.Y() * step;
      distanceTraveled = step;
      poseChanged = true;
      break;
    }
  } else if (this->followMode_ == "velocity") {
    std::lock_guard<std::mutex> lock(this->mutex_);

    if (!this->cmdQueue_.empty()) {
      while (this->cmdQueue_.size() > 1) {
        this->cmdQueue_.pop();
      }
      gz::math::Vector3d vel = this->cmdQueue_.front();
      this->cmdQueue_.pop();

      const double maxAng = std::abs(this->angVelocity_);
      const double limitedAng = std::clamp(vel.Z(), -maxAng, maxAng);
      this->targetVel_.Pos().X() = vel.X();
      this->targetVel_.Rot() = gz::math::Quaterniond(0, 0, limitedAng);
    }

    const double yaw = newPose.Rot().Euler().Z();
    if (std::abs(this->targetVel_.Pos().X()) > 0.001 ||
        std::abs(this->targetVel_.Rot().Euler().Z()) > 0.001) {
      double dx = this->targetVel_.Pos().X() * std::cos(yaw) * dt.count();
      double dy = this->targetVel_.Pos().X() * std::sin(yaw) * dt.count();

      newPose.Pos().X() += dx;
      newPose.Pos().Y() += dy;

      double newYaw = yaw + this->targetVel_.Rot().Euler().Z() * dt.count();
      newPose.Rot() = gz::math::Quaterniond(0, 0, newYaw);

      distanceTraveled = std::sqrt(dx * dx + dy * dy);
      poseChanged = poseChanged || distanceTraveled > 1e-6 ||
                    std::abs(this->targetVel_.Rot().Euler().Z()) > 1e-6;
    } else {
      this->targetVel_ = gz::math::Pose3d::Zero;
    }
  }

  this->UpdateGroundFollowing(_ecm, newPose);

  // Always keep the actor upright (no roll/pitch), including on slopes/contacts.
  newPose.Rot() = gz::math::Quaterniond(0, 0, newPose.Rot().Euler().Z());

  const double dtSec = dt.count();
  // Use pose commands (not velocity) so the walker cannot tip over on uneven terrain.
  {
    gz::sim::Model model(this->modelEntity_);
    model.SetWorldPoseCmd(_ecm, newPose);
  }
  this->PublishPose(_info, _ecm, newPose);

  {
    std::lock_guard<std::mutex> lock(this->animMutex_);
    this->animSimTime_ = _info.simTime;
    this->animIsMoving_ = poseChanged || distanceTraveled > 1e-6;
  }

  (void)distanceTraveled;
  (void)poseChanged;
  // Note: skeletal animation (AnimationTime/AnimationName) was actor-specific.
  // The DoctorFemaleWalk mesh is kept as a static model visual; see model.sdf.
}

void GazeboRosActorCommand::ChooseNewTarget() {
  this->idx_++;

  if (this->idx_ < static_cast<int>(this->targetPoses_.size())) {
    this->targetPose_ = this->targetPoses_.at(this->idx_);
  }
}

GZ_ADD_PLUGIN(
  gazebo_ros_actor_plugin::GazeboRosActorCommand,
  gz::sim::System,
  GazeboRosActorCommand::ISystemConfigure,
  GazeboRosActorCommand::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  gazebo_ros_actor_plugin::GazeboRosActorCommand,
  "gazebo_ros_actor_plugin::GazeboRosActorCommand")

void GazeboRosActorCommand::OnPreRender()
{
  if (!this->animEnabled_) return;
  static bool first = true;
  if (first) { gzmsg << "Walker animation: OnPreRender fired for [" << this->modelName_ << "]" << std::endl; first = false; }

  std::chrono::steady_clock::duration simTime;
  bool moving = false;
  double speedFactor = 1.0;
  std::string desiredAnim;
  std::string modelName;
  {
    std::lock_guard<std::mutex> lock(this->animMutex_);
    simTime = this->animSimTime_;
    moving = this->animIsMoving_;
    speedFactor = this->animSpeedFactor_;
    desiredAnim = this->animName_;
  }
  modelName = this->modelName_;

  if (simTime.count() == 0) {
    static bool warned = false;
    if (!warned) { gzmsg << "Walker animation: waiting for sim time [" << this->modelName_ << "]" << std::endl; warned = true; }
    return;
  }

  // Resolve render mesh lazily.
  if (!this->animMesh_)
  {
    for (const auto &engineName : gz::rendering::loadedEngines())
    {
      auto *engine = gz::rendering::engine(engineName);
      if (!engine) continue;
      for (unsigned int si = 0; si < engine->SceneCount(); ++si)
      {
        auto scene = engine->SceneByIndex(si);
        if (!scene || !scene->IsInitialized()) continue;
        auto vis = scene->VisualByName(modelName);
        if (!vis)
        {
          // Try a more specific path.
          vis = scene->VisualByName(modelName + "::visual_link::human_visual");
        }
        if (!vis) continue;

        std::function<gz::rendering::MeshPtr(gz::rendering::NodePtr)> findMesh;
        findMesh = [&](gz::rendering::NodePtr node) -> gz::rendering::MeshPtr {
          if (!node) return nullptr;
          auto mesh = std::dynamic_pointer_cast<gz::rendering::Mesh>(node);
          if (mesh && mesh->HasSkeleton()) return mesh;
          for (unsigned int i = 0; i < node->ChildCount(); ++i)
          {
            auto child = node->ChildByIndex(i);
            auto found = findMesh(child);
            if (found) return found;
          }
          return nullptr;
        };

        auto mesh = findMesh(vis);
        if (mesh)
        {
          this->animMesh_ = mesh;
          this->animTriedResolve_ = false;
          this->animResolvedName_.clear();
          gzmsg << "Walker animation: found skeletal mesh for model ["
                << modelName << "] in scene [" << scene->Name() << "]" << std::endl;
          break;
        }
      }
      if (this->animMesh_) break;
    }
  }

  if (!this->animMesh_) return;

  // If mesh lost its scene/validity, reset and retry next frame.
  // HasSkeleton() is cheap; also guard with try/catch not available, so check scene.
  if (!this->animMesh_->HasSkeleton())
  {
    this->animMesh_.reset();
    this->animResolvedName_.clear();
    this->animTriedResolve_ = false;
    this->animHasLastSimTime_ = false;
    return;
  }

  if (this->animResolvedName_.empty() && !this->animTriedResolve_)
  {
    this->animTriedResolve_ = true;
    // Try desired name first.
    std::vector<std::string> candidates;
    if (!desiredAnim.empty()) candidates.push_back(desiredAnim);
    candidates.push_back("walk");
    candidates.push_back("Walking");
    candidates.push_back("animation");
    // Try to discover from common mesh.
    try
    {
      auto &mm = *gz::common::MeshManager::Instance();
      const std::string meshName = this->animMesh_->Descriptor().meshName;
      auto *commonMesh = mm.Load(meshName);
      if (commonMesh && commonMesh->HasSkeleton() && commonMesh->MeshSkeleton())
      {
        auto skel = commonMesh->MeshSkeleton();
        if (skel)
        {
          for (unsigned int i = 0; i < skel->AnimationCount(); ++i)
        {
          auto *anim = skel->Animation(i);
          if (anim && !anim->Name().empty())
            candidates.push_back(anim->Name());
        }
      }
    }
    }
    catch (...)
    {
      // ignore; fall back to candidate names
    }

    // De-dup while preserving order.
    std::vector<std::string> uniq;
    for (const auto &c : candidates)
    {
      if (c.empty()) continue;
      if (std::find(uniq.begin(), uniq.end(), c) == uniq.end()) uniq.push_back(c);
    }

    for (const auto &name : uniq)
    {
      this->animMesh_->SetSkeletonAnimationEnabled(name, true, true, 1.0f);
      if (this->animMesh_->SkeletonAnimationEnabled(name))
      {
        this->animResolvedName_ = name;
        gzmsg << "Walker animation: enabled skeleton animation [" << name
              << "] for model [" << modelName << "]" << std::endl;
        // Disable others we might have enabled.
        for (const auto &other : uniq)
        {
          if (other != name)
            this->animMesh_->SetSkeletonAnimationEnabled(other, false, true, 0.0f);
        }
        break;
      }
    }

    if (this->animResolvedName_.empty())
    {
      gzwarn << "Walker animation: no skeleton animation could be enabled for model ["
             << modelName << "]" << std::endl;
    }
  }

  if (this->animResolvedName_.empty()) return;

  // Advance animation time only while moving (and when sim time advances).
  if (!this->animHasLastSimTime_)
  {
    this->animLastSimTime_ = simTime;
    this->animHasLastSimTime_ = true;
  }

  auto dt = simTime - this->animLastSimTime_;
  this->animLastSimTime_ = simTime;
  if (moving && dt.count() > 0)
  {
    const double factor = std::max(0.0, speedFactor);
    auto scaled = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(std::chrono::duration<double>(dt).count() * factor));
    this->animAccumTime_ += scaled;
  }

  this->animMesh_->UpdateSkeletonAnimation(this->animAccumTime_);
}
