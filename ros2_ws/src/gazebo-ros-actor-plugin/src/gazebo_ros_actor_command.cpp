#include <gazebo_ros_actor_plugin/gazebo_ros_actor_command.h>

#include <gz/sim/components/Model.hh>
#include <gz/sim/components/ParentEntity.hh>

using namespace gazebo_ros_actor_plugin;

GazeboRosActorCommand::GazeboRosActorCommand()
  : modelEntity_(gz::sim::kNullEntity),
    groundRayEntity_(gz::sim::kNullEntity),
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
    maxGroundStep_(0.0),
    worldEntity_(gz::sim::kNullEntity),
    raycastReady_(false) {
}

void GazeboRosActorCommand::Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &/*_eventMgr*/) {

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

  if (this->groundFollow_) {
    this->groundRayEntity_ = this->modelEntity_;
    if (!this->groundRayEntityName_.empty()) {
      auto named = model.LinkByName(_ecm, this->groundRayEntityName_);
      if (named != gz::sim::kNullEntity) this->groundRayEntity_ = named;
    } else {
      auto collisionLink = model.LinkByName(_ecm, "collision_link");
      if (collisionLink != gz::sim::kNullEntity) this->groundRayEntity_ = collisionLink;
    }

    auto raycastComp = _ecm.Component<gz::sim::components::RaycastData>(this->groundRayEntity_);
    if (nullptr == raycastComp) {
      gz::sim::components::RaycastDataInfo raycastInfo;
      raycastInfo.rays.push_back({gz::math::Vector3d(0, 0, this->groundRayHeight_),
                                  gz::math::Vector3d(0, 0, -this->groundRayDepth_)});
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

  gzmsg << "GazeboRosActorCommand configured for model [" << this->modelName_
        << "] follow_mode=" << this->followMode_ << std::endl;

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

void GazeboRosActorCommand::ApplyWorldPose(
    gz::sim::EntityComponentManager &_ecm,
    const gz::math::Pose3d &_pose) {
  gz::sim::Model model(this->modelEntity_);
  model.SetWorldPoseCmd(_ecm, _pose);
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
      const auto worldHit = rayEntityWorldPose.Rot() * result.point + rayEntityWorldPose.Pos();
      double targetWorldZ = worldHit.Z() + this->groundOffset_;

      if (this->maxGroundStep_ > 0.0) {
        const double currentZ = _newPose.Pos().Z();
        const double dz = targetWorldZ - currentZ;
        if (dz > this->maxGroundStep_) targetWorldZ = currentZ + this->maxGroundStep_;
        if (dz < -this->maxGroundStep_) targetWorldZ = currentZ - this->maxGroundStep_;
      }
      _newPose.Pos().Z(targetWorldZ);
    }
  }

  // Keep a downward ray in entity frame for the next physics update.
  if (raycastData.rays.empty()) {
    raycastData.rays.push_back({gz::math::Vector3d(0, 0, this->groundRayHeight_),
                                gz::math::Vector3d(0, 0, -this->groundRayDepth_)});
    gz::sim::components::RaycastResultInfo emptyResult;
    emptyResult.fraction = -1.0;
    raycastData.results.push_back(emptyResult);
  } else {
    raycastData.rays[0].start = gz::math::Vector3d(0, 0, this->groundRayHeight_);
    raycastData.rays[0].end = gz::math::Vector3d(0, 0, -this->groundRayDepth_);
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

  const auto currentPoseOpt = this->ResolveWorldPose(_ecm);
  if (!currentPoseOpt) return;
  gz::math::Pose3d newPose = *currentPoseOpt;

  std::chrono::duration<double> dt = _info.simTime - this->lastUpdate_;
  this->lastUpdate_ = _info.simTime;

  double distanceTraveled = 0.0;
  bool snapToFirstWaypoint = false;
  bool poseChanged = false;

  if (this->followMode_ == "path") {
    std::lock_guard<std::mutex> lock(this->mutex_);

    if (!this->pathQueue_.empty()) {
      this->targetPoses_ = this->pathQueue_.front();
      this->pathQueue_.pop();

      this->idx_ = 0;
      if (!this->targetPoses_.empty()) {
        this->targetPose_ = this->targetPoses_.at(this->idx_);
        this->pathCompletedLogged_ = false;
        if (!this->hasReceivedInitialPath_) {
          this->hasReceivedInitialPath_ = true;
          snapToFirstWaypoint = true;
        }
        gzmsg << "New path loaded for walker [" << this->modelName_ << "] with "
              << this->targetPoses_.size() << " waypoints" << std::endl;
      }
    }

    if (!this->targetPoses_.empty() && this->idx_ < static_cast<int>(this->targetPoses_.size())) {
      if (snapToFirstWaypoint) {
        newPose.Pos().X(this->targetPose_.X());
        newPose.Pos().Y(this->targetPose_.Y());
        poseChanged = true;
      } else {
        gz::math::Vector2d targetPos2d(this->targetPose_.X(), this->targetPose_.Y());
        gz::math::Vector2d currentPos2d(newPose.Pos().X(), newPose.Pos().Y());
        gz::math::Vector2d pos = targetPos2d - currentPos2d;
        double distance = pos.Length();

        if (distance < this->linTolerance_) {
          if (this->idx_ < static_cast<int>(this->targetPoses_.size()) - 1) {
            this->ChooseNewTarget();
            pos.X() = this->targetPose_.X() - newPose.Pos().X();
            pos.Y() = this->targetPose_.Y() - newPose.Pos().Y();
          } else {
            if (!this->pathCompletedLogged_) {
              gzmsg << "Path completed for walker [" << this->modelName_
                    << "] - all waypoints reached" << std::endl;
              this->pathCompletedLogged_ = true;
            }
            pos.Set(0, 0);
          }
        }

        if (pos.Length() != 0) {
          pos = pos / pos.Length();
          const double targetYaw = std::atan2(pos.Y(), pos.X());
          newPose.Rot() = gz::math::Quaterniond(0, 0, targetYaw);
          const double step = this->linVelocity_ * dt.count();
          newPose.Pos().X() += pos.X() * step;
          newPose.Pos().Y() += pos.Y() * step;
          distanceTraveled = step;
          poseChanged = true;
        }
      }
    }
  } else if (this->followMode_ == "velocity") {
    std::lock_guard<std::mutex> lock(this->mutex_);

    if (!this->cmdQueue_.empty()) {
      gz::math::Vector3d vel = this->cmdQueue_.front();
      this->cmdQueue_.pop();

      this->targetVel_.Pos().X() = vel.X();
      this->targetVel_.Rot() = gz::math::Quaterniond(0, 0, vel.Z());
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

  // Always apply pose and publish. This ensures collision geometry follows the
  // model at simulation frequency in all modes/states.
  this->ApplyWorldPose(_ecm, newPose);
  this->PublishPose(_info, _ecm, newPose);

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
