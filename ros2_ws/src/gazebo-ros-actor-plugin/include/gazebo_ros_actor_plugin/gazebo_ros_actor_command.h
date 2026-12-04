#pragma once

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include <gz/common/Event.hh>
#include <gz/common/Profiler.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/PoseCmd.hh>
#include <gz/sim/components/RaycastData.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/rendering/RenderTypes.hh>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>

#include <sdf/Element.hh>

namespace gazebo_ros_actor_plugin {

class GazeboRosActorCommand :
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
 public:
   GazeboRosActorCommand();
   void Configure(const gz::sim::Entity &_entity,
                  const std::shared_ptr<const sdf::Element> &_sdf,
                  gz::sim::EntityComponentManager &_ecm,
                  gz::sim::EventManager &_eventMgr) override;
   void PreUpdate(const gz::sim::UpdateInfo &_info,
                  gz::sim::EntityComponentManager &_ecm) override;

 private:
   void VelCallback(const gz::msgs::Twist &msg);
   void PathCallback(const gz::msgs::Pose_V &msg);
   void PublishPose(const gz::sim::UpdateInfo &_info,
                    gz::sim::EntityComponentManager &_ecm,
                    const gz::math::Pose3d &_worldPose);
   void ChooseNewTarget();
   void UpdateGroundFollowing(gz::sim::EntityComponentManager &_ecm,
                              gz::math::Pose3d &_newPose);
   std::optional<gz::math::Pose3d> ResolveWorldPose(gz::sim::EntityComponentManager &_ecm) const;
   void ApplyMotion(gz::sim::EntityComponentManager &_ecm,
                    const gz::math::Pose3d &_currentPose,
                    const gz::math::Pose3d &_newPose,
                    double _dt);
   void OnPreRender();

   gz::transport::Node node_;
   gz::transport::Node::Publisher posePublisher_;
   std::string poseTopic_;
   std::string velTopic_;
   std::string pathTopic_;
   gz::sim::Entity modelEntity_;
   std::string modelName_;
   std::string groundRayEntityName_;
   gz::sim::Entity groundRayEntity_;
   gz::sim::Entity driveEntity_;
   double animationFactor_; // kept for config compatibility (no-op for model visuals)
   std::chrono::steady_clock::duration lastUpdate_;
   std::chrono::steady_clock::duration lastPosePublish_;
   std::string followMode_;
   gz::math::Pose3d targetVel_;
   double linVelocity_;
   double angVelocity_;
   gz::math::Vector3d targetPose_;
   std::vector<gz::math::Vector3d> targetPoses_;
   int idx_;
   double linTolerance_;
   double angTolerance_;
   double defaultRotation_;
   std::queue<gz::math::Vector3d> cmdQueue_;
   std::queue<std::vector<gz::math::Vector3d>> pathQueue_;
   std::mutex mutex_;
   bool pathCompletedLogged_;
   bool hasReceivedInitialPath_;

   bool groundFollow_;
   double groundRayHeight_;
   double groundRayDepth_;
   double groundOffset_;
   double maxGroundStep_;
   gz::sim::Entity worldEntity_;
   bool raycastReady_;

   // Skeletal animation (render-thread)
   gz::common::ConnectionPtr renderConnection_;
   gz::common::ConnectionPtr postRenderConnection_;
   gz::sim::EventManager *eventMgr_{nullptr};
   std::mutex animMutex_;
   std::chrono::steady_clock::duration animSimTime_{std::chrono::steady_clock::duration::zero()};
   bool animIsMoving_{false};
   double animSpeedFactor_{1.0};
   std::string animName_{"walk"};
   bool animEnabled_{true};
   gz::rendering::MeshPtr animMesh_;
   std::string animResolvedName_;
   bool animTriedResolve_{false};
   std::chrono::steady_clock::duration animAccumTime_{std::chrono::steady_clock::duration::zero()};
   std::chrono::steady_clock::duration animLastSimTime_{std::chrono::steady_clock::duration::zero()};
   bool animHasLastSimTime_{false};
};

} // namespace gazebo_ros_actor_plugin
