// Gazebo 11 compatibility replacement for the frozen Ground planar drive.
//
// Navigation semantics and topics are intentionally identical to Ground
// 72bea5b.  The sole compatibility change is that the AUBO/AG95/D435 subtree
// remains kinematic during navigation, then is released to ros_control only
// after the stopped base has first been fixed to the Gazebo world.

#include <cmath>
#include <mutex>
#include <unordered_set>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <tf/transform_broadcaster.h>

namespace gazebo {
class BunkerPlanarDrive : public ModelPlugin {
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    world_ = model_->GetWorld();
    namespace_ = sdf->Get<std::string>("robotNamespace", "/").first;
    cmd_topic_ = sdf->Get<std::string>("commandTopic", "/cmd_vel").first;
    odom_topic_ = sdf->Get<std::string>("odometryTopic", "/odom").first;
    odom_frame_ = sdf->Get<std::string>("odometryFrame", "odom").first;
    base_frame_ = sdf->Get<std::string>("robotBaseFrame", "base_link").first;
    rate_ = sdf->Get<double>("odometryRate", 50.0).first;
    node_.reset(new ros::NodeHandle(namespace_));
    cmd_sub_ = node_->subscribe(cmd_topic_, 1, &BunkerPlanarDrive::Command, this);
    handoff_sub_ = node_->subscribe(
        "/m2/mobile_manipulation/command", 1,
        &BunkerPlanarDrive::HandoffCommand, this);
    status_pub_ = node_->advertise<std_msgs::String>(
        "/m2/mobile_manipulation/status", 1, true);
    pub_ = node_->advertise<nav_msgs::Odometry>(odom_topic_, 1);
    last_update_ = world_->SimTime();
    last_publish_ = last_update_;

    // Gazebo 11's URDF fixed-joint reduction lumps aubo_mount_link and
    // aubo_i5_base_link into base_link.  shoulder_link is therefore the
    // first surviving link of the manipulator subtree in the spawned model.
    const physics::LinkPtr arm_root = model_->GetLink("shoulder_link");
    base_link_ = model_->GetLink(base_frame_);
    if (!arm_root || !base_link_) {
      gzerr << "BUNKER mobile-manipulation compatibility plugin cannot find "
            << "the post-lumping shoulder_link or base link\n";
      return;
    }
    std::unordered_set<std::string> manipulator_names;
    std::vector<physics::LinkPtr> pending{arm_root};
    while (!pending.empty()) {
      const physics::LinkPtr link = pending.back();
      pending.pop_back();
      if (!link || !manipulator_names.insert(link->GetName()).second) {
        continue;
      }
      manipulator_links_.push_back(link);
      for (const auto& child : link->GetChildJointsLinks()) {
        pending.push_back(child);
      }
    }

    for (const auto& link : model_->GetLinks()) {
      const bool manipulator =
          manipulator_names.count(link->GetName()) != 0u;
      link->SetKinematic(true);
      link->SetGravityMode(false);
      link->SetLinearVel(ignition::math::Vector3d::Zero);
      link->SetAngularVel(ignition::math::Vector3d::Zero);
      for (const auto& collision : link->GetCollisions()) {
        collision->SetCollideBits(0u);
      }
    }
    ROS_INFO_STREAM("BUNKER mobile-manipulation compatibility: "
                    << manipulator_links_.size()
                    << " AUBO/AG95/D435 links held for anchored release");
    PublishStatus("INITIAL_HOLD");
    connection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&BunkerPlanarDrive::Update, this));
  }

 private:
  void Command(const geometry_msgs::TwistConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    command_ = *message;
    last_command_wall_ = ros::WallTime::now();
  }

  void HandoffCommand(const std_msgs::StringConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (message->data == "RELEASE") {
      release_requested_ = true;
    } else if (message->data == "ENABLE_GRAVITY") {
      gravity_requested_ = true;
    }
  }

  void PublishStatus(const std::string& state) {
    std_msgs::String message;
    message.data = state;
    status_pub_.publish(message);
  }

  void ReleaseAnchoredManipulator() {
    model_->SetWorldPose(pose_);
    model_->SetLinearVel(ignition::math::Vector3d::Zero);
    model_->SetAngularVel(ignition::math::Vector3d::Zero);
    world_anchor_ = model_->CreateJoint(
        "m2_world_anchor", "fixed", physics::LinkPtr(), base_link_);
    if (!world_anchor_) {
      gzerr << "BUNKER compatibility failed to create world anchor\n";
      release_failed_ = true;
      PublishStatus("FAILED");
      return;
    }
    world_anchor_->Init();
    base_link_->SetKinematic(false);
    base_link_->SetGravityMode(false);
    base_link_->SetLinearVel(ignition::math::Vector3d::Zero);
    base_link_->SetAngularVel(ignition::math::Vector3d::Zero);
    for (const auto& link : manipulator_links_) {
      link->SetKinematic(false);
      // Controllers are deliberately reloaded while gravity remains off.
      // This prevents a free-fall interval and clears the stale controller
      // state accumulated while these joints were kinematic during navigation.
      link->SetGravityMode(false);
      link->SetLinearVel(ignition::math::Vector3d::Zero);
      link->SetAngularVel(ignition::math::Vector3d::Zero);
      for (const auto& collision : link->GetCollisions()) {
        collision->SetCollideBits(0xffffu);
      }
    }
    manipulator_released_ = true;
    PublishStatus("ANCHORED_RELEASED");
    ROS_INFO("BUNKER compatibility: world anchor active; manipulator released without gravity");
  }

  void ActivateManipulatorGravity() {
    for (const auto& link : manipulator_links_) {
      link->SetLinearVel(ignition::math::Vector3d::Zero);
      link->SetAngularVel(ignition::math::Vector3d::Zero);
      link->SetGravityMode(true);
    }
    manipulator_active_ = true;
    PublishStatus("ACTIVE_READY");
    ROS_INFO("BUNKER compatibility: reloaded controllers active; gravity enabled");
  }

  void Update() {
    const common::Time now = world_->SimTime();
    if (!initialized_) {
      pose_ = model_->WorldPose();
      yaw_ = pose_.Rot().Yaw();
      initialized_ = true;
      last_update_ = now;
    }
    const double dt = (now - last_update_).Double();
    last_update_ = now;
    geometry_msgs::Twist command;
    ros::WallTime last_command_wall;
    bool release_requested = false;
    bool gravity_requested = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      command = command_;
      last_command_wall = last_command_wall_;
      release_requested = release_requested_;
      gravity_requested = gravity_requested_;
    }
    if (release_requested && !manipulator_released_ && !release_failed_) {
      ReleaseAnchoredManipulator();
    }
    if (gravity_requested && manipulator_released_ &&
        !manipulator_active_ && !release_failed_) {
      ActivateManipulatorGravity();
    }
    if ((ros::WallTime::now() - last_command_wall).toSec() > 0.5) {
      command = geometry_msgs::Twist();
    }
    if (manipulator_released_ || release_failed_) {
      command = geometry_msgs::Twist();
    }
    if (dt > 0.0 && dt < 0.5) {
      pose_.Pos().X() += (command.linear.x * std::cos(yaw_) -
                          command.linear.y * std::sin(yaw_)) * dt;
      pose_.Pos().Y() += (command.linear.x * std::sin(yaw_) +
                          command.linear.y * std::cos(yaw_)) * dt;
      yaw_ += command.angular.z * dt;
      pose_.Rot() = ignition::math::Quaterniond(0.0, 0.0, yaw_);
      const bool moving = std::abs(command.linear.x) > 1e-9 ||
                          std::abs(command.linear.y) > 1e-9 ||
                          std::abs(command.angular.z) > 1e-9;
      if (!manipulator_released_ || moving) {
        model_->SetWorldPose(pose_);
        model_->SetLinearVel(ignition::math::Vector3d::Zero);
        model_->SetAngularVel(ignition::math::Vector3d::Zero);
      }
    }
    if ((now - last_publish_).Double() >= 1.0 / rate_) {
      last_publish_ = now;
      const ros::Time stamp = ros::Time::now();
      geometry_msgs::Quaternion quaternion;
      quaternion.x = pose_.Rot().X();
      quaternion.y = pose_.Rot().Y();
      quaternion.z = pose_.Rot().Z();
      quaternion.w = pose_.Rot().W();
      nav_msgs::Odometry odom;
      odom.header.stamp = stamp;
      odom.header.frame_id = odom_frame_;
      odom.child_frame_id = base_frame_;
      odom.pose.pose.position.x = pose_.Pos().X();
      odom.pose.pose.position.y = pose_.Pos().Y();
      odom.pose.pose.position.z = pose_.Pos().Z();
      odom.pose.pose.orientation = quaternion;
      odom.twist.twist = command;
      pub_.publish(odom);
      geometry_msgs::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = base_frame_;
      transform.transform.translation.x = pose_.Pos().X();
      transform.transform.translation.y = pose_.Pos().Y();
      transform.transform.translation.z = pose_.Pos().Z();
      transform.transform.rotation = quaternion;
      broadcaster_.sendTransform(transform);
    }
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  ignition::math::Pose3d pose_;
  double yaw_{0.0};
  double rate_{50.0};
  bool initialized_{false};
  bool release_requested_{false};
  bool gravity_requested_{false};
  bool manipulator_released_{false};
  bool manipulator_active_{false};
  bool release_failed_{false};
  common::Time last_update_;
  common::Time last_publish_;
  geometry_msgs::Twist command_;
  ros::WallTime last_command_wall_{ros::WallTime::now()};
  std::mutex mutex_;
  std::unique_ptr<ros::NodeHandle> node_;
  physics::LinkPtr base_link_;
  physics::JointPtr world_anchor_;
  std::vector<physics::LinkPtr> manipulator_links_;
  ros::Subscriber cmd_sub_;
  ros::Subscriber handoff_sub_;
  ros::Publisher status_pub_;
  ros::Publisher pub_;
  tf::TransformBroadcaster broadcaster_;
  event::ConnectionPtr connection_;
  std::string namespace_;
  std::string cmd_topic_;
  std::string odom_topic_;
  std::string odom_frame_;
  std::string base_frame_;
};
GZ_REGISTER_MODEL_PLUGIN(BunkerPlanarDrive)
}  // namespace gazebo
