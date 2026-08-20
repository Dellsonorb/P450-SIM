// Gazebo 11 compatibility plant for the frozen Ground mobile-manipulation API.
//
// The BUNKER planar command/odometry contract remains the same as the frozen
// Ground plugin.  Unlike the earlier compatibility implementation, this
// plugin never changes an AUBO or AG95 link between kinematic and dynamic,
// never changes gravity, and never masks collisions.  The complete robot is
// physical from spawn onward.  A fixed startup parking anchor prevents the
// manipulator's reaction forces from moving the uncommanded BUNKER while the
// aerial stages run.  The first non-zero navigation command releases that
// anchor.  At the stopped navigation/manipulation boundary only the BUNKER
// base is fixed again; joint controllers keep running and every subsequent
// AUBO motion is MoveIt/FollowJointTrajectory.

#include <cmath>
#include <mutex>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <tf/transform_broadcaster.h>

namespace gazebo {
class PhysicalPlanarHandoff : public ModelPlugin {
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    world_ = model_->GetWorld();
    namespace_ = sdf->Get<std::string>("robotNamespace", "/").first;
    cmd_topic_ = sdf->Get<std::string>("commandTopic", "/cmd_vel").first;
    odom_topic_ = sdf->Get<std::string>("odometryTopic", "/odom").first;
    odom_frame_ = sdf->Get<std::string>("odometryFrame", "odom").first;
    base_frame_ = sdf->Get<std::string>("robotBaseFrame", "base_link").first;
    handoff_command_topic_ = sdf->Get<std::string>(
        "handoffCommandTopic",
        "/ground_pick/mobile_manipulation/command").first;
    handoff_status_topic_ = sdf->Get<std::string>(
        "handoffStatusTopic",
        "/ground_pick/mobile_manipulation/status").first;
    rate_ = sdf->Get<double>("odometryRate", 50.0).first;
    stop_settle_time_ = sdf->Get<double>("handoffStopSettleTime", 0.5).first;
    base_linear_stop_threshold_ = sdf->Get<double>(
        "handoffLinearStopThreshold", 0.01).first;
    base_angular_stop_threshold_ = sdf->Get<double>(
        "handoffAngularStopThreshold", 0.02).first;
    planar_friction_ = sdf->Get<double>("planarFriction", 0.0).first;

    base_link_ = model_->GetLink(base_frame_);
    if (!base_link_ || rate_ <= 0.0 || stop_settle_time_ <= 0.0 ||
        base_linear_stop_threshold_ <= 0.0 ||
        base_angular_stop_threshold_ <= 0.0 ||
        !std::isfinite(planar_friction_) || planar_friction_ < 0.0) {
      gzerr << "PhysicalPlanarHandoff has invalid base or parameters\n";
      failed_ = true;
      return;
    }
    if (!ConfigurePlanarBaseFriction()) {
      gzerr << "PhysicalPlanarHandoff could not configure BUNKER contact "
            << "friction\n";
      failed_ = true;
      return;
    }

    node_.reset(new ros::NodeHandle(namespace_));
    cmd_sub_ = node_->subscribe(
        cmd_topic_, 1, &PhysicalPlanarHandoff::Command, this);
    handoff_sub_ = node_->subscribe(
        handoff_command_topic_, 1,
        &PhysicalPlanarHandoff::HandoffCommand, this);
    status_pub_ = node_->advertise<std_msgs::String>(
        handoff_status_topic_, 1, true);
    odom_pub_ = node_->advertise<nav_msgs::Odometry>(odom_topic_, 1);
    last_update_ = world_->SimTime();
    last_publish_ = last_update_;
    last_motion_ = last_update_;
    AnchorStartupBase();
    ROS_INFO("[PHYSICAL_PLANAR_HANDOFF] all BUNKER/AUBO/AG95 links remain "
             "physical; startup parking and navigation handoff change only "
             "the base anchor");
    connection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&PhysicalPlanarHandoff::Update, this));
  }

 private:
  bool ConfigurePlanarBaseFriction() {
    std::size_t collision_count = 0;
    for (const physics::LinkPtr& link : model_->GetLinks()) {
      const std::string name = link->GetName();
      if (name != base_frame_ && name.rfind("wheel", 0) != 0) continue;
      for (const physics::CollisionPtr& collision : link->GetCollisions()) {
        const physics::SurfaceParamsPtr surface = collision->GetSurface();
        const physics::FrictionPyramidPtr friction =
            surface ? surface->FrictionPyramid() : nullptr;
        if (!friction) return false;
        friction->SetMuPrimary(planar_friction_);
        friction->SetMuSecondary(planar_friction_);
        ++collision_count;
      }
    }
    ROS_INFO("[PHYSICAL_PLANAR_HANDOFF] configured %zu BUNKER base/wheel "
             "collisions with planar friction %.6f; normal collision and "
             "all AUBO/AG95 surfaces remain active",
             collision_count, planar_friction_);
    return collision_count > 0;
  }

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
      activate_requested_ = true;
    } else {
      invalid_command_requested_ = true;
    }
  }

  void PublishStatus(const std::string& state) {
    std_msgs::String message;
    message.data = state;
    status_pub_.publish(message);
  }

  bool BaseStopped(const common::Time& now,
                   const geometry_msgs::Twist& command) const {
    const bool command_zero =
        std::abs(command.linear.x) <= 1e-9 &&
        std::abs(command.linear.y) <= 1e-9 &&
        std::abs(command.angular.z) <= 1e-9;
    return command_zero &&
        (now - last_motion_).Double() >= stop_settle_time_ &&
        base_link_->WorldLinearVel().Length() <= base_linear_stop_threshold_ &&
        base_link_->WorldAngularVel().Length() <= base_angular_stop_threshold_;
  }

  void ZeroBaseVelocity() {
    const ignition::math::Vector3d zero = ignition::math::Vector3d::Zero;
    base_link_->SetWorldTwist(zero, zero, true);
  }

  void CommandPhysicalBase(const geometry_msgs::Twist& command) {
    // Apply one coherent planar rigid-body twist to the base and its child
    // links.  Setting base-link velocity alone lets ODE constraints inject a
    // large lateral slip into this articulated model; propagating the same
    // world twist is Gazebo's standard velocity-actuated planar contract.
    // No pose or joint position is written, and ros_control continues to own
    // every AUBO/AG95 relative joint trajectory.
    pose_ = model_->WorldPose();
    yaw_ = pose_.Rot().Yaw();
    const ignition::math::Vector3d world_velocity(
        command.linear.x * std::cos(yaw_) -
            command.linear.y * std::sin(yaw_),
        command.linear.x * std::sin(yaw_) +
            command.linear.y * std::cos(yaw_),
        0.0);
    const ignition::math::Vector3d world_angular_velocity(
        0.0, 0.0, command.angular.z);
    base_link_->SetWorldTwist(world_velocity, world_angular_velocity, true);
  }

  void AnchorStartupBase() {
    ZeroBaseVelocity();
    world_anchor_ = model_->CreateJoint(
        "baseline_startup_parking_anchor", "fixed",
        physics::LinkPtr(), base_link_);
    if (!world_anchor_) {
      failed_ = true;
      PublishStatus("FAILED");
      gzerr << "PhysicalPlanarHandoff failed to apply startup parking anchor\n";
      return;
    }
    world_anchor_->Init();
    startup_anchored_ = true;
    PublishStatus("STARTUP_ANCHORED");
  }

  void ReleaseStartupAnchor() {
    if (!startup_anchored_ || !world_anchor_) return;
    world_anchor_->Detach();
    model_->RemoveJoint("baseline_startup_parking_anchor");
    world_anchor_.reset();
    startup_anchored_ = false;
    navigation_active_ = true;
    pose_ = model_->WorldPose();
    yaw_ = pose_.Rot().Yaw();
    PublishStatus("NAVIGATION_ACTIVE");
    ROS_INFO("[PHYSICAL_PLANAR_HANDOFF] navigation command released startup "
             "parking anchor; manipulator physics remained unchanged");
  }

  void AnchorStoppedBase() {
    ZeroBaseVelocity();
    world_anchor_ = model_->CreateJoint(
        "baseline_world_anchor", "fixed", physics::LinkPtr(), base_link_);
    if (!world_anchor_) {
      failed_ = true;
      PublishStatus("FAILED");
      gzerr << "PhysicalPlanarHandoff failed to anchor stopped BUNKER base\n";
      return;
    }
    world_anchor_->Init();
    anchored_ = true;
    PublishStatus("ANCHORED_RELEASED");
    ROS_INFO("[PHYSICAL_PLANAR_HANDOFF] stopped BUNKER base anchored; "
             "manipulator physics and running controllers were unchanged");
  }

  void ActivatePhysicalManipulator() {
    // Gravity, collisions, and joint dynamics were already active from spawn.
    // This status preserves the frozen Ground lifecycle API and confirms that
    // no compatibility transition remains before observation motion.
    active_ = true;
    PublishStatus("ACTIVE_READY");
    ROS_INFO("[PHYSICAL_PLANAR_HANDOFF] ACTIVE_READY; gravity/collisions were "
             "continuous and no joint/model configuration was written");
  }

  void Update() {
    const common::Time now = world_->SimTime();
    if (!initialized_) {
      pose_ = model_->WorldPose();
      yaw_ = pose_.Rot().Yaw();
      initialized_ = true;
      last_update_ = now;
      last_motion_ = now;
    }
    last_update_ = now;

    // Capture the velocity produced by the previous physics step before this
    // update applies the next command.  DWA must receive plant feedback, not a
    // copy of its own command, especially when contact/friction prevents the
    // articulated mobile manipulator from tracking that command exactly.
    const ignition::math::Vector3d measured_linear =
        base_link_->WorldLinearVel();
    const ignition::math::Vector3d measured_angular =
        base_link_->WorldAngularVel();

    geometry_msgs::Twist command;
    ros::WallTime last_command_wall;
    bool release_requested = false;
    bool activate_requested = false;
    bool invalid_command_requested = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      command = command_;
      last_command_wall = last_command_wall_;
      release_requested = release_requested_;
      activate_requested = activate_requested_;
      invalid_command_requested = invalid_command_requested_;
      invalid_command_requested_ = false;
    }
    if (invalid_command_requested) failed_ = true;
    if ((ros::WallTime::now() - last_command_wall).toSec() > 0.5) {
      command = geometry_msgs::Twist();
    }
    if (anchored_ || failed_) {
      command = geometry_msgs::Twist();
    }

    const bool moving =
        std::abs(command.linear.x) > 1e-9 ||
        std::abs(command.linear.y) > 1e-9 ||
        std::abs(command.angular.z) > 1e-9;
    if (moving && startup_anchored_ && !failed_) {
      ReleaseStartupAnchor();
    }
    if (moving && navigation_active_ && !failed_) {
      CommandPhysicalBase(command);
      last_motion_ = now;
    } else if (navigation_active_ && !anchored_ && !failed_) {
      // A zero cmd_vel is a physical base-link stop command.  The subsequent
      // fixed anchor is created only after the measured stop window passes.
      ZeroBaseVelocity();
    }
    pose_ = model_->WorldPose();
    yaw_ = pose_.Rot().Yaw();

    if (release_requested && !anchored_ && !failed_ &&
        BaseStopped(now, command)) {
      AnchorStoppedBase();
      std::lock_guard<std::mutex> lock(mutex_);
      release_requested_ = false;
    }
    if (activate_requested && anchored_ && !active_ && !failed_) {
      ActivatePhysicalManipulator();
      std::lock_guard<std::mutex> lock(mutex_);
      activate_requested_ = false;
    }
    if (failed_) {
      PublishStatus("FAILED");
    }
    PublishOdometry(now, measured_linear, measured_angular);
  }

  void PublishOdometry(const common::Time& now,
                       const ignition::math::Vector3d& measured_linear,
                       const ignition::math::Vector3d& measured_angular) {
    if ((now - last_publish_).Double() < 1.0 / rate_) return;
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
    odom.twist.twist.linear.x =
        measured_linear.X() * std::cos(yaw_) +
        measured_linear.Y() * std::sin(yaw_);
    odom.twist.twist.linear.y =
        -measured_linear.X() * std::sin(yaw_) +
        measured_linear.Y() * std::cos(yaw_);
    odom.twist.twist.angular.z = measured_angular.Z();
    odom_pub_.publish(odom);
    geometry_msgs::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = pose_.Pos().X();
    transform.transform.translation.y = pose_.Pos().Y();
    transform.transform.translation.z = pose_.Pos().Z();
    transform.transform.rotation = quaternion;
    broadcaster_.sendTransform(transform);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::LinkPtr base_link_;
  physics::JointPtr world_anchor_;
  ignition::math::Pose3d pose_;
  double yaw_{0.0};
  double rate_{50.0};
  double stop_settle_time_{0.5};
  double base_linear_stop_threshold_{0.01};
  double base_angular_stop_threshold_{0.02};
  double planar_friction_{0.0};
  bool initialized_{false};
  bool startup_anchored_{false};
  bool navigation_active_{false};
  bool release_requested_{false};
  bool activate_requested_{false};
  bool invalid_command_requested_{false};
  bool anchored_{false};
  bool active_{false};
  bool failed_{false};
  common::Time last_update_;
  common::Time last_publish_;
  common::Time last_motion_;
  geometry_msgs::Twist command_;
  ros::WallTime last_command_wall_{ros::WallTime::now()};
  std::mutex mutex_;
  std::unique_ptr<ros::NodeHandle> node_;
  ros::Subscriber cmd_sub_;
  ros::Subscriber handoff_sub_;
  ros::Publisher status_pub_;
  ros::Publisher odom_pub_;
  tf::TransformBroadcaster broadcaster_;
  event::ConnectionPtr connection_;
  std::string namespace_;
  std::string cmd_topic_;
  std::string odom_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string handoff_command_topic_;
  std::string handoff_status_topic_;
};
GZ_REGISTER_MODEL_PLUGIN(PhysicalPlanarHandoff)
}  // namespace gazebo
