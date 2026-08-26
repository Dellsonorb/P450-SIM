#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <moveit/kinematics_base/kinematics_base.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/GetPositionIK.h>
#include <moveit_msgs/MoveItErrorCodes.h>
#include <ros/ros.h>

namespace
{
std::string normalizedFrame(const std::string& value)
{
  return (!value.empty() && value.front() == '/') ? value.substr(1) : value;
}
}  // namespace

class DeterministicIkService
{
public:
  DeterministicIkService()
    : loader_("robot_description", true), model_(loader_.getModel())
  {
    if (!model_)
      throw std::runtime_error("robot model is unavailable");
    server_ = node_.advertiseService(
        "/irm/deterministic_compute_ik",
        &DeterministicIkService::solve, this);
  }

private:
  bool solve(moveit_msgs::GetPositionIK::Request& request,
             moveit_msgs::GetPositionIK::Response& response)
  {
    response.error_code.val = moveit_msgs::MoveItErrorCodes::FAILURE;
    const auto& ik = request.ik_request;
    const moveit::core::JointModelGroup* group =
        model_->getJointModelGroup(ik.group_name);
    if (!group)
    {
      response.error_code.val =
          moveit_msgs::MoveItErrorCodes::INVALID_GROUP_NAME;
      return true;
    }
    const kinematics::KinematicsBaseConstPtr solver =
        group->getSolverInstance();
    if (!solver)
    {
      response.error_code.val = moveit_msgs::MoveItErrorCodes::NO_IK_SOLUTION;
      return true;
    }
    if (normalizedFrame(ik.pose_stamped.header.frame_id) !=
            normalizedFrame(solver->getBaseFrame()) ||
        normalizedFrame(ik.ik_link_name) !=
            normalizedFrame(solver->getTipFrame()))
    {
      response.error_code.val =
          moveit_msgs::MoveItErrorCodes::FRAME_TRANSFORM_FAILURE;
      return true;
    }

    std::map<std::string, double> requested;
    const auto& joint_state = ik.robot_state.joint_state;
    if (joint_state.name.size() != joint_state.position.size())
    {
      response.error_code.val =
          moveit_msgs::MoveItErrorCodes::INVALID_ROBOT_STATE;
      return true;
    }
    for (std::size_t index = 0; index < joint_state.name.size(); ++index)
    {
      if (!std::isfinite(joint_state.position[index]))
      {
        response.error_code.val =
            moveit_msgs::MoveItErrorCodes::INVALID_ROBOT_STATE;
        return true;
      }
      requested[joint_state.name[index]] = joint_state.position[index];
    }

    const std::vector<std::string>& solver_names = solver->getJointNames();
    std::vector<double> seed;
    seed.reserve(solver_names.size());
    for (const std::string& name : solver_names)
    {
      const auto found = requested.find(name);
      if (found == requested.end())
      {
        response.error_code.val =
            moveit_msgs::MoveItErrorCodes::INVALID_ROBOT_STATE;
        return true;
      }
      seed.push_back(found->second);
    }

    std::vector<double> solution;
    moveit_msgs::MoveItErrorCodes error;
    if (!solver->getPositionIK(
            ik.pose_stamped.pose, seed, solution, error) ||
        error.val != moveit_msgs::MoveItErrorCodes::SUCCESS ||
        solution.size() != solver_names.size())
    {
      response.error_code = error;
      if (response.error_code.val == moveit_msgs::MoveItErrorCodes::SUCCESS)
        response.error_code.val = moveit_msgs::MoveItErrorCodes::NO_IK_SOLUTION;
      return true;
    }
    for (double value : solution)
    {
      if (!std::isfinite(value))
      {
        response.error_code.val =
            moveit_msgs::MoveItErrorCodes::INVALID_ROBOT_STATE;
        return true;
      }
    }

    moveit::core::RobotState state(model_);
    state.setToDefaultValues();
    state.setVariablePositions(solver_names, solution);
    state.update();
    moveit::core::robotStateToRobotStateMsg(
        state, response.solution, false);
    response.error_code.val = moveit_msgs::MoveItErrorCodes::SUCCESS;
    return true;
  }

  ros::NodeHandle node_;
  robot_model_loader::RobotModelLoader loader_;
  moveit::core::RobotModelPtr model_;
  ros::ServiceServer server_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "irm_deterministic_ik_service");
  try
  {
    DeterministicIkService service;
    ros::spin();
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM("IRM deterministic IK startup failed: " << error.what());
    return 1;
  }
  return 0;
}
