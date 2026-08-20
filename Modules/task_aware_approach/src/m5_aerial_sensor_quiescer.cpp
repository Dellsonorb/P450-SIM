#include <memory>
#include <string>

#include <gazebo/gazebo.hh>
#include <gazebo/sensors/SensorManager.hh>
#include <ros/ros.h>
#include <std_srvs/Trigger.h>

namespace task_aware_approach
{
class M5AerialSensorQuiescer : public gazebo::WorldPlugin
{
public:
  void Load(gazebo::physics::WorldPtr, sdf::ElementPtr sdf) override
  {
    modelName_ = sdf->Get<std::string>("model_name", "p450_D435i_mid360_0").first;
    const std::string serviceName = sdf->Get<std::string>(
        "service_name", "/m5/quiesce_aerial_sensors").first;
    if (!ros::isInitialized())
    {
      gzerr << "M5 aerial sensor quiescer requires gazebo_ros_api_plugin\n";
      return;
    }
    node_.reset(new ros::NodeHandle());
    service_ = node_->advertiseService(
        serviceName, &M5AerialSensorQuiescer::Quiesce, this);
  }

private:
  bool Quiesce(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response)
  {
    const std::string scope = "::" + modelName_ + "::";
    unsigned int matched = 0;
    unsigned int deactivated = 0;
    const auto sensors = gazebo::sensors::SensorManager::Instance()->GetSensors();
    for (const auto &sensor : sensors)
    {
      if (!sensor || sensor->ScopedName().find(scope) == std::string::npos)
        continue;
      ++matched;
      if (sensor->IsActive())
      {
        sensor->SetActive(false);
        ++deactivated;
      }
    }
    response.success = matched > 0;
    response.message = "model=" + modelName_ +
        " matched=" + std::to_string(matched) +
        " deactivated=" + std::to_string(deactivated);
    return true;
  }

  std::string modelName_;
  std::unique_ptr<ros::NodeHandle> node_;
  ros::ServiceServer service_;
};
}

GZ_REGISTER_WORLD_PLUGIN(task_aware_approach::M5AerialSensorQuiescer)
