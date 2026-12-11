#include <spikive_control_sdk/config.h>
#include <ros/callback_queue.h>
#include <traj_utils/ObstacleClearance.h>
#include <traj_utils/ObstacleEvent.h>
#include <traj_utils/ObstaclePolicy.h>
#include <traj_utils/ReachDistance.h>
#include <set>
#include <stdexcept>

namespace
{
template<class Service>
ros::ServiceServer forwardService(ros::NodeHandle& nh, const std::string& endpoint,
                                  const std::string& backend)
{
  auto client = nh.serviceClient<Service>(backend);
  using Request = typename Service::Request;
  using Response = typename Service::Response;
  boost::function<bool(Request&, Response&)> callback =
    [client](Request& req, Response& res) mutable { return client.call(req, res); };
  return nh.advertiseService(endpoint, callback);
}
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "spikive_obstacle_node");
  ros::NodeHandle nh, private_nh("~");
  try
  {
    const auto c = spikive_control_sdk::Config::load(private_nh);
    std::set<std::string> local;
    for (const auto& name : {c.reach_distance_service, c.obstacle_clearance_service, c.obstacle_policy_service})
      local.insert(nh.resolveName(name));
    if (local.size() != 3 || local.count(nh.resolveName(c.reach_distance_backend)) ||
        local.count(nh.resolveName(c.obstacle_clearance_backend)) ||
        local.count(nh.resolveName(c.obstacle_policy_backend)) ||
        nh.resolveName(c.obstacle_topic) == nh.resolveName(c.obstacle_source))
      throw std::invalid_argument("Obstacle interface names overlap");

    ros::CallbackQueue queue;
    ros::NodeHandle services(nh);
    services.setCallbackQueue(&queue);
    const auto reach = forwardService<traj_utils::ReachDistance>(services, c.reach_distance_service, c.reach_distance_backend);
    const auto clearance = forwardService<traj_utils::ObstacleClearance>(services, c.obstacle_clearance_service, c.obstacle_clearance_backend);
    const auto policy = forwardService<traj_utils::ObstaclePolicy>(services, c.obstacle_policy_service, c.obstacle_policy_backend);

    ros::AdvertiseOptions options;
    options.init<traj_utils::ObstacleEvent>(c.obstacle_topic, 10);
    options.has_header = false;  // Preserve the source Header.seq during serialization.
    const auto pub = nh.advertise(options);
    const auto sub = nh.subscribe<traj_utils::ObstacleEvent>(c.obstacle_source, 10,
      [pub](const traj_utils::ObstacleEvent::ConstPtr& event) { pub.publish(event); });
    ros::AsyncSpinner service_spinner(1, &queue);
    service_spinner.start();
    ros::spin();
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM("Cannot start obstacle SDK: " << error.what());
    return 1;
  }
  return 0;
}
