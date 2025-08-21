#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <academy_robot_common_msgs/srv/send_pose.hpp>

// Node to call the client instead of being ticked by the Behavior Tree


using namespace std::chrono_literals;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = rclcpp::Node::make_shared("pick_place_caller", options);
  auto client = node->create_client<academy_robot_common_msgs::srv::SendPose>("pick_and_place_service");

  while (!client->wait_for_service(1s))
  {
    if (!rclcpp::ok())
    {
      RCLCPP_ERROR(node->get_logger(), "Interrupted while waiting for the service.");
      return 1;
    }
    RCLCPP_INFO(node->get_logger(), "Service not available, waiting again.");
  }
 // Mimic the pose of the object received from computer vision node
  auto request = std::make_shared<academy_robot_common_msgs::srv::SendPose::Request>();
  request->pose.pose.position.x = 0.63;
  request->pose.pose.position.y = 0.0;
  request->pose.pose.position.z = -0.272;
  request->pose.pose.orientation.w = 0.7071;
  request->pose.pose.orientation.z = 0.0;
  request->pose.pose.orientation.y = 0.0;
  request->pose.pose.orientation.x = -0.7071;
  request->pose.header.frame_id="robot_arm_base_link";
  rclcpp::executors::MultiThreadedExecutor executor;

  auto spin_thread = std::make_unique<std::thread>([&executor, &node]() {
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
  });

  auto future = client->async_send_request(
    request,
    [node](rclcpp::Client<academy_robot_common_msgs::srv::SendPose>::SharedFuture response)
    {
      if (response.get()->success)
      {
        RCLCPP_INFO(node->get_logger(), "Pick and place succeeded.");
      }
      else
      {
        RCLCPP_WARN(node->get_logger(), "Pick and place failed.");
      }
      rclcpp::shutdown();
    });

  spin_thread->join();

  return 0;
}
