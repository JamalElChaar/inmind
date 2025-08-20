#ifndef PICK_AND_PLACE_CLIENT_HPP
#define PICK_AND_PLACE_CLIENT_HPP

#include <behaviortree_cpp_v3/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <academy_robot_common_msgs/srv/send_pose.hpp>

class PickAndPlaceClient : public BT::SyncActionNode{
public:
    PickAndPlaceClient(const std::string & name, const BT::NodeConfiguration & config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<academy_robot_common_msgs::srv::SendPose>::SharedPtr client_;
};
#endif