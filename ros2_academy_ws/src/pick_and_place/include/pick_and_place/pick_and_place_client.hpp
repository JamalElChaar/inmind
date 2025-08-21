#ifndef PICK_AND_PLACE_CLIENT_HPP
#define PICK_AND_PLACE_CLIENT_HPP

#include <behaviortree_cpp_v3/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <academy_robot_common_msgs/srv/send_pose.hpp>

// BT node to call the pick and place service wiht the request having the objects pose
// Uses a custom SendPose service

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