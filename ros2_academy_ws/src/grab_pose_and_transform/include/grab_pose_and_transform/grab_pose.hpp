#ifndef GRAB_POSE_HPP
#define GRAB_POSE_HPP

#include <behaviortree_cpp_v3/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <academy_robot_common_msgs/srv/grab_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

// BT node to call the python nodes depth_to_pointcloud, calls a service to grab the point cloud, 
// register it, then return the pose of the object

class GrabPose : public BT::SyncActionNode{
public:
    GrabPose(const std::string & name, const BT::NodeConfiguration & config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<academy_robot_common_msgs::srv::GrabPose>::SharedPtr client_;
};



#endif

