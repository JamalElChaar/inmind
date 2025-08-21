#ifndef TRANFORM_POSE_HPP
#define TRANSFORM_POSE_HPP

#include <behaviortree_cpp_v3/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// BT node to transform the pose obtained from pointcloud registration to the base link frame of the arm

class TransformPose : public BT::SyncActionNode{
public:
    TransformPose(const std::string & name, const BT::NodeConfiguration & config);
    // one port to receive pose, one to output it:
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

};
#endif