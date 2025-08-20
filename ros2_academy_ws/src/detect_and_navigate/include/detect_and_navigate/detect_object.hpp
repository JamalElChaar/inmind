#ifndef DETECT_OBJECT_HPP
#define DETECT_OBJECT_HPP

#include <behaviortree_cpp_v3/action_node.h>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <rclcpp/rclcpp.hpp>

class DetectObject : public BT::SyncActionNode {
public:
    DetectObject(const std::string & name, const BT::NodeConfiguration &config);
    static BT::PortsList providedPorts(); // To set output post (detected object position)
    // Read lidar readings and find closest object in tick() function
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr mynode;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr mysub;
    sensor_msgs::msg::LaserScan::SharedPtr last_scan;
    void last_scan_callback(sensor_msgs::msg::LaserScan::SharedPtr msg);
    double obj_dist;
};
#endif