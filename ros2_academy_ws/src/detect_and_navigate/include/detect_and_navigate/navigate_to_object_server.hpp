#ifndef NAVIGATE_TO_OBJECT_SERVER_HPP
#define NAVIGATE_TO_OBJECT_SERVER_HPP

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <academy_robot_navigation_msgs/action/move.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

// This is a regular ros2 node acting as an action server to move the robot to target
// by publishing to cmd topic


class NavigateToObjectServer : public rclcpp::Node{
public:
    NavigateToObjectServer();
private:
    double threshold_;
    double current_x_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
    rclcpp_action::Server<academy_robot_navigation_msgs::action::Move>::SharedPtr server_;
    rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const academy_robot_navigation_msgs::action::Move::Goal> goal);
    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<rclcpp_action::ServerGoalHandle<academy_robot_navigation_msgs::action::Move>> goal_handle);
    void handle_accepted(
        const std::shared_ptr<rclcpp_action::ServerGoalHandle<academy_robot_navigation_msgs::action::Move>> goal_handle);
    void subCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void stopRobot();
    void execute(
        const std::shared_ptr<rclcpp_action::ServerGoalHandle<academy_robot_navigation_msgs::action::Move>> goal_handle);

};



#endif