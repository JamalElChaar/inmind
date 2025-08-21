#ifndef NAVIGATE_TO_OBJECT_HPP
#define NAVIGATE_TO_OBJECT_HPP

#include <behaviortree_cpp_v3/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <academy_robot_navigation_msgs/action/move.hpp>

// BT node to call the ros2 action server, sending it the goal (required distance to move) on start
// and checking feedback while running, returns success once goal succeeds 

class NavigateToObject : public BT::StatefulActionNode{
public:
    using move = academy_robot_navigation_msgs::action::Move;
    using GoalHandle = rclcpp_action::ClientGoalHandle<move>;

    NavigateToObject(const std::string & name, const BT::NodeConfiguration & config);
    static BT::PortsList providedPorts();
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;
    void result_callback(const GoalHandle::WrappedResult & result);
    void feedback_callback(GoalHandle::SharedPtr, const std::shared_ptr<const move::Feedback> feedback);
private:
    rclcpp::Node::SharedPtr mynode;
    rclcpp_action::Client<move>::SharedPtr client;
    double target_x;
    bool result_success;
    bool result_finished;
};



#endif