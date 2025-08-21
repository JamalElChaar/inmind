#include "detect_and_navigate/navigate_to_object_server.hpp"
using Move = academy_robot_navigation_msgs::action::Move;
using GoalHandle = rclcpp_action::ServerGoalHandle<Move>;

NavigateToObjectServer::NavigateToObjectServer(): Node("navigate_to_object_server_node"){
    this->declare_parameter("threshold",0.2);
    threshold_ = this->get_parameter("threshold").as_double();
    this->server_ = rclcpp_action::create_server<Move>(this, "navigate_to_object",
      std::bind(&NavigateToObjectServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&NavigateToObjectServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&NavigateToObjectServer::handle_accepted, this, std::placeholders::_1)); 

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/robotnik_base_controller/odom", 
    10, std::bind(&NavigateToObjectServer::subCallback , this, std::placeholders::_1));
    cmd_vel_pub_= this->create_publisher<geometry_msgs::msg::TwistStamped>("/robotnik_base_controller/cmd_vel",10);
}


rclcpp_action::GoalResponse NavigateToObjectServer::handle_goal(const rclcpp_action::GoalUUID & uuid,
std::shared_ptr<const Move::Goal> goal){
    (void) uuid;
    RCLCPP_INFO_STREAM(this->get_logger(), "Received goal: distance '"<< goal->goal.x << "'");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse NavigateToObjectServer::handle_cancel(
const std::shared_ptr<GoalHandle> goal_handle){
    RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;

}
void NavigateToObjectServer::handle_accepted(
const std::shared_ptr<GoalHandle> goal_handle){
    std::thread{std::bind(&NavigateToObjectServer::execute, this, std::placeholders::_1), goal_handle}.detach();
}
void NavigateToObjectServer::subCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  current_x_ = msg->pose.pose.position.x;
}
void NavigateToObjectServer::stopRobot(){
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = this->now();
  cmd.header.frame_id = "base_link";
  cmd.twist.linear.x = 0.0;
  cmd_vel_pub_->publish(cmd);
}
void NavigateToObjectServer::execute(
const std::shared_ptr<GoalHandle> goal_handle){
    RCLCPP_INFO(this->get_logger(),"Executing navigation");
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<Move::Feedback>();
    auto & remaining_x  = feedback->remaining.x;
    double distance_traveled = 0.0;

    auto result = std::make_shared<Move::Result>();
    rclcpp::Rate loop_rate(50);

    // The following definition is the camera with respect to the odom as we are reading Odom messages
    double camera_wrt_odom = 0.3685;
    // Offset from camera and add a threshold, +0.2 to offset the odometry reading as its publishing messages that are slightly off
    double target_distance = goal->goal.x - threshold_ + camera_wrt_odom;
    while(rclcpp::ok()){
        if (goal_handle->is_canceling()) {
            result->response.success = false;
            goal_handle->canceled(result);
            RCLCPP_INFO(this->get_logger(), "Goal canceled");
        return;
        }
        if (distance_traveled >= target_distance){
            stopRobot();
            result->response.success = true;
            goal_handle->succeed(result);
            RCLCPP_INFO(this->get_logger(), "Goal succeeded");
            return;
        }
        distance_traveled = current_x_;
        remaining_x = target_distance - distance_traveled;
        goal_handle->publish_feedback(feedback);
        geometry_msgs::msg::TwistStamped cmd;
        cmd.header.stamp = this->now();
        cmd.twist.linear.x = 1.0;
        cmd_vel_pub_->publish(cmd);

        loop_rate.sleep();
    }
}

