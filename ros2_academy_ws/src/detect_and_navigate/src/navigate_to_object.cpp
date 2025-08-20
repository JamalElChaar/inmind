#include "detect_and_navigate/navigate_to_object.hpp"

NavigateToObject::NavigateToObject(const std::string & name, const BT::NodeConfiguration & config)
    : BT::StatefulActionNode(name,config){
        mynode = rclcpp::Node::make_shared("navigate_to_object");
        client = rclcpp_action::create_client<move>(mynode, "navigate_to_object");
    }

BT::NodeStatus NavigateToObject::onStart(){
    result_success = false;
    result_finished = false;

    // wait for server
    if(!client->wait_for_action_server()){
        RCLCPP_ERROR(mynode->get_logger(), "Navigate to object server not available");
        return BT::NodeStatus::FAILURE;
    }
    auto distance = getInput<double>("goal_pose");
    // check if node received an output from previous node
    if(!distance){
        RCLCPP_ERROR(mynode->get_logger(), "Missing input (goalpose)");
        return BT::NodeStatus::FAILURE;
    }
    // goal is just a distance to move forward, assuming object is directly facing robot
    auto goal_msg = move::Goal();
    goal_msg.goal.x = (float) distance.value();
    goal_msg.goal.y = 0.0;
    goal_msg.goal.theta = 0.0;

    auto goal_options = rclcpp_action::Client<move>::SendGoalOptions();
    goal_options.result_callback = std::bind(&NavigateToObject::result_callback, 
    this, std::placeholders::_1);
    goal_options.feedback_callback = std::bind(&NavigateToObject::feedback_callback,
    this, std::placeholders::_1, std::placeholders::_2);

    client->async_send_goal(goal_msg,goal_options);
    
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavigateToObject::onRunning(){
    //spin node to process any available feedback without blocking program
    rclcpp::spin_some(mynode);
    if(!result_finished){
        return BT::NodeStatus::RUNNING;
    }
    if(result_success){
        return BT::NodeStatus::SUCCESS;
    } else return BT::NodeStatus::FAILURE;
}

void NavigateToObject::onHalted(){
    RCLCPP_WARN(mynode->get_logger(), "Node halted");
}

BT::PortsList NavigateToObject::providedPorts(){
    return {BT::InputPort<double>("goal_pose")};
}

void NavigateToObject::result_callback(const GoalHandle::WrappedResult & result){
    if(result.result->response.success){
        result_success = true;
        result_finished = true;
        RCLCPP_INFO(mynode->get_logger(), "Result was succesfuly received");
        RCLCPP_INFO_STREAM(mynode->get_logger(), "Message from server: '"
         << result.result->response.message << "'");
    } else {
        result_success = false;
        result_finished = true;
    }
}

void NavigateToObject::feedback_callback(GoalHandle::SharedPtr,const std::shared_ptr<const move::Feedback> feedback){
RCLCPP_INFO_STREAM(mynode->get_logger(), "Distance remaining: '" << feedback->remaining.x << "'");
}