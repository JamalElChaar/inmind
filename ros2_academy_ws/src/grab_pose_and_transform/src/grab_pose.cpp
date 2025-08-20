#include "grab_pose_and_transform/grab_pose.hpp"


using GrabPoseSrv = academy_robot_common_msgs::srv::GrabPose; 

GrabPose::GrabPose(const std::string & name, const BT::NodeConfiguration & config) 
: BT::SyncActionNode(name, config){
    node_ = rclcpp::Node::make_shared("grab_pose_node");
    client_ = node_->create_client<GrabPoseSrv>("grab_pose_service");
}

BT::PortsList GrabPose::providedPorts(){
    return {BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose")};
}

BT::NodeStatus GrabPose::tick(){

    while (!client_->wait_for_service(std::chrono::seconds(1))) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(node_->get_logger(), "Interrupted while waiting for the service. Exiting.");
            break;
        }
        rclcpp::spin_some(node_);
        RCLCPP_INFO(node_->get_logger(), "Waiting for grab pose service");
    }
    auto request = std::make_shared<GrabPoseSrv::Request>();
    RCLCPP_INFO(node_->get_logger(), "Called grab pose service");
    auto result = client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result) ==
        rclcpp::FutureReturnCode::SUCCESS)
    {
        auto response = result.get();
        RCLCPP_INFO(node_->get_logger(), "Pose received");
        setOutput("pose", response->pose);
        RCLCPP_INFO(node_->get_logger(), " grab pose node done");
        
        return BT::NodeStatus::SUCCESS;
    } else {
        RCLCPP_ERROR(node_->get_logger(), "Failed to receive pose");
        return BT::NodeStatus::FAILURE;
    }
}
