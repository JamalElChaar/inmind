#include "pick_and_place/pick_and_place_client.hpp"


PickAndPlaceClient::PickAndPlaceClient(const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name,config){
    node_=rclcpp::Node::make_shared("pick_and_palce_client");
    client_ = node_->create_client<academy_robot_common_msgs::srv::SendPose>("pick_and_place_service");
}
BT::PortsList PickAndPlaceClient::providedPorts(){
    return { BT::InputPort<geometry_msgs::msg::PoseStamped>("target_pose") };
}
BT::NodeStatus PickAndPlaceClient::tick(){
    geometry_msgs::msg::PoseStamped pose;
    getInput("target_pose", pose);
    while (!client_->wait_for_service(std::chrono::seconds(1))) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(node_->get_logger(), "Interrupted while waiting for the service. Exiting.");
            break;
        }
    }
    auto request = std::make_shared<academy_robot_common_msgs::srv::SendPose::Request>();
    request->pose = pose;
    auto result = client_->async_send_request(request);
    if(rclcpp::spin_until_future_complete(node_, result) ==
    rclcpp::FutureReturnCode::SUCCESS){
        auto response = result.get();
        if(response->success){
            RCLCPP_INFO(node_->get_logger(), "pick and place succeeeded");
            return BT::NodeStatus::SUCCESS;
        } else {
            return BT::NodeStatus::FAILURE;
        }
        

    }
    return BT::NodeStatus::FAILURE;
}