#include "grab_pose_and_transform/transform_pose.hpp"

TransformPose::TransformPose(const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name,config){
    node_ = rclcpp::Node::make_shared("transform_pose_node");

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
}
BT::PortsList TransformPose::providedPorts(){
    return{
    BT::InputPort<geometry_msgs::msg::PoseStamped>("input_pose"),
    BT::OutputPort<geometry_msgs::msg::PoseStamped>("transformed_pose")
    };
}
BT::NodeStatus TransformPose::tick(){
    rclcpp::spin_some(node_);
    geometry_msgs::msg::PoseStamped input_pose;
        RCLCPP_INFO_STREAM(node_->get_logger(), "from frame: '"<< input_pose.header.frame_id <<"'");
    if (!getInput("input_pose", input_pose))
    {
        RCLCPP_ERROR(node_->get_logger(), "No input pose detected");
        return BT::NodeStatus::FAILURE;
    }
    try
    {
        geometry_msgs::msg::PoseStamped output_pose;
        output_pose = tf_buffer_->transform(input_pose, "robot_arm_base_link");
        setOutput("output_pose", output_pose);
        RCLCPP_INFO(node_->get_logger(), "Succefully transformed");
        RCLCPP_INFO(
  node_->get_logger(),
  "Pose -> Position(x: %.3f, y: %.3f, z: %.3f)",
  output_pose.pose.position.x,
  output_pose.pose.position.y,
  output_pose.pose.position.z
);
        return BT::NodeStatus::SUCCESS;
    }
    catch (tf2::TransformException &ex)
    {
        RCLCPP_ERROR(node_->get_logger(), "Transform failed: %s", ex.what());
        return BT::NodeStatus::FAILURE;
    }
}