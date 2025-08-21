#include <rclcpp/rclcpp.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp_v3/loggers/bt_zmq_publisher.h>
#include "grab_pose_and_transform/transform_pose.hpp"
#include "grab_pose_and_transform/grab_pose.hpp"
#include "detect_and_navigate/navigate_to_object.hpp"
#include "detect_and_navigate/detect_object.hpp"
#include "pick_and_place/pick_and_place_client.hpp"

int main(int argc, char ** argv){
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("bt_node");
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<DetectObject>("DetectObject");
    factory.registerNodeType<NavigateToObject>("NavigateToObject");
    factory.registerNodeType<GrabPose>("GrabPose");
    factory.registerNodeType<TransformPose>("TransformPose");
    factory.registerNodeType<PickAndPlaceClient>("PickAndPlaceClient");
    std::string tree_file = ament_index_cpp::get_package_share_directory("bt_starter") +
    "/behavior_tree_xml/main_tree.xml";
    BT::Tree tree = factory.createTreeFromFile(tree_file);
    // To visualize tree with groot2:
    BT::PublisherZMQ publisher(tree);
    
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    while (rclcpp::ok() && status == BT::NodeStatus::RUNNING)
    {   
        rclcpp::spin_some(node);

        status = tree.tickRoot();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    rclcpp::shutdown();
    
    return 0;
}