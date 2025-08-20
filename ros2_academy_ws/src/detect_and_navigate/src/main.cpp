#include <rclcpp/rclcpp.hpp>
#include <detect_and_navigate/navigate_to_object_server.hpp>

int main (int argc, char ** argv){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavigateToObjectServer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}