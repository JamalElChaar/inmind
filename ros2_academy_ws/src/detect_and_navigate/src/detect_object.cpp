#include "detect_and_navigate/detect_object.hpp"

DetectObject::DetectObject(const std::string & name,const BT::NodeConfiguration &config)
    : BT::SyncActionNode(name, config){
        mynode= rclcpp::Node::make_shared("detect_object");
        mysub = mynode->create_subscription<sensor_msgs::msg::LaserScan>("/front_laser/scan", 10, 
            std::bind(&DetectObject::last_scan_callback, this, std::placeholders::_1));
    }

    void DetectObject::last_scan_callback(sensor_msgs::msg::LaserScan::SharedPtr msg){
        last_scan = std::move(msg);
    }
// can modify to have object not infront of lidar for LATER
    BT::NodeStatus DetectObject::tick(){
        rclcpp::spin_some(mynode);
        if(last_scan == nullptr){
            RCLCPP_WARN(mynode->get_logger(), "No laser scan data yet");
            return BT::NodeStatus::FAILURE;
        }
        int best_i = -1;
        float best = last_scan->range_max;
        int sz = (int)last_scan->ranges.size();
        int center = sz/2;
        int i_start = center - sz/4;
        int i_end = center + sz/4; // scan from around -65 degrees to 65 degrees, not full scope 
        const float max_dist = last_scan->range_max;
        const float min_dist = 0.3f;
        for( int i=i_start; i<i_end; i++){
            float current_distance = last_scan->ranges[i];
            if(!std::isfinite(current_distance)) continue; //skip NaN and infinite values
            if(current_distance > max_dist || current_distance < min_dist) continue; //skip values outside range
            if(current_distance < best){
                best = current_distance;
                best_i=i;
            }
        }
        if (best_i < 0) {
            RCLCPP_WARN(mynode->get_logger(), "No valid detection in front FOV");
            return BT::NodeStatus::FAILURE;
        }
        const float angle = last_scan->angle_min + best_i * last_scan->angle_increment;

        setOutput("object_pose", (double) best); //this is distance to move forward, not actuale pose
        RCLCPP_INFO_STREAM(mynode->get_logger(), "We detected an object at '" << best << "'"
                                << "At an angle of " << angle);
        return BT::NodeStatus::SUCCESS;
    }
    BT::PortsList DetectObject::providedPorts(){
        return {BT::OutputPort<double>("object_pose")};
    }