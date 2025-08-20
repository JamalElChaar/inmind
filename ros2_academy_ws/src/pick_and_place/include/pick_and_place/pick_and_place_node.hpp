#ifndef PICK_AND_PLACE_NODE_HPP
#define PICK_AND_PLACE_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <academy_robot_common_msgs/srv/send_pose.hpp>
#include <geometric_shapes/shape_operations.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>


using Pose = geometry_msgs::msg::PoseStamped;


class PickAndPlace : public rclcpp::Node{
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
public:
    PickAndPlace(const rclcpp::NodeOptions & options);
        void init();

    // added init again as i was facing errors and warnings due to a weak pointer (from the shared_from_this())
    // could probably find a solution for it wihtout this function but would rather put the time into
    // the project currently

private:
    std::unique_ptr<MoveGroupInterface> arm;
    std::unique_ptr<MoveGroupInterface> gripper;
    Pose object_pose;
    Pose pregrasp_pose, grasp_pose, lift_pose;
    //return pose 1 moves the gripper in a straight line above the object, to faciliatet collision free
    // paths for the return pose2 planner
    Pose preplace_pose, place_pose, return_pose1, return_pose2;
    moveit_msgs::msg::CollisionObject object;
    //converted this node to a server, can be called manually from cli
    rclcpp::Service<academy_robot_common_msgs::srv::SendPose>::SharedPtr service_;
    // load object pose and placing pose, and gripper open and close configurations

    void loadPoses(const Pose & obj_pose);
    void setupScene();
    void serv_callback(const std::shared_ptr<academy_robot_common_msgs::srv::SendPose::Request> request,
          std::shared_ptr<academy_robot_common_msgs::srv::SendPose::Response> response);
    // execute() runs the whole pick and place motion
    bool execute();

    };



#endif