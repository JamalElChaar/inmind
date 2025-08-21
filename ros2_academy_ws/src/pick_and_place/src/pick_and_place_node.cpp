#include "pick_and_place/pick_and_place_node.hpp"

PickAndPlace::PickAndPlace(const rclcpp::NodeOptions & options) 
    : Node("pick_and_place_node", options){

    }
void PickAndPlace::init(){
    arm = std::make_unique<MoveGroupInterface>(shared_from_this(), "ur_arm");
    gripper = std::make_unique<MoveGroupInterface>(shared_from_this(), "hand");
    arm->setPoseReferenceFrame("robot_arm_base_link");
    // initialize poses and scene
    setupScene();
    service_ = this->create_service<academy_robot_common_msgs::srv::SendPose>("pick_and_place_service",
         std::bind(&PickAndPlace::serv_callback, this, std::placeholders::_1, std::placeholders::_2));
    
}


void PickAndPlace::loadPoses(const Pose & obj_pose){
    grasp_pose = obj_pose;
    // Orientation to grasp perpendicular to object
    grasp_pose.pose.orientation.w = 0.7071;
    grasp_pose.pose.orientation.z = 0.0;
    grasp_pose.pose.orientation.y = 0.0;
    grasp_pose.pose.orientation.x = -0.7071;
    // Small offset due to registration mismatch (pointcloud captured noisy)
    grasp_pose.pose.position.z +=0.1;

    place_pose = grasp_pose;
    place_pose.pose.position.y += 0.1;
    place_pose.pose.position.x -= 0.1;
    place_pose.pose.position.z += 0.1;

    // slight offset to avoid collision between hand and object

    grasp_pose.pose.position.y -= 0.12;
    pregrasp_pose = grasp_pose;
    // pregrasp is same as grasp but slightly behind
    
    pregrasp_pose.pose.position.y -= 0.05;

    lift_pose = grasp_pose;
    lift_pose.pose.position.z += 0.1;
    preplace_pose = place_pose;
    preplace_pose.pose.position.z += 0.1;
    return_pose1 = place_pose;
    return_pose1.pose.position.x -=0.1;
}

// Following is the code to add object to Rviz, uncomment to see it in rviz not gazebo

void PickAndPlace::setupScene(){
    object.id = "object";
    object.header.frame_id = "robot_arm_base_link";
    geometry_msgs::msg::Pose mesh_pose;
    mesh_pose = object_pose.pose;
    shapes::Mesh* m = shapes::createMeshFromResource("package://academy_robot_gazebo_ignition/meshes/socket_cap_screw.stl"
    ,Eigen::Vector3d(0.02, 0.02, 0.02));
    shape_msgs::msg::Mesh mesh_msg;
    shapes::ShapeMsg shape_msg;
    shapes::constructMsgFromShape(m, shape_msg);
    mesh_msg = boost::get<shape_msgs::msg::Mesh>(shape_msg);
    object.meshes.push_back(mesh_msg);
    object.mesh_poses.push_back(mesh_pose);

    object.operation = object.ADD;
    moveit::planning_interface::PlanningSceneInterface psi;
//    psi.applyCollisionObjects({object});
}
void PickAndPlace::serv_callback(const std::shared_ptr<academy_robot_common_msgs::srv::SendPose::Request> request,
          std::shared_ptr<academy_robot_common_msgs::srv::SendPose::Response> response){
    object_pose = request->pose;
    loadPoses(object_pose);
    response->success = PickAndPlace::execute();
}

bool PickAndPlace::execute(){
    arm->setPoseReferenceFrame("robot_arm_base_link");
    arm->setEndEffectorLink("robot_arm_tool0");
    RCLCPP_INFO(this->get_logger(), "Opening gripper");

    std::map<std::string, double> open_vals{
    {"robotiq_85_left_inner_knuckle_joint", 0.0},
    {"robotiq_85_left_knuckle_joint",       0.0},
    {"robotiq_85_right_inner_knuckle_joint", 0.0},
    {"robotiq_85_right_knuckle_joint",       0.0},
    {"robotiq_85_right_finger_tip_joint" ,0.0},
    {"robotiq_85_left_finger_tip_joint", 0.0}
    };
    std::map<std::string, double> close_vals{
    {"robotiq_85_left_inner_knuckle_joint", 0.8},
    {"robotiq_85_left_knuckle_joint",       0.8},
    {"robotiq_85_right_inner_knuckle_joint", -0.8},
    {"robotiq_85_right_knuckle_joint",       -0.8},
    {"robotiq_85_right_finger_tip_joint" ,0.8},
    {"robotiq_85_left_finger_tip_joint", -0.8}
    };
    std::vector<std::string> touch_links = {
    "robotiq_85_left_finger_link",
    "robotiq_85_left_finger_tip_link",
    "robotiq_85_left_inner_knuckle_link",
    "robotiq_85_left_knuckle_link",
    "robotiq_85_right_finger_link",
    "robotiq_85_right_finger_tip_link",
    "robotiq_85_right_inner_knuckle_link",
    "robotiq_85_right_knuckle_link"
    };
    gripper->setStartStateToCurrentState();
    gripper->setJointValueTarget(open_vals);

    // added velocity and acceleration scaling to speed up execution
    arm->setNumPlanningAttempts(5);
    arm->setMaxVelocityScalingFactor(0.9);
    arm->setMaxAccelerationScalingFactor(0.9);
    // default is lower than 0.5


    RCLCPP_INFO(this->get_logger(), "Pregrasp pose");
    arm->setPlannerId("RRTConnectkConfigDefault");     
    arm->setPoseTarget(pregrasp_pose);
    arm->move();
    
    RCLCPP_INFO(this->get_logger(), "grasp pose"); 
    // slow it down for pilz planner to not exceed limits and fail 
    arm->setMaxVelocityScalingFactor(0.1);
    arm->setMaxAccelerationScalingFactor(0.1);

    arm->setPlanningPipelineId("pilz_industrial_motion_planner");
    arm->setPlannerId("LIN");
    arm->setPoseTarget(grasp_pose);
    arm->move();        

    arm->setMaxVelocityScalingFactor(0.5);
    arm->setMaxAccelerationScalingFactor(0.5);       
    arm->setPlanningPipelineId("ompl");
    arm->setPlannerId("RRTConnectkConfigDefault");

    RCLCPP_INFO(this->get_logger(), "Close gripper pose"); 
    // add links that allow collision with object  
    gripper->attachObject(object.id, "robotiq_85_base_link",
         touch_links);
    gripper->setStartStateToCurrentState();
    gripper->setJointValueTarget(close_vals);
    
    arm->setMaxVelocityScalingFactor(0.1);
    arm->setMaxAccelerationScalingFactor(0.1);
    RCLCPP_INFO(this->get_logger(), "lift pose"); 
    arm->setPlanningPipelineId("pilz_industrial_motion_planner");
    arm->setPlannerId("LIN");  
    arm->setPoseTarget(lift_pose);
    arm->move();

    arm->setMaxVelocityScalingFactor(0.5);
    arm->setMaxAccelerationScalingFactor(0.5);
    RCLCPP_INFO(this->get_logger(), "preplace pose");  
    arm->setPlanningPipelineId("ompl");
    arm->setPlannerId("RRTConnectkConfigDefault");
    arm->setPoseTarget(preplace_pose);
    arm->move();

    arm->setMaxVelocityScalingFactor(0.1);
    arm->setMaxAccelerationScalingFactor(0.1);
    RCLCPP_INFO(this->get_logger(), "place pose"); 
    arm->setPlanningPipelineId("pilz_industrial_motion_planner");
    arm->setPlannerId("LIN");    
    arm->setPoseTarget(place_pose);
    arm->move();

    RCLCPP_INFO(this->get_logger(), "open gripper pose"); 
    arm->setPlanningPipelineId("ompl");
    arm->setPlannerId("RRTConnectkConfigDefault");  
    gripper->setNamedTarget("open");
    gripper->move();
    gripper->detachObject(object.id);
    // return pose 1 is to facilitate returning to intial pose, just moves hand slightly up to
    // avoid collision with object
    RCLCPP_INFO(this->get_logger(), "return pose 1 "); 
    arm->setPlanningPipelineId("pilz_industrial_motion_planner");
    arm->setPlannerId("LIN");     
    arm->setPoseTarget(return_pose1);
    arm->move();
    
    arm->setMaxVelocityScalingFactor(0.5);
    arm->setMaxAccelerationScalingFactor(0.5);
    RCLCPP_INFO(this->get_logger(), "return pose 2");   
    arm->setPlanningPipelineId("ompl");
    arm->setPlannerId("RRTConnectkConfigDefault");
    arm->setPoseTarget(return_pose2);
    arm->move();
    
    return true;
}

