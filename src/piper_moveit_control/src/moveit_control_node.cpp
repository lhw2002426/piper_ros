#include <memory>
#include <thread>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "graspnet_msgs/msg/grasp_pose.hpp"

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GoalHandleFollowJointTrajectory = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;

class MoveItControlNode : public rclcpp::Node
{
public:
  MoveItControlNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) 
    : Node("moveit_control_lgw_node", options), is_busy_(false)
  {
    // Declare parameters
    this->declare_parameter("arm_group_name", "arm");
    this->declare_parameter("gripper_action_name", "/gripper_controller/follow_joint_trajectory");
    this->declare_parameter("end_effector_link", "link6");

    // Get parameters
    arm_group_name_ = this->get_parameter("arm_group_name").as_string();
    gripper_action_name_ = this->get_parameter("gripper_action_name").as_string();
    end_effector_link_ = this->get_parameter("end_effector_link").as_string();

    // Initialize TF2 buffer and listener
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    RCLCPP_INFO(this->get_logger(), "Initializing MoveIt Control Node...");
    RCLCPP_INFO(this->get_logger(), "Arm group: %s", arm_group_name_.c_str());
    RCLCPP_INFO(this->get_logger(), "Gripper action: %s", gripper_action_name_.c_str());
    RCLCPP_INFO(this->get_logger(), "End effector link: %s", end_effector_link_.c_str());
  }

  void initialize()
  {
    // Initialize MoveGroupInterface after node is fully constructed
    RCLCPP_INFO(this->get_logger(), "Initializing MoveGroupInterface...");
    
    move_group_interface_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), arm_group_name_);
    move_group_interface_->setEndEffectorLink(end_effector_link_);
    move_group_interface_->setPlanningTime(5.0);
    
    RCLCPP_INFO(this->get_logger(), "MoveIt MoveGroupInterface initialized");

    // Initialize gripper action client
    gripper_action_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        this, gripper_action_name_);

    RCLCPP_INFO(this->get_logger(), "Waiting for gripper action server...");
    if (!gripper_action_client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_WARN(this->get_logger(), "Gripper action server not available");
    } else {
      RCLCPP_INFO(this->get_logger(), "Gripper action server connected");
    }

    // Create subscriber with QoS to keep only the latest message
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
    qos.best_effort();  // Use best effort delivery
    qos.durability_volatile();  // Don't keep messages for late joiners
    
    subscription_ = this->create_subscription<graspnet_msgs::msg::GraspPose>(
        "/graspnet/grasps", qos,
        std::bind(&MoveItControlNode::targetPoseCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Subscribed to /graspnet/grasps topic");
    RCLCPP_INFO(this->get_logger(), "MoveIt Control Node initialized and ready");
  }

private:
  void targetPoseCallback(const graspnet_msgs::msg::GraspPose::SharedPtr msg)
  {
    if (is_busy_) {
      RCLCPP_WARN(this->get_logger(), "Robot is busy, ignoring new command");
      return;
    }

    is_busy_ = true;
    
    // Start timing: message received
    auto time_received = std::chrono::high_resolution_clock::now();
    
    RCLCPP_INFO(this->get_logger(), "Received target pose command");
    // RCLCPP_INFO(this->get_logger(), "Position: [%.3f, %.3f, %.3f]",
    //             msg->target_pose.pose.position.x,
    //             msg->target_pose.pose.position.y,
    //             msg->target_pose.pose.position.z);
    RCLCPP_INFO(this->get_logger(), "Gripper width: %.3f m", msg->gripper_width);

    // Move arm to target pose
    bool success = moveArmToPose(msg->target_pose, time_received);

    if (success) {
      // Control gripper
      controlGripper(msg->gripper_width);

    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to plan or execute arm motion");
      is_busy_ = false;
    }
  }

  bool moveArmToPose(const geometry_msgs::msg::PoseStamped& target_pose,
                     const std::chrono::high_resolution_clock::time_point& time_received)
  {
    // Transform target_pose to base_link frame and print


    try {
      geometry_msgs::msg::PoseStamped pose_in_base_link;
      // Transform the pose to base_link frame
      pose_in_base_link = tf_buffer_->transform(target_pose, "base_link", tf2::durationFromSec(1.0));
      
      // Convert quaternion to euler angles (RPY)
      tf2::Quaternion quat(
        pose_in_base_link.pose.orientation.x,
        pose_in_base_link.pose.orientation.y,
        pose_in_base_link.pose.orientation.z,
        pose_in_base_link.pose.orientation.w
      );
      double roll, pitch, yaw;
      tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
      
      // Convert radians to degrees
      double roll_deg = roll * 180.0 / M_PI;
      double pitch_deg = pitch * 180.0 / M_PI;
      double yaw_deg = yaw * 180.0 / M_PI;
      
      RCLCPP_INFO(this->get_logger(), "Target pose in base_link frame:");
      RCLCPP_INFO(this->get_logger(), "  Position: [%.4f, %.4f, %.4f]",
                  pose_in_base_link.pose.position.x,
                  pose_in_base_link.pose.position.y,
                  pose_in_base_link.pose.position.z);
      RCLCPP_INFO(this->get_logger(), "  Orientation (RPY degrees): [%.2f, %.2f, %.2f]",
                  roll_deg, pitch_deg, yaw_deg);
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN(this->get_logger(), "Could not transform pose to base_link: %s", ex.what());
    }
    
    try {
      // Set target pose
      move_group_interface_->setPoseTarget(target_pose);

      // Plan
      auto time_start_planning = std::chrono::high_resolution_clock::now();
      RCLCPP_INFO(this->get_logger(), "Planning trajectory...");
      
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      auto plan_res = move_group_interface_->plan(plan);
      bool success = (plan_res == moveit::core::MoveItErrorCode::SUCCESS);

      auto time_planning_done = std::chrono::high_resolution_clock::now();
      auto planning_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
          time_planning_done - time_start_planning);
      
      RCLCPP_INFO(this->get_logger(), "Planning completed in %.3f ms", 
                  planning_duration.count() / 1000.0);

      if (!success) {
        RCLCPP_ERROR(this->get_logger(), "Planning failed");
        const auto msg = moveit::core::error_code_to_string(plan_res);
        RCLCPP_ERROR(this->get_logger(), "Planning failed: %s", msg.c_str());
        move_group_interface_->clearPoseTargets();
        return false;
      }

      // Execute
      RCLCPP_INFO(this->get_logger(), "Executing trajectory...");
      auto time_start_execution = std::chrono::high_resolution_clock::now();
      
      success = (move_group_interface_->execute(plan) == 
                 moveit::core::MoveItErrorCode::SUCCESS);

      auto time_execution_started = std::chrono::high_resolution_clock::now();
      
      // Calculate time from message received to motion start
      auto total_delay = std::chrono::duration_cast<std::chrono::milliseconds>(
          time_execution_started - time_received);
      
      auto execution_delay = std::chrono::duration_cast<std::chrono::milliseconds>(
          time_execution_started - time_start_execution);

      RCLCPP_INFO(this->get_logger(), "=== Timing Statistics ===");
      RCLCPP_INFO(this->get_logger(), "Total delay (received to motion start): %.3f ms", 
                  total_delay.count() / 1000.0);
      RCLCPP_INFO(this->get_logger(), "  - Planning time: %.3f ms", 
                  planning_duration.count() / 1000.0);
      RCLCPP_INFO(this->get_logger(), "  - Execution setup time: %.3f ms", 
                  execution_delay.count() / 1000.0);
      RCLCPP_INFO(this->get_logger(), "========================");

      move_group_interface_->clearPoseTargets();

      if (success) {
        RCLCPP_INFO(this->get_logger(), "Arm motion completed successfully");
        return true;
      } else {
        RCLCPP_ERROR(this->get_logger(), "Execution failed");
        return false;
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Error during arm motion: %s", e.what());
      move_group_interface_->clearPoseTargets();
      return false;
    }
  }

  void controlGripper(float width)
  {
    // Clamp width to valid range
    width = std::max(0.0f, std::min(0.07f, width));

    // Map input width (0-0.07) to joint value (0-0.035)
    float joint_value = width / 2.0f;

    RCLCPP_INFO(this->get_logger(), "Setting gripper width to %.3f m (joint7 = %.3f)",
                width, joint_value);

    // Create goal message
    auto goal_msg = FollowJointTrajectory::Goal();
    goal_msg.trajectory.joint_names = {"joint7"};

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {joint_value};
    point.time_from_start = rclcpp::Duration::from_seconds(1.0);

    goal_msg.trajectory.points.push_back(point);

    // Send goal
    RCLCPP_INFO(this->get_logger(), "Sending gripper command...");

    auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
    
    send_goal_options.goal_response_callback =
        [this](const GoalHandleFollowJointTrajectory::SharedPtr& goal_handle) {
          if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "Gripper goal rejected");
          } else {
            RCLCPP_INFO(this->get_logger(), "Gripper goal accepted");
          }
        };

    send_goal_options.result_callback =
        [this](const GoalHandleFollowJointTrajectory::WrappedResult& result) {
          switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
              RCLCPP_INFO(this->get_logger(), "Gripper motion completed");
              break;
            case rclcpp_action::ResultCode::ABORTED:
              RCLCPP_ERROR(this->get_logger(), "Gripper motion aborted");
              break;
            case rclcpp_action::ResultCode::CANCELED:
              RCLCPP_WARN(this->get_logger(), "Gripper motion canceled");
              break;
            default:
              RCLCPP_ERROR(this->get_logger(), "Unknown gripper motion result");
              break;
          }
        };

    gripper_action_client_->async_send_goal(goal_msg, send_goal_options);
  }

  // Parameters
  std::string arm_group_name_;
  std::string gripper_action_name_;
  std::string end_effector_link_;

  // MoveIt interface
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface_;

  // Action client
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr gripper_action_client_;

  // Subscriber
  rclcpp::Subscription<graspnet_msgs::msg::GraspPose>::SharedPtr subscription_;

  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // State
  bool is_busy_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<MoveItControlNode>();
  
  // Initialize MoveIt components after node is created
  node->initialize();
  
  rclcpp::spin(node);
  
  rclcpp::shutdown();
  return 0;
}
