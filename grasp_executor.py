#!/usr/bin/env python3
"""
GraspNet to MoveIt Grasp Executor
接收 GraspNet 发布的抓取位姿，使用 MoveIt 执行抓取动作
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, Pose
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.action import MoveGroup
from control_msgs.action import FollowJointTrajectory
import tf2_ros
from tf2_geometry_msgs import do_transform_pose
import numpy as np
from scipy.spatial.transform import Rotation as R

# 如果使用 MoveIt Python API (推荐)
try:
    from moveit.planning import MoveItPy, PlanningComponent
    from moveit.core.robot_state import RobotState
    MOVEIT_PY_AVAILABLE = True
except ImportError:
    MOVEIT_PY_AVAILABLE = False
    print("Warning: moveit_py not available, using action client instead")


class GraspExecutor(Node):
    """从 GraspNet 接收抓取位姿并执行抓取"""
    
    def __init__(self):
        super().__init__('grasp_executor')
        
        # Parameters
        self.declare_parameter('grasp_topic', '/graspnet/grasp_pose')
        self.declare_parameter('planning_group', 'arm')
        self.declare_parameter('gripper_group', 'gripper')
        self.declare_parameter('end_effector_link', 'link6')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('pre_grasp_distance', 0.10)  # 抓取前距离 (m)
        self.declare_parameter('post_grasp_distance', 0.15)  # 抓取后提升距离 (m)
        self.declare_parameter('gripper_open_value', 0.035)  # 夹爪打开值
        self.declare_parameter('gripper_close_value', 0.0)   # 夹爪关闭值
        
        # Get parameters
        grasp_topic = self.get_parameter('grasp_topic').value
        self.planning_group = self.get_parameter('planning_group').value
        self.gripper_group = self.get_parameter('gripper_group').value
        self.end_effector_link = self.get_parameter('end_effector_link').value
        self.base_frame = self.get_parameter('base_frame').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.pre_grasp_distance = self.get_parameter('pre_grasp_distance').value
        self.post_grasp_distance = self.get_parameter('post_grasp_distance').value
        self.gripper_open = self.get_parameter('gripper_open_value').value
        self.gripper_close = self.get_parameter('gripper_close_value').value
        
        # TF listener for coordinate transformation
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Initialize MoveIt
        if MOVEIT_PY_AVAILABLE:
            self.moveit = MoveItPy(node_name="grasp_executor_moveit")
            self.arm = PlanningComponent(self.planning_group, self.moveit)
            self.gripper = PlanningComponent(self.gripper_group, self.moveit)
            self.get_logger().info("Using MoveIt Python API")
        else:
            # Fallback to action client
            self._move_group_client = ActionClient(
                self, MoveGroup, '/move_action'
            )
            self.get_logger().info("Using MoveGroup Action Client")
        
        # Gripper action client
        self._gripper_client = ActionClient(
            self, FollowJointTrajectory, 
            '/gripper_controller/follow_joint_trajectory'
        )
        
        # Subscribe to grasp poses from GraspNet
        self.grasp_sub = self.create_subscription(
            PoseStamped,
            grasp_topic,
            self.grasp_callback,
            10
        )
        
        self.get_logger().info(f"Grasp Executor initialized")
        self.get_logger().info(f"Listening for grasp poses on: {grasp_topic}")
        self.get_logger().info(f"Planning group: {self.planning_group}")
        self.get_logger().info(f"End effector: {self.end_effector_link}")
    
    def grasp_callback(self, grasp_pose_msg: PoseStamped):
        """
        接收 GraspNet 发布的抓取位姿
        
        Args:
            grasp_pose_msg: 抓取位姿 (PoseStamped)
                - position: 抓取点的 3D 位置
                - orientation: 抓取方向 (四元数)
                - frame_id: 坐标系 (通常是 camera_link)
        """
        self.get_logger().info("=" * 60)
        self.get_logger().info("Received grasp pose from GraspNet")
        self.get_logger().info(f"Frame: {grasp_pose_msg.header.frame_id}")
        self.get_logger().info(f"Position: [{grasp_pose_msg.pose.position.x:.3f}, "
                              f"{grasp_pose_msg.pose.position.y:.3f}, "
                              f"{grasp_pose_msg.pose.position.z:.3f}]")
        
        # Execute grasp sequence
        success = self.execute_grasp_sequence(grasp_pose_msg)
        
        if success:
            self.get_logger().info("✅ Grasp execution completed successfully!")
        else:
            self.get_logger().error("❌ Grasp execution failed!")
        
        self.get_logger().info("=" * 60)
    
    def execute_grasp_sequence(self, grasp_pose: PoseStamped) -> bool:
        """
        执行完整的抓取序列
        
        流程:
        1. 坐标系转换 (camera_link → base_link)
        2. 移动到 home 位置
        3. 打开夹爪
        4. 移动到 pre-grasp 位姿 (抓取前)
        5. 移动到 grasp 位姿 (抓取)
        6. 关闭夹爪
        7. 移动到 post-grasp 位姿 (提升物体)
        8. 移动到 place 位置 (可选)
        
        Args:
            grasp_pose: GraspNet 提供的抓取位姿
            
        Returns:
            bool: 执行是否成功
        """
        
        # Step 1: Transform to base frame
        self.get_logger().info("Step 1: Transforming grasp pose to base frame...")
        grasp_pose_base = self.transform_pose(grasp_pose, self.base_frame)
        if grasp_pose_base is None:
            self.get_logger().error("Failed to transform pose")
            return False
        
        # Step 2: Move to home position (optional)
        self.get_logger().info("Step 2: Moving to home position...")
        if not self.move_to_named_target("zero"):
            self.get_logger().warn("Failed to move to home, continuing anyway...")
        
        # Step 3: Open gripper
        self.get_logger().info("Step 3: Opening gripper...")
        if not self.control_gripper(self.gripper_open):
            self.get_logger().error("Failed to open gripper")
            return False
        
        # Step 4: Move to pre-grasp pose
        self.get_logger().info("Step 4: Moving to pre-grasp pose...")
        pre_grasp_pose = self.compute_pre_grasp_pose(grasp_pose_base)
        if not self.move_to_pose(pre_grasp_pose):
            self.get_logger().error("Failed to reach pre-grasp pose")
            return False
        
        # Step 5: Move to grasp pose
        self.get_logger().info("Step 5: Moving to grasp pose...")
        if not self.move_to_pose(grasp_pose_base.pose):
            self.get_logger().error("Failed to reach grasp pose")
            return False
        
        # Step 6: Close gripper
        self.get_logger().info("Step 6: Closing gripper...")
        if not self.control_gripper(self.gripper_close):
            self.get_logger().error("Failed to close gripper")
            return False
        
        # Step 7: Lift object (post-grasp)
        self.get_logger().info("Step 7: Lifting object...")
        post_grasp_pose = self.compute_post_grasp_pose(grasp_pose_base)
        if not self.move_to_pose(post_grasp_pose):
            self.get_logger().error("Failed to lift object")
            return False
        
        self.get_logger().info("Grasp sequence completed!")
        return True
    
    def transform_pose(self, pose_stamped: PoseStamped, target_frame: str) -> PoseStamped:
        """
        将位姿从一个坐标系转换到另一个坐标系
        
        Args:
            pose_stamped: 输入位姿
            target_frame: 目标坐标系
            
        Returns:
            转换后的位姿
        """
        try:
            # Wait for transform
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                pose_stamped.header.frame_id,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=2.0)
            )
            
            # Transform pose
            transformed_pose = do_transform_pose(pose_stamped, transform)
            
            self.get_logger().info(f"Transformed pose from {pose_stamped.header.frame_id} "
                                  f"to {target_frame}")
            self.get_logger().info(f"New position: [{transformed_pose.pose.position.x:.3f}, "
                                  f"{transformed_pose.pose.position.y:.3f}, "
                                  f"{transformed_pose.pose.position.z:.3f}]")
            
            return transformed_pose
            
        except Exception as e:
            self.get_logger().error(f"Transform failed: {str(e)}")
            return None
    
    def compute_pre_grasp_pose(self, grasp_pose: PoseStamped) -> Pose:
        """
        计算 pre-grasp 位姿 (在抓取位姿上方)
        
        Args:
            grasp_pose: 抓取位姿
            
        Returns:
            Pre-grasp 位姿
        """
        pre_grasp = Pose()
        pre_grasp.position.x = grasp_pose.pose.position.x
        pre_grasp.position.y = grasp_pose.pose.position.y
        pre_grasp.position.z = grasp_pose.pose.position.z + self.pre_grasp_distance
        pre_grasp.orientation = grasp_pose.pose.orientation
        
        return pre_grasp
    
    def compute_post_grasp_pose(self, grasp_pose: PoseStamped) -> Pose:
        """
        计算 post-grasp 位姿 (抓取后提升)
        
        Args:
            grasp_pose: 抓取位姿
            
        Returns:
            Post-grasp 位姿
        """
        post_grasp = Pose()
        post_grasp.position.x = grasp_pose.pose.position.x
        post_grasp.position.y = grasp_pose.pose.position.y
        post_grasp.position.z = grasp_pose.pose.position.z + self.post_grasp_distance
        post_grasp.orientation = grasp_pose.pose.orientation
        
        return post_grasp
    
    def move_to_named_target(self, target_name: str) -> bool:
        """
        移动到预定义的命名位置 (如 "zero", "home")
        
        Args:
            target_name: 目标名称 (在 SRDF 中定义)
            
        Returns:
            bool: 是否成功
        """
        if MOVEIT_PY_AVAILABLE:
            self.arm.set_goal_state(configuration_name=target_name)
            plan_result = self.arm.plan()
            
            if plan_result:
                self.get_logger().info(f"Planning to '{target_name}' succeeded")
                robot_trajectory = plan_result.trajectory
                self.arm.execute()
                return True
            else:
                self.get_logger().error(f"Planning to '{target_name}' failed")
                return False
        else:
            # Use action client
            self.get_logger().warn("Named targets not implemented for action client")
            return True
    
    def move_to_pose(self, target_pose: Pose) -> bool:
        """
        移动到目标位姿
        
        这是核心函数，展示了 MoveIt 的完整流程:
        1. 设置目标位姿
        2. 调用运动规划
        3. 执行轨迹
        
        Args:
            target_pose: 目标位姿 (Pose)
            
        Returns:
            bool: 是否成功
        """
        if MOVEIT_PY_AVAILABLE:
            # Set pose target
            self.arm.set_goal_state(
                pose_stamped_msg=PoseStamped(
                    header=Header(frame_id=self.base_frame),
                    pose=target_pose
                ),
                pose_link=self.end_effector_link
            )
            
            # Plan
            self.get_logger().info("Planning trajectory...")
            plan_result = self.arm.plan()
            
            if not plan_result:
                self.get_logger().error("Planning failed!")
                return False
            
            self.get_logger().info("Planning succeeded! Executing...")
            
            # Execute
            self.arm.execute()
            
            self.get_logger().info("Execution completed")
            return True
            
        else:
            self.get_logger().error("MoveIt Python API not available")
            return False
    
    def control_gripper(self, position: float) -> bool:
        """
        控制夹爪
        
        Args:
            position: 夹爪位置 (0.0 = 关闭, 0.035 = 打开)
            
        Returns:
            bool: 是否成功
        """
        if MOVEIT_PY_AVAILABLE:
            # Set joint target for gripper
            self.gripper.set_goal_state(
                joint_state={
                    'joint7': position  # 夹爪关节名称
                }
            )
            
            plan_result = self.gripper.plan()
            if plan_result:
                self.gripper.execute()
                self.get_logger().info(f"Gripper moved to {position:.3f}")
                return True
            else:
                self.get_logger().error("Gripper planning failed")
                return False
        else:
            # Use gripper action client
            goal = FollowJointTrajectory.Goal()
            # ... 构建 trajectory
            self._gripper_client.send_goal_async(goal)
            return True


def main(args=None):
    rclpy.init(args=args)
    
    grasp_executor = GraspExecutor()
    
    try:
        rclpy.spin(grasp_executor)
    except KeyboardInterrupt:
        pass
    finally:
        grasp_executor.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()