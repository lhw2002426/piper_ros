#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener
import tf_transformations
from rclpy.qos import QoSProfile
from tf2_geometry_msgs import do_transform_pose
from dataclasses import dataclass
from rclpy.duration import Duration
from rclpy.time import Time
from graspnet_msgs.msg import GraspPose

# ----------------- 自定义 pos_cmd 消息 -----------------
from std_msgs.msg import Float64MultiArray  # 临时替代，如果有自定义消息可换成真正的

# 如果你有自定义消息定义如下字段：
# float64 x, y, z, roll, pitch, yaw, gripper
# int32 mode1, mode2
# 那么可改为：
# from your_pkg_name.msg import PosCmd

# ----------------- 节点定义 -----------------
class GraspToBaseNode(Node):
    def __init__(self):
        super().__init__('grasp_to_base')

        qos = QoSProfile(depth=10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 订阅 graspnet 输出
        self.subscription = self.create_subscription(
            GraspPose,
            '/graspnet/grasps',
            self.grasp_callback,
            qos)

        # 发布 pos_cmd
        self.publisher = self.create_publisher(Float64MultiArray, '/pos_cmd', 10)

        self.get_logger().info('✅ Grasp-to-Base converter node started')

    def grasp_callback(self, msg):
        print(msg)
        source_frame = msg.target_pose.header.frame_id
        target_frame = 'base_link'

        try:
            # 等待TF可用
            if not self.tf_buffer.can_transform(target_frame, source_frame, rclpy.time.Time(), timeout=Duration(seconds=1.0)):
                self.get_logger().warn(f'⚠️ Transform from {source_frame} to {target_frame} not available')
                return

            transform = self.tf_buffer.lookup_transform(target_frame, source_frame, rclpy.time.Time())
            print("target pos",msg.target_pose)
            transformed_pose = do_transform_pose(msg.target_pose.pose, transform)
            print("transformed pos",transformed_pose)

            # 提取位置
            x = transformed_pose.position.x
            y = transformed_pose.position.y
            z = transformed_pose.position.z

            # 四元数转欧拉角
            quat = transformed_pose.orientation
            print("quat:",quat)
            roll, pitch, yaw = tf_transformations.euler_from_quaternion(
                [quat.x, quat.y, quat.z, quat.w]
            )

            # 构建 pos_cmd 消息
            cmd_msg = Float64MultiArray()
            # 顺序: x,y,z,roll,pitch,yaw,gripper,mode1,mode2
            cmd_msg.data = [x, y, z, roll, pitch, yaw, msg.gripper_width, 0, 0]

            self.publisher.publish(cmd_msg)

            self.get_logger().info(
                f'📦 Published to /pos_cmd:\n'
                f'  Pos: ({x:.3f}, {y:.3f}, {z:.3f})\n'
                f'  RPY: ({roll:.3f}, {pitch:.3f}, {yaw:.3f})'
            )

        except Exception as e:
            self.get_logger().error(f'❌ TF transform failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = GraspToBaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
