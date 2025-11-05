#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation

class DynamicTFPublisher(Node):
    def __init__(self):
        super().__init__('dynamic_tf_publisher')
        self.tf_broadcaster = TransformBroadcaster(self)
        # 每10ms发布一次（100Hz），确保时间戳足够新
        self.timer = self.create_timer(0.01, self.publish_all_tfs)
        
        # ===== 可调整参数 =====
        # 相机相对于base_link的位置 (单位: 米)
        self.camera_pos = [-0.105, 0.245, 0.387]  # [x, y, z]
        
        # 相机的姿态角度 (单位: 度)
        # 根据实际情况调整这些角度
        self.camera_rpy = [0.0, 90.0, 0.0]  # [roll, pitch, yaw]
        
        # camera_link的坐标系转换
        # 如果点云方向不对，尝试调整这些角度
        self.camera_link_rpy = [-90.0, 0.0, -90.0]  # [roll, pitch, yaw]
        
        self.get_logger().info(f'Camera position: {self.camera_pos}')
        self.get_logger().info(f'Camera RPY: {self.camera_rpy}')
        self.get_logger().info(f'Camera_link RPY: {self.camera_link_rpy}')
    
    def euler_to_quaternion(self, roll, pitch, yaw):
        """
        Convert Euler angles (in degrees) to quaternion using scipy
        Parameters:
            roll: rotation around x-axis (degrees)
            pitch: rotation around y-axis (degrees)
            yaw: rotation around z-axis (degrees)
        Returns:
            quaternion [x, y, z, w]
        """
        # 使用scipy的Rotation类进行转换（XYZ顺序，即roll-pitch-yaw）
        r = Rotation.from_euler('xyz', [roll, pitch, yaw], degrees=True)
        quat = r.as_quat()  # 返回 [x, y, z, w] 格式
        return quat
        
    def publish_all_tfs(self):
        """
        同时发布所有TF变换，使用相同的时间戳
        """
        # 获取当前时间戳（所有TF使用同一个时间戳）
        now = self.get_clock().now().to_msg()
        
        # ========== 第一步：base_link -> fake_link（相机的物理安装位置） ==========
        t_fake = TransformStamped()
        t_fake.header.stamp = now
        t_fake.header.frame_id = 'base_link'
        t_fake.child_frame_id = 'fake_link'
        
        # 设置位置 (从类属性读取)
        t_fake.transform.translation.x = self.camera_pos[0]
        t_fake.transform.translation.y = self.camera_pos[1]
        t_fake.transform.translation.z = self.camera_pos[2]
        
        # 设置旋转（从类属性读取，欧拉角转四元数）
        quat = self.euler_to_quaternion(
            self.camera_rpy[0], 
            self.camera_rpy[1], 
            self.camera_rpy[2]
        )
        t_fake.transform.rotation.x = quat[0]
        t_fake.transform.rotation.y = quat[1]
        t_fake.transform.rotation.z = quat[2]
        t_fake.transform.rotation.w = quat[3]
        
        # ========== 第二步：fake_link -> camera_link（标准坐标系转换） ==========
        t_camera = TransformStamped()
        t_camera.header.stamp = now
        t_camera.header.frame_id = 'fake_link'
        t_camera.child_frame_id = 'camera_color_optical_frame'
        # t_camera.child_frame_id = 'camera_link'
        
        # 设置位置（无平移）
        t_camera.transform.translation.x = 0.0
        t_camera.transform.translation.y = 0.0
        t_camera.transform.translation.z = 0.0
        
        # 设置旋转（从类属性读取，欧拉角转四元数）
        quat = self.euler_to_quaternion(
            self.camera_link_rpy[0], 
            self.camera_link_rpy[1], 
            self.camera_link_rpy[2]
        )
        t_camera.transform.rotation.x = quat[0]
        t_camera.transform.rotation.y = quat[1]
        t_camera.transform.rotation.z = quat[2]
        t_camera.transform.rotation.w = quat[3]

        # ========== 新增：camera_color_frame -> camera_color_optical_frame（固定旋转，零平移） ==========
        t_cc = TransformStamped()
        t_cc.header.stamp = now
        t_cc.header.frame_id = 'camera_color_frame'
        t_cc.child_frame_id = 'camera_color_optical_frame'

        # 零平移
        t_cc.transform.translation.x = 0.0
        t_cc.transform.translation.y = 0.0
        t_cc.transform.translation.z = 0.0

        # 常用的光学系固定旋转：绕 X 轴 +90 度（将“Y向上”转为“Y向下”，Z 保持“向前”）
        qx, qy, qz, qw = self.euler_to_quaternion(90.0, 0.0, 0.0)  # xyz 顺序，单位：度
        t_cc.transform.rotation.x = qx
        t_cc.transform.rotation.y = qy
        t_cc.transform.rotation.z = qz
        t_cc.transform.rotation.w = qw
 
        # 一次性发布所有变换
        self.tf_broadcaster.sendTransform([t_fake, t_camera])

def main():
    rclpy.init()
    node = DynamicTFPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
