#!/usr/bin/env python3
"""
发布 piper_moveit_control/msg/TargetPose 消息的Python脚本
对应C++ TestControlNode的功能
"""

import rclpy
from rclpy.node import Node
from piper_moveit_control.msg import TargetPose
from geometry_msgs.msg import PoseStamped
import time

class TestControlPython(Node):
    def __init__(self):
        super().__init__('test_control_python')
        
        # 声明参数（与C++版本一致）
        self.declare_parameter('target_x', 0.040)
        self.declare_parameter('target_y', 0.0)
        self.declare_parameter('target_z', 0.394)
        self.declare_parameter('gripper_width', 0.02)
        self.declare_parameter('frame_id', 'base_link')
        
        # 获取参数值
        self.target_x = self.get_parameter('target_x').value
        self.target_y = self.get_parameter('target_y').value
        self.target_z = self.get_parameter('target_z').value
        self.gripper_width = self.get_parameter('gripper_width').value
        self.frame_id = self.get_parameter('frame_id').value
        
        # 创建发布器
        self.publisher_ = self.create_publisher(TargetPose, 'target_pose', 10)
        
        self.get_logger().info('Python测试控制节点已初始化')
        self.get_logger().info(f'目标位置: [{self.target_x:.3f}, {self.target_y:.3f}, {self.target_z:.3f}]')
        self.get_logger().info(f'夹爪宽度: {self.gripper_width:.3f} m')
        self.get_logger().info(f'坐标系: {self.frame_id}')
        
        # 2秒后发送目标位姿（模拟C++版本的定时器）
        self.create_timer(2.0, self.send_target_pose)
        
    def send_target_pose(self):
        # 取消定时器（只执行一次）
        self.destroy_timer(self.timers)
        
        msg = TargetPose()
        
        # 设置目标位姿的头部信息
        msg.target_pose.header.stamp = self.get_clock().now().to_msg()
        msg.target_pose.header.frame_id = self.frame_id
        
        # 设置位置
        msg.target_pose.pose.position.x = self.target_x
        msg.target_pose.pose.position.y = self.target_y
        msg.target_pose.pose.position.z = self.target_z
        
        # 设置方向（与C++版本相同的四元数）
        # 这个四元数表示绕Y轴旋转约90度
        msg.target_pose.pose.orientation.x = 0.0
        msg.target_pose.pose.orientation.y = 0.676
        msg.target_pose.pose.orientation.z = 0.0
        msg.target_pose.pose.orientation.w = 0.737
        
        # 设置夹爪宽度
        msg.gripper_width = self.gripper_width
        
        self.get_logger().info('发布目标位姿...')
        self.publisher_.publish(msg)
        self.get_logger().info('命令发送成功!')
        self.get_logger().info('可按Ctrl+C关闭节点')

def main(args=None):
    rclpy.init(args=args)
    
    node = TestControlPython()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('节点被用户中断')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()