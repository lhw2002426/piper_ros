#!/usr/bin/env python3
"""
Monitor tracking error between target and actual joint positions
监控目标关节位置与实际关节位置的误差
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np


class TrackingErrorMonitor(Node):
    """监控关节跟踪误差"""
    
    def __init__(self):
        super().__init__('tracking_error_monitor')
        
        # 订阅目标关节角度和实际关节角度
        self.create_subscription(
            JointState, 
            '/joint_ctrl',  # 目标位置
            self.target_callback, 
            10
        )
        self.create_subscription(
            JointState, 
            '/joint_states_single',  # 实际位置
            self.actual_callback, 
            10
        )
        
        self.target_positions = None
        self.actual_positions = None
        
        # 创建定时器，每秒计算一次误差
        self.create_timer(1.0, self.compute_error)
        
        # 误差阈值 (弧度)
        self.error_threshold = 0.1  # ~5.7度
        
    def target_callback(self, msg):
        """接收目标关节角度"""
        self.target_positions = np.array(msg.position[:6])  # 只取前6个关节
        
    def actual_callback(self, msg):
        """接收实际关节角度"""
        self.actual_positions = np.array(msg.position[:6])
        
    def compute_error(self):
        """计算并显示跟踪误差"""
        if self.target_positions is None or self.actual_positions is None:
            self.get_logger().warn('等待数据...')
            return
        
        # 计算误差
        errors = self.target_positions - self.actual_positions
        
        # 计算各种指标
        max_error = np.max(np.abs(errors))
        rms_error = np.sqrt(np.mean(errors**2))
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('关节跟踪误差分析:')
        self.get_logger().info('-' * 60)
        
        for i, error in enumerate(errors):
            error_deg = np.degrees(error)
            status = '✓' if abs(error) < self.error_threshold else '⚠ 警告'
            self.get_logger().info(
                f'Joint {i+1}: 误差 = {error:+.4f} rad ({error_deg:+.2f}°) {status}'
            )
        
        self.get_logger().info('-' * 60)
        self.get_logger().info(f'最大误差: {max_error:.4f} rad ({np.degrees(max_error):.2f}°)')
        self.get_logger().info(f'RMS误差: {rms_error:.4f} rad ({np.degrees(rms_error):.2f}°)')
        
        # 检查是否有问题
        if max_error > self.error_threshold:
            self.get_logger().error(
                f'⚠️  跟踪误差过大！可能存在控制问题！'
            )
        else:
            self.get_logger().info('✓ 跟踪性能良好')
        
        self.get_logger().info('=' * 60)


def main(args=None):
    rclpy.init(args=args)
    monitor = TrackingErrorMonitor()
    
    try:
        rclpy.spin(monitor)
    except KeyboardInterrupt:
        pass
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

