#!/usr/bin/env python3
"""
PID跟随控制节点
功能：根据目标位置计算控制指令，实现人体跟随
输入：目标坐标 (/vision/target_point) - Point消息
输出：速度指令 (/cmd_vel) - Twist消息
特点：定时发布机制，避免串口堵塞，包含安全超时停车
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist

class PoseTrackerNode(Node):
    """PID跟随控制节点"""
    
    def __init__(self):
        super().__init__('pose_tracker_node')
        
        # 1. 声明PID控制参数
        self.declare_parameter('target_dist_mm', 1200.0)   # 目标跟随距离 (毫米)
        self.declare_parameter('kp_linear', 0.0008)        # 线性PID系数
        self.declare_parameter('kp_angular', 0.003)        # 角度PID系数
        self.declare_parameter('max_linear', 0.4)          # 最大线速度 (米/秒)
        
        # 2. 状态变量
        self.current_cmd = Twist()          # 当前速度指令缓存
        self.last_msg_time = self.get_clock().now()  # 最后收到目标的时间
        
        # 3. 订阅与发布
        # 订阅目标坐标
        self.target_sub = self.create_subscription(
            Point, 
            '/vision/target_point', 
            self.control_callback, 
            10
        )
        
        # 发布速度指令
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # 4. 定时器
        # 定时器A: 固定20Hz发布速度指令 (避免串口堵塞)
        self.publish_timer = self.create_timer(0.05, self.publish_cmd_callback)
        
        # 定时器B: 安全检查定时器 (0.1秒检查一次)
        self.safety_timer = self.create_timer(0.1, self.safety_check_callback)
        
        self.get_logger().info('PID控制节点已初始化 (20Hz控制循环)')

    def control_callback(self, msg: Point):
        """
        控制回调函数：根据目标位置计算速度指令
        
        注意：这里只计算速度，不直接发布，实现计算与发布的解耦
        这样可以避免YOLO检测频率(可能不稳定)影响底盘控制频率
        """
        # 更新最后收到消息的时间
        self.last_msg_time = self.get_clock().now()
        
        # 创建新的速度指令
        new_cmd = Twist()
        
        # 获取控制参数
        target_z = self.get_parameter('target_dist_mm').value  # 目标距离
        kp_l = self.get_parameter('kp_linear').value          # 线性比例系数
        max_l = self.get_parameter('max_linear').value        # 最大线速度
        
        # 线速度计算 (基于深度误差)
        if msg.z > 0:  # 有效的深度值
            error_z = msg.z - target_z  # 深度误差 (当前距离 - 目标距离)
            
            # 死区控制: 误差小于10cm时不调整距离
            if abs(error_z) > 100:  # 100mm = 10cm
                v_x = error_z * kp_l  # P控制: 速度 = 误差 × 比例系数
                # 速度限幅
                new_cmd.linear.x = max(-max_l, min(max_l, v_x))

        # 角速度计算 (基于横向位置误差)
        # 假设图像中心x坐标为320，计算横向偏差
        error_x = 320 - msg.x  # 目标x坐标与图像中心的偏差
        new_cmd.angular.z = error_x * self.get_parameter('kp_angular').value
        
        # 更新缓存的速度指令
        self.current_cmd = new_cmd

    def publish_cmd_callback(self):
        """
        定时发布回调函数：固定频率发布速度指令
        
        无论是否检测到目标，都以固定频率发布指令
        这样可以保证串口驱动稳定运行，避免超时错误
        """
        self.cmd_pub.publish(self.current_cmd)

    def safety_check_callback(self):
        """
        安全检查回调函数：超时停车保护
        
        如果超过0.5秒没有收到目标坐标，清空速度指令
        防止小车在失去目标后继续运动
        """
        # 计算时间差 (秒)
        time_diff = (self.get_clock().now() - self.last_msg_time).nanoseconds / 1e9
        
        if time_diff > 0.5:  # 超时0.5��
            # 清空速度指令 (停车)
            self.current_cmd = Twist()
            # 注意：publish_timer会继续发布零速度指令，实现安全停车


def main(args=None):
    """主函数: 初始化并运行节点"""
    rclpy.init(args=args)
    node = PoseTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()