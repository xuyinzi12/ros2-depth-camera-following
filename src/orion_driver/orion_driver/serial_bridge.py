#!/usr/bin/env python3
"""
串口通信驱动节点
功能：连接ROS2与STM32下位机，实现双向数据通信
下行：速度指令 (ROS2 → STM32)
上行：传感器数据 (STM32 → ROS2)
通信协议：
  下行: $v,w# (v:线速度m/s, w:角速度rad/s)
  上行: $DAT,tickL,tickR,ax,ay,az,gx,gy,gz#
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

import serial
import math

class CarBridge(Node):
    """串口桥接节点"""
    
    def __init__(self):
        super().__init__('serial_bridge')
        
        # 1. 参数声明
        self.declare_parameter('port', '/dev/ttyACM0')      # 串口设备
        self.declare_parameter('baudrate', 115200)          # 波特率
        self.declare_parameter('counts_per_meter', 11005.0) # 编码器每米脉冲数
        self.declare_parameter('wheel_track', 0.095)        # 轮距 (米)
        self.declare_parameter('base_frame', 'base_link')   # 小车基座坐标系
        self.declare_parameter('odom_frame', 'odom')        # 里程计坐标系
        self.declare_parameter('imu_frame', 'imu_link')     # IMU坐标系

        # 获取参数值
        self._port = self.get_parameter('port').value
        self._baud = self.get_parameter('baudrate').value
        self._cpm = self.get_parameter('counts_per_meter').value
        self._track = self.get_parameter('wheel_track').value
        self._base_frame = self.get_parameter('base_frame').value
        self._odom_frame = self.get_parameter('odom_frame').value
        self._imu_frame = self.get_parameter('imu_frame').value

        self.get_logger().info(f'启动串口驱动 | 端口: {self._port} | CPM: {self._cpm} | 轮距: {self._track}')

        # 2. 串口连接
        try:
            self.ser = serial.Serial(
                port=self._port,
                baudrate=self._baud,
                timeout=0.02,      # 非阻塞读取
                write_timeout=0.02
            )
            self.get_logger().info(f'串口连接成功: {self._port}')
        except serial.SerialException as e:
            self.get_logger().fatal(f'无法打开串口: {e}')
            raise e

        # 3. ROS2话题接口
        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)      # 里程计
        self.pub_imu = self.create_publisher(Imu, 'imu/data', 10)        # IMU数据
        self.tf_broadcaster = TransformBroadcaster(self)                 # TF变换
        self.create_subscription(Twist, 'cmd_vel', self.cmd_callback, 10) # 速度指令
        self.create_timer(0.1, self.read_serial_loop)                    # 串口读取定时器

        # 4. 状态变量
        self.x = 0.0      # X位置 (米)
        self.y = 0.0      # Y位置 (米)
        self.th = 0.0     # 航向角 (弧度)
        self.last_time = self.get_clock().now()

    def cmd_callback(self, msg: Twist):
        """速度指令回调: 将Twist消息转换为串口协议并发送"""
        if not self.ser or not self.ser.is_open:
            return

        try:
            # 协议格式: $v,w# (v:线速度m/s, w:角速度rad/s)
            cmd_str = f"${msg.linear.x:.2f},{msg.angular.z:.2f}#\n"
            self.ser.write(cmd_str.encode('utf-8'))
        except Exception as e:
            self.get_logger().warn(f'串口写入失败: {e}')

    def read_serial_loop(self):
        """定时读取串口数据"""
        if not self.ser or not self.ser.is_open:
            return

        try:
            # 读取所有可用数据
            while self.ser.in_waiting > 0:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                
                # 校验数据帧格式: $DAT开头，#结尾
                if line.startswith('$DAT') and line.endswith('#'):
                    self.parse_and_publish(line)
                    
        except Exception as e:
            self.get_logger().warn(f'串口读取异常: {e}')

    def parse_and_publish(self, data_str: str):
        """解析传感器数据并发布ROS话题"""
        try:
            # 去除协议头尾: $DAT和#
            content = data_str[5:-1]
            parts = content.split(',')

            if len(parts) < 8:
                self.get_logger().warn('接收到不完整的数据帧')
                return

            # 1. 数据解析
            d_tick_l = float(parts[0])  # 左轮编码器增量
            d_tick_r = float(parts[1])  # 右轮编码器增量
            ax, ay, az = float(parts[2]), float(parts[3]), float(parts[4])  # 加速度 (m/s²)
            gx, gy, gz = float(parts[5]), float(parts[6]), float(parts[7])  # 角速度 (rad/s)

            # 2. 里程计计算
            current_time = self.get_clock().now()
            dt = (current_time - self.last_time).nanoseconds / 1e9
            self.last_time = current_time

            # 编码器脉冲转距离
            dist_l = d_tick_l / self._cpm  # 左轮移动距离 (米)
            dist_r = d_tick_r / self._cpm  # 右轮移动距离 (米)
            
            # 差速模型计算
            dist_center = (dist_l + dist_r) / 2.0      # 中心移动距离
            dist_theta = (dist_r - dist_l) / self._track  # 角度变化

            if dt > 0:
                # 更新位置和角度
                self.th += dist_theta
                self.x += dist_center * math.cos(self.th)
                self.y += dist_center * math.sin(self.th)

                # 计算瞬时速度
                vx = dist_center / dt      # 线速度
                vth = dist_theta / dt      # 角速度

                # 3. 发布TF变换 (odom → base_link)
                q = self.euler_to_quaternion(0, 0, self.th)
                
                t = TransformStamped()
                t.header.stamp = current_time.to_msg()
                t.header.frame_id = self._odom_frame
                t.child_frame_id = self._base_frame
                t.transform.translation.x = self.x
                t.transform.translation.y = self.y
                t.transform.translation.z = 0.0
                t.transform.rotation = q
                self.tf_broadcaster.sendTransform(t)

                # 4. 发布里程计话题
                odom = Odometry()
                odom.header.stamp = current_time.to_msg()
                odom.header.frame_id = self._odom_frame
                odom.child_frame_id = self._base_frame

                # 位置
                odom.pose.pose.position.x = self.x
                odom.pose.pose.position.y = self.y
                odom.pose.pose.position.z = 0.0
                odom.pose.pose.orientation = q

                # 速度
                odom.twist.twist.linear.x = vx
                odom.twist.twist.angular.z = vth
                
                # 协方差 (简化设置)
                odom.pose.covariance[0] = 0.01   # x
                odom.pose.covariance[7] = 0.01   # y
                odom.pose.covariance[35] = 0.03  # theta
                
                self.pub_odom.publish(odom)

                # 5. 发布IMU数据
                imu_msg = Imu()
                imu_msg.header.stamp = current_time.to_msg()
                imu_msg.header.frame_id = self._imu_frame
                
                imu_msg.linear_acceleration.x = ax
                imu_msg.linear_acceleration.y = ay
                imu_msg.linear_acceleration.z = az
                
                imu_msg.angular_velocity.x = gx
                imu_msg.angular_velocity.y = gy
                imu_msg.angular_velocity.z = gz
                
                imu_msg.orientation_covariance[0] = -1  # 无方向数据
                self.pub_imu.publish(imu_msg)

        except ValueError as e:
            self.get_logger().warn(f'数据解析错误: {e}, 原始数据: {data_str}')
        except Exception as e:
            self.get_logger().error(f'未知错误: {e}')

    @staticmethod
    def euler_to_quaternion(roll, pitch, yaw):
        """欧拉角转四元数 (仅使用yaw，roll和pitch设为0)"""
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return Quaternion(x=qx, y=qy, z=qz, w=qw)

    def destroy_node(self):
        """节点销毁: 发送停车指令并关闭串口"""
        if self.ser and self.ser.is_open:
            try:
                self.get_logger().info('关闭驱动，发送停车指令...')
                self.ser.write(b'$0.0,0.0#\n')
                self.ser.close()
            except:
                pass
        super().destroy_node()


def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    node = CarBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()