#!/usr/bin/env python3
"""
数据桥接测试节点
功能：测试相机数据流，验证图像转换是否正常
输入：彩色图像 (/camera/color/image_raw)
输出：控制台日志 (图像尺寸和中心像素值)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

class DataBridgeNode(Node):
    """数据桥接测试节点"""
    
    def __init__(self):
        super().__init__('data_bridge_node')
        
        self.bridge = CvBridge()
        
        # 订阅彩色图像
        self.color_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.color_image_callback,
            10
        )
        
        self.get_logger().info('数据桥接节点已启动')
        self.get_logger().info('等待相机图像数据...')

    def color_image_callback(self, msg):
        """图像回调函数: 测试图像转换"""
        try:
            # ROS图像消息转OpenCV格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # 获取图像信息
            height, width, channels = cv_image.shape
            
            # 获取中心像素值 (测试用)
            center_b, center_g, center_r = cv_image[int(height/2), int(width/2)]
            
            # 限流输出 (每秒一次，避免刷屏)
            self.get_logger().info(
                f'图像尺寸: {width}x{height}x{channels} | '
                f'中心像素BGR: ({center_b}, {center_g}, {center_r})',
                throttle_duration_sec=1.0 
            )

        except CvBridgeError as e:
            self.get_logger().error(f'图像转换错误: {e}')

def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    node = DataBridgeNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('节点被用户停止')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()