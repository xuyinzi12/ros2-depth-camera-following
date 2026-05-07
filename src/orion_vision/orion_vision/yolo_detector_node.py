#!/usr/bin/env python3
"""
YOLO目标检测节点
功能：使用YOLOv8模型检测人体，并计算目标在图像中的位置和深度
输入：彩色图像 (/camera/color/image_raw) 和深度图像 (/camera/depth/image_raw)
输出：目标坐标 (/vision/target_point) - Point消息 (x: 像素横坐标, y: 像素纵坐标, z: 深度值mm)
"""

import os
import rclpy
import cv2
import numpy as np
import onnxruntime as ort
import message_filters
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
from typing import Tuple, Optional

class YoloEngine:
    """YOLO推理引擎封装类"""
    
    def __init__(self, model_path: str):
        """初始化ONNX推理会话"""
        # 使用CPU执行提供者
        self.session = ort.InferenceSession(model_path, providers=['CPUExecutionProvider'])
        # 获取输入张量名称 (YOLOv8 ONNX模型通常为'images')
        self.input_name = self.session.get_inputs()[0].name

    def detect(self, frame: np.ndarray) -> Optional[Tuple[int, int, float, int, int]]:
        """
        执行目标检测
        
        参数:
            frame: 输入BGR图像 (numpy数组)
            
        返回:
            (cx, cy, confidence, width, height) 或 None
            cx, cy: 目标中心像素坐标
            confidence: 检测置信度 (0-1)
            width, height: 目标框宽高 (像素)
        """
        # 获取原始图像尺寸
        orig_h, orig_w = frame.shape[:2]
        
        # 1. 图像预处理
        # 缩放到640x640 (YOLOv8标准输入尺寸)
        blob = cv2.resize(frame, (640, 640))
        # BGR转RGB，归一化到0-1
        blob = cv2.cvtColor(blob, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        # 维度变换: (H,W,C) -> (C,H,W) -> (1,C,H,W)
        blob = blob.transpose(2, 0, 1)[np.newaxis, :]
        
        # 2. 执行推理
        outputs = self.session.run(None, {self.input_name: blob})
        
        # 3. 后处理
        # YOLOv8输出格式: (1, 84, 8400) -> 转置为 (8400, 84)
        preds = outputs[0][0].T
        
        # 4. 置信度过滤 (阈值0.5)
        mask = preds[:, 4] > 0.5
        if not np.any(mask):
            return None  # 未检测到目标
        
        # 5. 选择置信度最高的检测结果
        best_idx = np.argmax(preds[mask, 4])
        xc, yc, w, h = preds[mask][best_idx, 0:4]
        
        # 6. 坐标映射回原始图像尺寸
        scale_x = orig_w / 640.0
        scale_y = orig_h / 640.0
        
        return (
            int(xc * scale_x),      # 中心x坐标
            int(yc * scale_y),      # 中心y坐标
            preds[mask][best_idx, 4],  # 置信度
            int(w * scale_x),       # 框宽度
            int(h * scale_y)        # 框高度
        )


class YoloDetectorNode(Node):
    """YOLO检测ROS2节点"""
    
    def __init__(self):
        super().__init__('yolo_detector_node')
        self.bridge = CvBridge()
        
        # 调试模式开关 (True: 发布可视化图像, False: 仅发布坐标)
        self.debug_mode = False
        
        # 1. 加载YOLO模型
        model_path = os.path.expanduser('~/ros2_ws/src/orion_vision/models/yolov8n.onnx')
        self.engine = YoloEngine(model_path)

        # 2. 创建发布者 (目标坐标)
        self.point_pub = self.create_publisher(Point, '/vision/target_point', 10)
        
        # 3. 调试模式下的图像发布者
        if self.debug_mode:
            self.image_pub = self.create_publisher(Image, '/vision/yolo_image', 10)
            self.get_logger().info('调试模式: 开启 (发布可视化图像)')
        else:
            self.get_logger().info('调试模式: 关闭 (高性能模式)')

        # 4. 创建时间同步订阅器
        # 同时订阅彩色和深度图像，确保两帧时间对齐
        self.color_sub = message_filters.Subscriber(self, Image, '/camera/color/image_raw')
        self.depth_sub = message_filters.Subscriber(self, Image, '/camera/depth/image_raw')
        
        # 近似时间同步器: 队列长度10，时间容差0.1秒
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub], 
            10, 
            0.1
        )
        self.ts.registerCallback(self.sync_callback)

    def sync_callback(self, color_msg, depth_msg):
        """
        时间同步回调函数
        同时处理彩色和深度图像
        """
        try:
            # 转换ROS图像消息为OpenCV格式
            color_frame = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
            depth_frame = self.bridge.imgmsg_to_cv2(depth_msg, "16UC1")  # 16位无符号深度图
            h, w = color_frame.shape[:2]

            # 执行YOLO目标检测
            result = self.engine.detect(color_frame)
            
            if result:
                cx, cy, conf, tw, th = result
                
                # 深度信息提取
                # 将彩色图像坐标映射到深度图像坐标
                dw, dh = depth_frame.shape[1], depth_frame.shape[0]
                mx = int(cx * (dw / w))  # 深度图x坐标
                my = int(cy * (dh / h))  # 深度图y坐标
                
                # 在深度图中取11x11区域计算中值深度
                roi = depth_frame[
                    max(0, my-5):min(dh, my+5), 
                    max(0, mx-5):min(dw, mx+5)
                ]
                valid_pixels = roi[roi > 0]  # 过滤无效深度值(0)
                
                # 计算中值深度 (单位: mm)
                dist_z = int(np.median(valid_pixels)) if valid_pixels.size > 0 else 0

                # 发布目标坐标
                p_msg = Point()
                p_msg.x = float(cx)      # 像素x坐标
                p_msg.y = float(cy)      # 像素y坐标
                p_msg.z = float(dist_z)  # 深度值 (mm)
                self.point_pub.publish(p_msg)

                # 调试模式: 可视化处理
                if self.debug_mode:
                    # 在彩色图上绘制检测框
                    cv2.rectangle(
                        color_frame, 
                        (cx - tw//2, cy - th//2), 
                        (cx + tw//2, cy + th//2), 
                        (0, 255, 0),  # 绿色框
                        2
                    )
                    # 添加深度信息文本
                    cv2.putText(
                        color_frame, 
                        f"Depth: {dist_z}mm", 
                        (cx - tw//2, cy - th//2 - 10), 
                        cv2.FONT_HERSHEY_SIMPLEX, 
                        0.6, 
                        (0, 255, 0), 
                        2
                    )
                    # 发布可视化图像
                    self.image_pub.publish(self.bridge.cv2_to_imgmsg(color_frame, "bgr8"))

        except Exception as e:
            self.get_logger().error(f"视觉处理错误: {e}")


def main(args=None):
    """主函数: 初始化并运行节点"""
    rclpy.init(args=args)
    node = YoloDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()