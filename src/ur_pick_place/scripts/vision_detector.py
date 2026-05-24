#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
import cv2
import numpy as np
import math

# 🌟 核心导入：用于进行坐标系转换
import tf2_ros
import tf2_geometry_msgs

class VisionDetector(Node):
    def __init__(self):
        super().__init__('vision_detector')
        self.depth_image = None
        self.camera_info = None
        
        # 🌟 TF2 初始化
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        self.create_subscription(Image, '/camera/image', self.image_callback, 10)
        self.create_subscription(Image, '/camera/depth_image', self.depth_callback, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.info_callback, 10)
        
        self.target_pub = self.create_publisher(PointStamped, '/vision/target_point', 10)
        self.get_logger().info("👁️ 视觉坐标翻译官已启动 (TF模式)")

    def info_callback(self, msg):
        self.camera_info = msg

    def depth_callback(self, msg):
        # 深度图通常是 float32，直接使用
        self.depth_image = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)

    def image_callback(self, msg):
        if self.depth_image is None or self.camera_info is None:
            return
            
        img_array = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        cv_image = cv2.cvtColor(img_array, cv2.COLOR_RGB2BGR)
        
        # 1. 转换到 HSV
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
        # 2. 红色过滤 (红色的HSV值在0-10和170-180之间)
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([170, 100, 100])
        upper_red2 = np.array([180, 255, 255])
        mask = cv2.bitwise_or(cv2.inRange(hsv, lower_red1, upper_red1), cv2.inRange(hsv, lower_red2, upper_red2))
        
        cv2.imshow("Mask View", mask) 
        
        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 100: 
                M = cv2.moments(c)
                if M["m00"] > 0:
                    cX = int(M["m10"] / M["m00"])
                    cY = int(M["m01"] / M["m00"])
                    z = self.depth_image[cY, cX]
                    
                    # 投影计算
                    fx, fy = self.camera_info.k[0], self.camera_info.k[4]
                    cx, cy = self.camera_info.k[2], self.camera_info.k[5]
                    x_cam = (cX - cx) * z / fx
                    y_cam = (cY - cy) * z / fy
                    
                    # 🌟 关键点：创建一个相机坐标系下的点
                    pt_cam = PointStamped()
                    pt_cam.header.stamp = self.get_clock().now().to_msg()
                    pt_cam.header.frame_id = "camera_link_optical"
                    pt_cam.point.x = float(x_cam)
                    pt_cam.point.y = float(y_cam)
                    pt_cam.point.z = float(z)
                    
                    # 🌟 自动转换：将该点转换到 base_link
                    try:
                        transform = self.tf_buffer.lookup_transform('base_link', 'camera_link_optical', rclpy.time.Time())
                        pt_base = tf2_geometry_msgs.do_transform_point(pt_cam, transform)
                        
                        # 确保发布出去的是 base_link 下的坐标
                        pt_base.header.frame_id = "base_link"
                        self.target_pub.publish(pt_base)
                        
                    except Exception as e:
                        self.get_logger().warn(f"TF 变换失败: {e}")
                    
                    cv2.circle(cv_image, (cX, cY), 10, (0, 255, 0), -1)
                
        cv2.imshow("Vision Detector", cv_image)
        cv2.waitKey(1)

def main():
    rclpy.init()
    node = VisionDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__': main()