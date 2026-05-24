#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
import cv2
import numpy as np
from rclpy.parameter import Parameter
import tf2_ros
import tf2_geometry_msgs

class VisionDetector(Node):
    def __init__(self):
        super().__init__('vision_detector', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.depth_image = None
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        self.create_subscription(Image, '/camera/image', self.image_callback, 10)
        self.create_subscription(Image, '/camera/depth_image', self.depth_callback, 10)
        
        self.target_pub = self.create_publisher(PointStamped, '/vision/target_point', 10)
        self.get_logger().info("👁️ 视觉坐标翻译官已启动 (强化硬编码内参模式)")

    def depth_callback(self, msg):
        self.depth_image = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)

    def image_callback(self, msg):
        if self.depth_image is None:
            return
            
        img_array = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        cv_image = cv2.cvtColor(img_array, cv2.COLOR_RGB2BGR)
        
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        mask = cv2.bitwise_or(cv2.inRange(hsv, np.array([0, 100, 100]), np.array([10, 255, 255])), 
                              cv2.inRange(hsv, np.array([170, 100, 100]), np.array([180, 255, 255])))
        
        cv2.imshow("Mask View", mask) 
        
        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 100: 
                M = cv2.moments(c)
                if M["m00"] > 0:
                    cX = int(M["m10"] / M["m00"])
                    cY = int(M["m01"] / M["m00"])
                    z = float(self.depth_image[cY, cX])
                    
                    # 🌟 绝杀修复：不再依赖容易丢包的 camera_info，直接硬编码物理相机的绝对内参
                    # 基于 SDF 的 width=640, height=480, FOV=90°(1.5708)
                    fx = 320.0
                    fy = 320.0
                    cx = 320.0
                    cy = 240.0
                    
                    x_cam = (cX - cx) * z / fx
                    y_cam = (cY - cy) * z / fy
                    
                    pt_cam = PointStamped()
                    pt_cam.header.stamp = self.get_clock().now().to_msg()
                    pt_cam.header.frame_id = "camera_link_optical"
                    pt_cam.point.x = float(x_cam)
                    pt_cam.point.y = float(y_cam)
                    pt_cam.point.z = float(z)
                    
                    try:
                        transform = self.tf_buffer.lookup_transform('base_link', 'camera_link_optical', rclpy.time.Time())
                        pt_base = tf2_geometry_msgs.do_transform_point(pt_cam, transform)
                        pt_base.header.frame_id = "base_link"
                        self.target_pub.publish(pt_base)
                    except Exception as e:
                        pass # 抑制刷屏报错
                    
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