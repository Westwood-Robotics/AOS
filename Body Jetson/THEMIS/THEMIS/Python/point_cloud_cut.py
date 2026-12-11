#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import argparse
import numpy as np
import cv2
from cv_bridge import CvBridge

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from rclpy.duration import Duration

from sensor_msgs.msg import CameraInfo, PointCloud2, Image
import sensor_msgs_py.point_cloud2 as pc2
import tf2_ros

class DynamicHandCloudFilterNode(Node):
    def __init__(self, args):
        super().__init__('dynamic_hand_cloud_filter_node')
        self.args = args
        self.bridge = CvBridge()
        
        # --- 裁剪框参数 ---
        self.target_freq = 10.0
        self.last_process_time = 0.0
        self.hand_box_width = 600           # 宽度
        self.hand_box_height_offset = 200   # 高度向上偏移
        
        self.enable_viz = args.viz
        self.latest_image = None
        self.latest_rects = [] 

        self.camera_frame = "zedxm_left_camera_optical_frame" 
        self.hand_frames = ["robot_hand_L", "robot_hand_R"]

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.camera_info = None
        self.fx = self.fy = self.cx = self.cy = None
        self.img_w = self.img_h = None

        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE)
        qos_sensor = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)

        # 发布/订阅
        self.filtered_cloud_pub = self.create_publisher(PointCloud2, '/filtered_point_cloud', 10)
        self.info_sub = self.create_subscription(CameraInfo, '/zedxm/zedxm/rgb/color/rect/camera_info', self.info_callback, qos)
        self.cloud_sub = self.create_subscription(PointCloud2, '/zedxm/zedxm/point_cloud/cloud_registered', self.cloud_callback, qos_sensor)
        
        if self.enable_viz:
            self.image_sub = self.create_subscription(Image, '/zedxm/zedxm/rgb/color/rect/image', self.image_callback, qos_sensor)
            self.get_logger().info("📺 可视化调试窗口已启用")

        self.get_logger().info("🚀 动态手部裁剪节点已启动（恢复了精准的投影逻辑，并增加底部20行裁剪）")

    def info_callback(self, msg):
        if self.camera_info is None:
            self.camera_info = msg
            self.fx, self.fy = msg.k[0], msg.k[4]
            self.cx, self.cy = msg.k[2], msg.k[5]
            self.img_w, self.img_h = msg.width, msg.height

    def image_callback(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            if self.latest_image is not None:
                for (rx1, ry1, rx2, ry2) in self.latest_rects:
                    cv2.rectangle(self.latest_image, (rx1, ry1), (rx2, ry2), (0, 0, 255), 3)
                show_img = cv2.resize(self.latest_image, (960, 540))
                cv2.imshow("Hand Crop Viewer", show_img)
                cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f"Image CV Error: {e}")

    def get_hand_pixel_coords(self):
        """通过TF获取手部在像素平面的中心，并生成矩形框"""
        rects = []
        for frame in self.hand_frames:
            try:
                # 注意：计算手部像素必须统一使用 optical_frame
                trans = self.tf_buffer.lookup_transform(
                    self.camera_frame, frame, rclpy.time.Time(), timeout=Duration(seconds=0.02)
                )
                tx = trans.transform.translation.x
                ty = trans.transform.translation.y
                tz = trans.transform.translation.z

                if tz > 0.1: 
                    u = int((tx / tz) * self.fx + self.cx)
                    v = int((ty / tz) * self.fy + self.cy)

                    rx1 = u - self.hand_box_width // 2
                    rx2 = u + self.hand_box_width // 2
                    ry1 = v - self.hand_box_height_offset
                    ry2 = self.img_h 

                    rects.append((rx1, ry1, rx2, ry2))
            except Exception:
                continue
                
        # ========================================================
        # 【新增】：强制添加一个覆盖画面底部 20 行的裁剪框
        # ========================================================
        if self.img_w is not None and self.img_h is not None:
            bottom_rx1 = 0
            bottom_ry1 = self.img_h - 70    # 向上偏移 20 行像素
            bottom_rx2 = self.img_w         # 宽度占满全屏
            bottom_ry2 = self.img_h
            rects.append((bottom_rx1, bottom_ry1, bottom_rx2, bottom_ry2))
        # ========================================================

        self.latest_rects = rects 
        return rects

    def cloud_callback(self, cloud_msg):
        """完全还原您原版的 is_optical 判断逻辑，保证 100% 对齐"""
        if self.camera_info is None: return

        current_time = time.time()
        if (current_time - self.last_process_time) < (1.0 / self.target_freq): return
        self.last_process_time = current_time

        # 1. 解析点云为 Numpy
        raw_data = np.frombuffer(cloud_msg.data, dtype=np.float32).reshape(-1, cloud_msg.point_step // 4)
        x_coords = raw_data[:, 0]
        y_coords = raw_data[:, 1]
        z_coords = raw_data[:, 2]

        # 2. 判断坐标系，还原您的精确投影算法！
        is_optical = 'optical' in cloud_msg.header.frame_id.lower()
        
        u = np.zeros_like(x_coords, dtype=np.int32)
        v = np.zeros_like(x_coords, dtype=np.int32)
        valid_depth = np.zeros_like(x_coords, dtype=bool)

        if is_optical:
            depth = z_coords
            valid_depth = np.isfinite(depth) & (depth > 0.1) & (depth < 6.0)
            u[valid_depth] = ((x_coords[valid_depth] / depth[valid_depth]) * self.fx + self.cx).astype(np.int32)
            v[valid_depth] = ((y_coords[valid_depth] / depth[valid_depth]) * self.fy + self.cy).astype(np.int32)
        else:
            depth = x_coords
            valid_depth = np.isfinite(depth) & (depth > 0.1) & (depth < 6.0)
            # 非 optical_frame 的转换公式 (-y/x, -z/x)
            u[valid_depth] = ((-y_coords[valid_depth] / depth[valid_depth]) * self.fx + self.cx).astype(np.int32)
            v[valid_depth] = ((-z_coords[valid_depth] / depth[valid_depth]) * self.fy + self.cy).astype(np.int32)

        # 3. 获取 OpenCV 框选坐标（现在包含了底部20行的框）
        dynamic_regions = self.get_hand_pixel_coords()

        # 4. 剔除框内的点
        keep_mask = np.ones_like(x_coords, dtype=bool)
        for (rx1, ry1, rx2, ry2) in dynamic_regions:
            in_box = (u >= rx1) & (u <= rx2) & (v >= ry1) & (v <= ry2)
            keep_mask &= ~in_box  # 把落入框内的点设为 False

        # 合并掩码并应用下采样
        final_mask = valid_depth & keep_mask
        if self.args.downsample_rate > 1:
            ds_indices = np.zeros(len(x_coords), dtype=bool)
            ds_indices[::self.args.downsample_rate] = True
            final_mask &= ds_indices

        # 5. 生成结果
        filtered_xyz = raw_data[final_mask, :3]

        if len(filtered_xyz) > 0:
            msg = pc2.create_cloud_xyz32(cloud_msg.header, filtered_xyz)
            self.filtered_cloud_pub.publish(msg)

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--downsample_rate', type=int, default=2)
    parser.add_argument('--viz', action='store_true')
    args = parser.parse_args()

    rclpy.init()
    node = DynamicHandCloudFilterNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()