#!/usr/bin/env python3
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import PointCloud2, CameraInfo
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
import math
import std_msgs.msg

from tf2_ros import Buffer, TransformListener

# 纯 Numpy 四元数转旋转矩阵，替代 scipy，提升高频回调性能
def quat_to_rot_matrix(qx, qy, qz, qw):
    return np.array([
        [1 - 2*qy**2 - 2*qz**2,     2*qx*qy - 2*qz*qw,     2*qx*qz + 2*qy*qw],
        [    2*qx*qy + 2*qz*qw, 1 - 2*qx**2 - 2*qz**2,     2*qy*qz - 2*qx*qw],
        [    2*qx*qz - 2*qy*qw,     2*qy*qz + 2*qx*qw, 1 - 2*qx**2 - 2*qy**2]
    ], dtype=np.float32)

class ZedXMWorkspaceFilter(Node):
    def __init__(self):
        super().__init__('zedxm_workspace_filter')

        # ================= 参数 =================
        self.declare_parameter('base_frame', 'BASE_LINK')
        self.declare_parameter('max_distance', 1.0)
        self.declare_parameter('downsample_rate', 4)
        self.declare_parameter('crop_bottom_rows', 0)
        self.declare_parameter('process_hz', 10.0) # 将频率限制设为参数
        self.declare_parameter('enable_arm_crop', False) # [新增] 是否启用手臂裁剪

        self.base_frame = self.get_parameter('base_frame').value
        self.max_dist = self.get_parameter('max_distance').value
        self.ds_rate = self.get_parameter('downsample_rate').value
        self.process_period = 1.0 / self.get_parameter('process_hz').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ================= 成员变量 =================
        self.chest_intrinsics = None
        self.chest_bg_memory = None
        self.last_cloud_time = 0.0
        self.left_arm_links = [
            ('UPPERARM_L', 0.08, 0.0), ('ELBOW_L', 0.08, 0.0), ('FOREARM_L', 0.08, 0.0),      
            ('UPPERWRIST_L', 0.1, 0.0), ('LOWERWRIST_L', 0.12, 0.0) 
        ]
        self.right_arm_links = [
            ('UPPERARM_R', 0.08, 0.0), ('ELBOW_R', 0.08, 0.0), ('FOREARM_R', 0.08, 0.0),
            ('UPPERWRIST_R', 0.1, 0.0), ('LOWERWRIST_R', 0.12, 0.0) 
        ]
        

        qos = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT, history=QoSHistoryPolicy.KEEP_LAST)

        self.info_sub = self.create_subscription(
            CameraInfo, '/zedxm/zedxm/rgb/color/rect/camera_info', self.chest_info_callback, 10
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/zedxm/zedxm/point_cloud/cloud_registered', self.cloud_callback, qos
        )

        self.filtered_pub = self.create_publisher(PointCloud2, '/zedxm/filtered_workspace_cloud', 5)

        arm_crop_status = "开启" if self.get_parameter('enable_arm_crop').value else "关闭"
        self.get_logger().info(f"🚀 zedxm 过滤器已启动 | downsample={self.ds_rate} | max_dist={self.max_dist}m | Hz={self.get_parameter('process_hz').value} | 手臂裁剪={arm_crop_status}")
    
    def chest_info_callback(self, msg):
        if self.chest_intrinsics is None:
            self.chest_intrinsics = {
                'fx': msg.k[0], 'cx': msg.k[2], 'fy': msg.k[4], 'cy': msg.k[5],
                'w': msg.width, 'h': msg.height
            }
            self.chest_bg_memory = np.zeros((msg.height, msg.width, 3), dtype=np.float32)
            self.get_logger().info("✅ 收到 zedxm camera_info，已初始化手臂裁剪内存")

    # ================= 安全 TF 查询机制 (带兜底降级) =================
    def safe_lookup_transform(self, target_frame, source_frame, stamp):
        try:
            trans = self.tf_buffer.lookup_transform(target_frame, source_frame, stamp)
            self.get_logger().info(
                f"🎯 [TF精准匹配] 完美！使用了点云实时帧坐标 ({source_frame}->{target_frame})", 
                throttle_duration_sec=3.0
            )
            return trans
        except Exception:
            try:
                trans = self.tf_buffer.lookup_transform(target_frame, source_frame, rclpy.time.Time())
                self.get_logger().warn(
                    f"⚠️ [TF降级匹配] 点云TF滞后，自动使用了最新一帧 ({source_frame}->{target_frame})", 
                    throttle_duration_sec=3.0
                )
                return trans
            except Exception as e:
                raise e

    def safe_can_transform(self, target_frame, source_frame, stamp):
        if self.tf_buffer.can_transform(target_frame, source_frame, stamp):
            return True
        if self.tf_buffer.can_transform(target_frame, source_frame, rclpy.time.Time()):
            return True
        return False
    # ==============================================================

    def get_3d_point(self, link_name, target_frame, stamp, extension_z=0.0):
        try:
            t = self.safe_lookup_transform(target_frame, link_name, stamp)
            tx, ty, tz = t.transform.translation.x, t.transform.translation.y, t.transform.translation.z
            if extension_z <= 0.001:
                return (tx, ty, tz)
            qx, qy, qz, qw = t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w
            vx = 2.0 * (qx * qz + qw * qy)
            vy = 2.0 * (qy * qz - qw * qx)
            vz = 1.0 - 2.0 * (qx * qx + qy * qy)
            return (tx + extension_z * vx, ty + extension_z * vy, tz + extension_z * vz)
        except Exception:
            return None

    def transform_point_cloud(self, points, from_frame, to_frame, stamp):
        if len(points) == 0:
            return None
        try:
            t = self.safe_lookup_transform(to_frame, from_frame, stamp)
            T = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z], dtype=np.float32)
            R = quat_to_rot_matrix(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w)
            return np.dot(points, R.T) + T
        except Exception as e:
            self.get_logger().warning(f"TF 失败: {e}", throttle_duration_sec=2.0)
            return None

    def draw_arm_on_mask(self, mask, arm_data, target_frame, intrinsics, stamp):
        is_optical = 'optical' in target_frame.lower()
        fx, fy, cx, cy = intrinsics['fx'], intrinsics['fy'], intrinsics['cx'], intrinsics['cy']
        points_and_radii = []
        for link_name, radius, ext_z in arm_data:
            pt_base = self.get_3d_point(link_name, target_frame, stamp, 0.0)
            points_and_radii.append((pt_base, radius))
            if ext_z > 0.0:
                pt_ext = self.get_3d_point(link_name, target_frame, stamp, ext_z)
                points_and_radii.append((pt_ext, radius))
                
        for i in range(len(points_and_radii) - 1):
            p1, rad1 = points_and_radii[i]
            p2, rad2 = points_and_radii[i + 1]
            if p1 is None or p2 is None:
                continue
            if is_optical:
                d1, u_ax1, v_ax1 = p1[2], p1[0], p1[1]
                d2, u_ax2, v_ax2 = p2[2], p2[0], p2[1]
            else:
                d1, u_ax1, v_ax1 = p1[0], -p1[1], -p1[2]
                d2, u_ax2, v_ax2 = p2[0], -p2[1], -p2[2]
            if d1 < 0.05 or d2 < 0.05:
                continue
            u1, v1 = int(fx * u_ax1 / d1 + cx), int(fy * v_ax1 / d1 + cy)
            u2, v2 = int(fx * u_ax2 / d2 + cx), int(fy * v_ax2 / d2 + cy)
            r1, r2 = int(fx * rad1 / d1), int(fx * rad2 / d2)
            cv2.circle(mask, (u1, v1), r1, 255, -1)
            cv2.circle(mask, (u2, v2), r2, 255, -1)
            dx, dy = u2 - u1, v2 - v1
            dist = math.hypot(dx, dy)
            if dist > 1:
                nx, ny = -dy / dist, dx / dist
                pts = np.array([[u1 + nx * r1, v1 + ny * r1],
                                [u1 - nx * r1, v1 - ny * r1],
                                [u2 - nx * r2, v2 - ny * r2],
                                [u2 + nx * r2, v2 + ny * r2]], dtype=np.int32)
                cv2.fillConvexPoly(mask, pts, 255)

    def process_camera_cloud(self, cloud_msg, intrinsics, bg_memory):
        if intrinsics is None or bg_memory is None:
            return None
            
        crop_rows = self.get_parameter('crop_bottom_rows').value
        enable_arm_crop = self.get_parameter('enable_arm_crop').value # 获取裁剪开关状态
        target_frame = cloud_msg.header.frame_id
        stamp = cloud_msg.header.stamp
        is_optical = 'optical' in target_frame.lower()

        # 安全极速的数据解析方式：使用 strides 防止读取到颜色 padding 垃圾内存
        try:
            cloud_arr = np.ndarray(
                shape=(cloud_msg.width * cloud_msg.height,),
                dtype=[('x', np.float32), ('y', np.float32), ('z', np.float32)],
                buffer=cloud_msg.data,
                strides=(cloud_msg.point_step,)
            )
            raw_points = np.column_stack((cloud_arr['x'], cloud_arr['y'], cloud_arr['z']))
        except ValueError as e:
            self.get_logger().error(f"点云解析错误: {e}")
            return None

        if cloud_msg.height > 1 and crop_rows > 0 and cloud_msg.height > crop_rows:
            num_points_to_keep = (cloud_msg.height - crop_rows) * cloud_msg.width
            raw_points = raw_points[:num_points_to_keep]

        ds_points = raw_points[::self.ds_rate]

        x, y, z = ds_points[:, 0], ds_points[:, 1], ds_points[:, 2]
        d = z if is_optical else x
        valid_indices = (d > 0.1) & np.isfinite(d)
        if not np.any(valid_indices):
            return None

        # ================= 选项分支：如果不裁剪手臂，直接返回有效点云 =================
        if not enable_arm_crop:
            return ds_points[valid_indices]
        # ==============================================================================

        # 如果开启了手臂裁剪，继续原有逻辑：生成Mask和处理背景填补
        mask = np.zeros((intrinsics['h'], intrinsics['w']), dtype=np.uint8)
        self.draw_arm_on_mask(mask, self.left_arm_links, target_frame, intrinsics, stamp)
        self.draw_arm_on_mask(mask, self.right_arm_links, target_frame, intrinsics, stamp)

        fx, fy, cx, cy = intrinsics['fx'], intrinsics['fy'], intrinsics['cx'], intrinsics['cy']
        u_proj = np.zeros(len(ds_points), dtype=np.int32)
        v_proj = np.zeros(len(ds_points), dtype=np.int32)

        if is_optical:
            u_proj[valid_indices] = (x[valid_indices] / d[valid_indices] * fx + cx).astype(np.int32)
            v_proj[valid_indices] = (y[valid_indices] / d[valid_indices] * fy + cy).astype(np.int32)
        else:
            u_proj[valid_indices] = (-y[valid_indices] / d[valid_indices] * fx + cx).astype(np.int32)
            v_proj[valid_indices] = (-z[valid_indices] / d[valid_indices] * fy + cy).astype(np.int32)

        max_v = max(0, intrinsics['h'] - crop_rows)
        in_view_mask = valid_indices & (u_proj >= 0) & (u_proj < intrinsics['w']) & (v_proj >= 0) & (v_proj < max_v)

        keep_in_current_frame = np.zeros(len(ds_points), dtype=bool)
        u_in, v_in = u_proj[in_view_mask], v_proj[in_view_mask]
        not_blocked = (mask[v_in, u_in] == 0)
        view_indices = np.where(in_view_mask)[0]
        clean_indices = view_indices[not_blocked]
        keep_in_current_frame[clean_indices] = True

        bg_memory[v_in[not_blocked], u_in[not_blocked]] = ds_points[clean_indices]
        part_a = ds_points[keep_in_current_frame]

        arm_pixels_v, arm_pixels_u = np.where(mask == 255)
        history_points = bg_memory[arm_pixels_v, arm_pixels_u]
        valid_history_mask = np.any(history_points != 0, axis=1)
        part_b = history_points[valid_history_mask]

        return np.vstack((part_a, part_b)) if len(part_b) > 0 else part_a

    # ================= 核心回调 =================
    def cloud_callback(self, msg: PointCloud2):
        if self.chest_intrinsics is None:
            return

        # ================= 第一道闸门：主动丢帧降频 =================
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_cloud_time < self.process_period: 
            return
        self.last_cloud_time = now

        # ================= 第二道闸门：带兜底机制的连通性预判 =================
        target_stamp = msg.header.stamp
        frame_id = msg.header.frame_id
        
        # 1. 检查相机的基础 TF (必须)
        if not self.safe_can_transform(self.base_frame, frame_id, target_stamp):
            self.get_logger().warning(f"TF 等待中: 缺少 {self.base_frame} -> {frame_id}", throttle_duration_sec=2.0)
            return
            
        # 2. 如果启用了手臂裁剪，才去检查手臂关节的 TF
        if self.get_parameter('enable_arm_crop').value:
            test_link = self.left_arm_links[-1][0]
            if not self.safe_can_transform(frame_id, test_link, target_stamp):
                self.get_logger().warning("TF 等待中: 手臂关节 TF 尚未同步...", throttle_duration_sec=2.0)
                return

        # ================= 开始处理点云 =================
        processed_pts = self.process_camera_cloud(msg, self.chest_intrinsics, self.chest_bg_memory)
        if processed_pts is None or len(processed_pts) == 0:
            return

        pts_in_base = self.transform_point_cloud(processed_pts, frame_id, self.base_frame, target_stamp)
        if pts_in_base is None:
            return

        distances = np.linalg.norm(pts_in_base, axis=1)
        keep = distances <= self.max_dist
        filtered_pts = pts_in_base[keep]

        if len(filtered_pts) == 0:
            return

        # ================= 发布结果与日志 =================
        header = std_msgs.msg.Header()
        header.stamp = target_stamp 
        header.frame_id = self.base_frame
        out_msg = pc2.create_cloud_xyz32(header, filtered_pts)
        self.filtered_pub.publish(out_msg)

        # 动态获取当前裁剪状态打印日志（避免刷屏）
        crop_status = "ON" if self.get_parameter('enable_arm_crop').value else "OFF"
        self.get_logger().info(f"✅ 成功发布过滤点云: {len(filtered_pts)} 个点 | 目标坐标系: {self.base_frame} | 裁剪: {crop_status}", throttle_duration_sec=2.0)

def main():
    rclpy.init()
    node = ZedXMWorkspaceFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()