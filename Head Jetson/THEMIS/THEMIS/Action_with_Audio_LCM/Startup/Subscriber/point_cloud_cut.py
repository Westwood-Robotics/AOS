import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from std_msgs.msg import Header
import pcl
import numpy as np

class PointCloudClippingNode(Node):
    def __init__(self):
        super().__init__('point_cloud_clipping_node')

        self.point_cloud_sub = self.create_subscription(
            PointCloud2,
            '/zedxm/zedxm/point_cloud/cloud_registered',
            self.point_cloud_callback,
            10
        )

        self.filtered_cloud_pub = self.create_publisher(PointCloud2, '/filtered_point_cloud', 10)

        self.num_rows_to_remove = 20

    def point_cloud_callback(self, msg):
        # 读取点云
        pc_data = pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        cloud = pcl.PointCloud()
        cloud.from_list(list(pc_data))

        width = msg.width
        height = msg.height

        cloud_arr = cloud.to_array()

        # 裁剪底部若干行
        remaining_rows = height - self.num_rows_to_remove
        if remaining_rows <= 0:
            self.get_logger().warn("The number of rows to remove exceeds the total height of the point cloud!")
            return

        cloud_arr = cloud_arr[:remaining_rows * width]

        # 转回 PCL 点云
        cloud_filtered = pcl.PointCloud()
        cloud_filtered.from_array(cloud_arr)

        # ====== VoxelGrid 降采样 ======
        voxel_filter = cloud_filtered.make_voxel_grid_filter()
        voxel_filter.set_leaf_size(0.05, 0.05, 0.05)  # 每个 voxel 0.05m
        cloud_downsampled = voxel_filter.filter()

        # 转 ROS 消息并发布
        cloud_filtered_msg = self.pcl_to_ros(cloud_downsampled)
        self.filtered_cloud_pub.publish(cloud_filtered_msg)


    def pcl_to_ros(self, pcl_cloud):

        cloud_arr = pcl_cloud.to_array()
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'zedxm_left_camera_frame'

        # 创建 PointCloud2 消息
        ros_cloud = pc2.create_cloud_xyz32(header, cloud_arr)
        return ros_cloud

def main(args=None):
    rclpy.init(args=args)

    node = PointCloudClippingNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

