#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import cv2
import os
import sys
import termios
import tty
import select
import threading
import numpy as np
from sensor_msgs.msg import CompressedImage

class ImageSaver(Node):
    def __init__(self):
        super().__init__('zed_image_saver')

        # ====================== 参数配置 ======================
        self.save_dir = "/home/nvidia/zed_captures"
        self.topic = "/zed2i/zed2i/rgb/color/rect/image/compressed" 
        self.save_prefix = "zed_frame_"
        self.image_format = ".png"
        # =====================================================

        os.makedirs(self.save_dir, exist_ok=True)
        self.get_logger().info(f"图片保存路径: {self.save_dir}")

        self.sub = self.create_subscription(
            CompressedImage,
            self.topic,
            self.image_callback,
            10
        )
        self.latest_image = None
        self.count = 0

        # 键盘监听线程
        self.key_thread = threading.Thread(target=self.keyboard_listener, daemon=True)
        self.key_thread.start()

    def image_callback(self, msg: CompressedImage):
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            self.latest_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        except Exception as e:
            self.get_logger().error(f"解码失败: {e}")

    def keyboard_listener(self):
        """监听键盘。由于使用了 cbreak 模式，Ctrl+C 会被读取为 \x03 字符"""
        while rclpy.ok():
            # 使用 select 检查是否有按键按下，超时时间 0.1s
            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1)
                
                if key == ' ':  # 空格保存
                    self.save_image()
                elif key.lower() == 'q' or key == '\x03':  # q 或 Ctrl+C (\x03)
                    self.get_logger().info("退出中...")
                    # 关键点：在子线程里关闭 ROS 运行环境，主线程的 spin 会立即返回
                    rclpy.try_shutdown() 
                    break

    def save_image(self):
        if self.latest_image is None:
            self.get_logger().warn("尚未收到图像...")
            return

        self.count += 1
        filename = f"{self.save_prefix}{self.count:05d}{self.image_format}"
        full_path = os.path.join(self.save_dir, filename)

        if cv2.imwrite(full_path, self.latest_image):
            self.get_logger().info(f"成功保存: {filename}")
        else:
            self.get_logger().error("保存失败！")

def main(args=None):
    rclpy.init(args=args)
    
    # 记录终端原始属性
    old_settings = termios.tcgetattr(sys.stdin)
    node = ImageSaver()

    try:
        # 进入 cbreak 模式
        tty.setcbreak(sys.stdin.fileno())
        
        print("\n" + "="*30)
        print("  按 [空格键] 保存当前帧")
        print("  按 [q] 或 [Ctrl+C] 退出")
        print("="*30 + "\n")

        # 主线程在此阻塞
        rclpy.spin(node)
        
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 无论发生什么，都要恢复终端设置，否则命令行会变乱码
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    from rclpy.executors import ExternalShutdownException
    main()