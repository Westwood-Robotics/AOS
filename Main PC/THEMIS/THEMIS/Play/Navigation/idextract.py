import rclpy
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray
import yaml
import os

SAVE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "idcoordinates.yaml")

class TagLabelListener(Node):
    def __init__(self):
        super().__init__('tag_label_listener')
        self.negative_ids = {}  # id(int) -> {"x", "y", "z"}

        self.subscription = self.create_subscription(
            MarkerArray,
            '/labels',
            self.labels_callback,
            10)

        self.get_logger().info("Listening to /labels ...")

    def labels_callback(self, msg):
        if not msg.markers:
            return

        for marker in msg.markers:
            tag_id_str = marker.text
            if not tag_id_str:
                continue
            try:
                tag_id = int(tag_id_str)
            except ValueError:
                continue
            if tag_id < 0:
                pos = marker.pose.position
                self.negative_ids[tag_id] = {
                    "x": round(pos.x, 4),
                    "y": round(pos.y, 4),
                    "z": round(pos.z, 4),
                }

        if not self.negative_ids:
            return

        data = {int(k): v for k, v in sorted(self.negative_ids.items())}
        try:
            with open(SAVE_PATH, "w", encoding="utf-8") as f:
                yaml.dump(data, f, allow_unicode=True, default_flow_style=False, sort_keys=True)
            self.get_logger().info(f"Saved {len(data)} negative ID(s) to {SAVE_PATH}")
        except Exception as e:
            self.get_logger().error(f"Failed to save YAML: {e}")

        raise SystemExit

def main():
    rclpy.init()
    node = TagLabelListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
