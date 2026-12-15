#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import TransformException

class WorkspaceFilterNode(Node):
    def __init__(self):
        super().__init__('workspace_filter_node')

        # Parameters: Workspace marker IDs
        self.declare_parameter('workspace_marker_ids', [5, 6, 10, 11])
        self.marker_ids = self.get_parameter('workspace_marker_ids').get_parameter_value().integer_array_value

        # Use camera frame instead of robot base_link
        self.base_frame = 'camera_frame'
        self.tf_buffer = Buffer(Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.workspace_bounds = None  # Will be a dict: xmin, xmax, ymin, ymax

        # Subscribe to YOLO target detection
        self.sub = self.create_subscription(Point, '/move_target', self.yolo_callback, 10)

        # Publish filtered targets within the workspace
        self.pub = self.create_publisher(Point, '/filtered_target', 10)

        # Timer to update workspace corner bounds
        self.create_timer(2.0, self.update_workspace_bounds)

        self.get_logger().info("📦 Workspace Filter Node Initialized")

    def update_workspace_bounds(self):
        points = []

        for marker_id in self.marker_ids:
            frame_id = f"marker_{marker_id}"

            try:
                tf = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    frame_id,
                    Time(),
                    timeout=Duration(seconds=0.2)
                )
                x = tf.transform.translation.x
                y = tf.transform.translation.y
                points.append((x, y))
            except TransformException as e:
                self.get_logger().warn(f"⚠️ Couldn't get TF for {frame_id}: {str(e)}")

        if len(points) == 4:
            xs = [p[0] for p in points]
            ys = [p[1] for p in points]
            self.workspace_bounds = {
                'xmin': min(xs),
                'xmax': max(xs),
                'ymin': min(ys),
                'ymax': max(ys)
            }
            self.get_logger().info(f"✅ Workspace bounds updated: {self.workspace_bounds}")

    def yolo_callback(self, msg: Point):
        if not self.workspace_bounds:
            self.get_logger().warn("❌ No workspace bounds yet. Skipping detection.")
            return

        x, y = msg.x, msg.y
        bounds = self.workspace_bounds

        if bounds['xmin'] <= x <= bounds['xmax'] and bounds['ymin'] <= y <= bounds['ymax']:
            self.get_logger().info(f"✅ Target in bounds: ({x:.3f}, {y:.3f})")
            self.pub.publish(msg)
        else:
            self.get_logger().warn(f"🚫 Target out of workspace: ({x:.3f}, {y:.3f})")


def main(args=None):
    rclpy.init(args=args)
    node = WorkspaceFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
