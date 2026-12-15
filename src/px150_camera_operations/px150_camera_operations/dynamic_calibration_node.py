#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster, Buffer, TransformListener
from tf2_geometry_msgs import do_transform_pose
import numpy as np

class DynamicCalibrationNode(Node):
    def __init__(self):
        super().__init__('dynamic_calibration_node')

        self.pose_sub = self.create_subscription(
            PoseStamped, '/aruco_marker_pose', self.pose_callback, 10)

        self.ee_pose_pub = self.create_publisher(
            PoseStamped, '/end_effector_in_workspace', 10)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.marker_positions = {}
        self.workspace_calibrated = False

        self.workspace_marker_ids = ['marker_10', 'marker_5', 'marker_6', 'marker_11']
        self.workspace_origin_id = 'marker_10'
        self.end_effector_id = 'marker_9'

        self.get_logger().info("📏 Dynamic Calibration Node Initialized.")

    def pose_callback(self, msg):
        marker_id = msg.header.frame_id
        self.marker_positions[marker_id] = msg

        if not self.workspace_calibrated:
            if all(mid in self.marker_positions for mid in self.workspace_marker_ids):
                self.calibrate_workspace()

        if marker_id == self.end_effector_id:
            self.broadcast_end_effector(msg)

    def calibrate_workspace(self):
        try:
            origin_pose = self.marker_positions[self.workspace_origin_id]
            p1 = self.marker_positions['marker_10'].pose.position
            p2 = self.marker_positions['marker_5'].pose.position
            p3 = self.marker_positions['marker_6'].pose.position

            origin = np.array([p1.x, p1.y, p1.z])
            x_dir = np.array([p2.x, p2.y, p2.z]) - origin
            y_dir = np.array([p3.x, p3.y, p3.z]) - origin

            x_axis = x_dir / np.linalg.norm(x_dir)
            y_axis = y_dir / np.linalg.norm(y_dir)
            z_axis = np.cross(x_axis, y_axis)
            z_axis /= np.linalg.norm(z_axis)
            y_axis = np.cross(z_axis, x_axis)

            rotation_matrix = np.eye(4)
            rotation_matrix[:3, 0] = x_axis
            rotation_matrix[:3, 1] = y_axis
            rotation_matrix[:3, 2] = z_axis
            rotation_matrix[:3, 3] = origin

            quat = self.rotation_matrix_to_quaternion(rotation_matrix[:3, :3])

            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id = "camera_frame"
            tf.child_frame_id = "workspace_frame"
            tf.transform.translation.x = origin[0]
            tf.transform.translation.y = origin[1]
            tf.transform.translation.z = origin[2]
            tf.transform.rotation.x = quat[0]
            tf.transform.rotation.y = quat[1]
            tf.transform.rotation.z = quat[2]
            tf.transform.rotation.w = quat[3]

            self.static_broadcaster.sendTransform(tf)

            for i, marker in enumerate(self.workspace_marker_ids, start=1):
                pos = self.marker_positions[marker].pose.position
                corner_tf = TransformStamped()
                corner_tf.header = tf.header
                corner_tf.child_frame_id = f"workspace_corner_{i}"
                corner_tf.transform.translation.x = pos.x
                corner_tf.transform.translation.y = pos.y
                corner_tf.transform.translation.z = pos.z
                corner_tf.transform.rotation.w = 1.0
                self.static_broadcaster.sendTransform(corner_tf)

            self.workspace_calibrated = True
            self.get_logger().info("✅ Workspace calibrated and static TFs broadcasted.")

        except Exception as e:
            self.get_logger().error(f"❌ Calibration failed: {e}")

    def broadcast_end_effector(self, pose_msg):
        try:
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id = "camera_frame"
            tf.child_frame_id = "end_effector"
            tf.transform.translation = pose_msg.pose.position
            tf.transform.rotation = pose_msg.pose.orientation

            self.tf_broadcaster.sendTransform(tf)

            # Transform EE pose to workspace frame
            if self.workspace_calibrated and self.tf_buffer.can_transform(
                "workspace_frame", "end_effector", rclpy.time.Time()):
                
                transformed_pose = self.tf_buffer.transform(pose_msg, "workspace_frame")
                self.ee_pose_pub.publish(transformed_pose)

                pos = transformed_pose.pose.position
                self.get_logger().info(f"🦾 End effector in workspace: x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}")

        except Exception as e:
            self.get_logger().warn(f"⚠️ Could not transform EE to workspace: {e}")

    def rotation_matrix_to_quaternion(self, R):
        q = np.empty((4, ))
        tr = R[0, 0] + R[1, 1] + R[2, 2]
        if tr > 0:
            S = np.sqrt(tr+1.0) * 2
            q[3] = 0.25 * S
            q[0] = (R[2, 1] - R[1, 2]) / S
            q[1] = (R[0, 2] - R[2, 0]) / S
            q[2] = (R[1, 0] - R[0, 1]) / S
        else:
            if (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
                S = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
                q[3] = (R[2, 1] - R[1, 2]) / S
                q[0] = 0.25 * S
                q[1] = (R[0, 1] + R[1, 0]) / S
                q[2] = (R[0, 2] + R[2, 0]) / S
            elif R[1, 1] > R[2, 2]:
                S = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
                q[3] = (R[0, 2] - R[2, 0]) / S
                q[0] = (R[0, 1] + R[1, 0]) / S
                q[1] = 0.25 * S
                q[2] = (R[1, 2] + R[2, 1]) / S
            else:
                S = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
                q[3] = (R[1, 0] - R[0, 1]) / S
                q[0] = (R[0, 2] + R[2, 0]) / S
                q[1] = (R[1, 2] + R[2, 1]) / S
                q[2] = 0.25 * S
        return q[0], q[1], q[2], q[3]

def main(args=None):
    rclpy.init(args=args)
    node = DynamicCalibrationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
