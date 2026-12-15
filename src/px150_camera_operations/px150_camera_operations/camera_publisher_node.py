import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import yaml
import os

from ament_index_python.packages import get_package_share_directory

class CameraPublisherNode(Node):
    def __init__(self):
        super().__init__('camera_publisher_node')

        # ✅ Get the calibration file from package install directory
        try:
            package_share = get_package_share_directory('px150_camera_operations')
            calib_path = os.path.join(package_share, 'config', 'camera_calibration.yaml')
            with open(calib_path, 'r') as f:
                calib_data = yaml.safe_load(f)
                self.camera_matrix = np.array(calib_data['camera_matrix'])
                self.dist_coeffs = np.array(calib_data['distortion_coefficients'])
                self.get_logger().info('✅ Camera calibration loaded successfully.')
        except Exception as e:
            self.get_logger().error(f'❌ Failed to load calibration: {str(e)}')
            return

        self.publisher_ = self.create_publisher(Image, '/camera/image_raw', 10)
        self.bridge = CvBridge()

        self.cap = cv2.VideoCapture(4)
        if not self.cap.isOpened():
            self.get_logger().error("❌ Could not open /dev/video2")
            return

        self.get_logger().info("📷 Camera publisher started.")
        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn("⚠️ Failed to capture frame")
            return

        frame_undistorted = cv2.undistort(frame, self.camera_matrix, self.dist_coeffs)
        msg = self.bridge.cv2_to_imgmsg(frame_undistorted, encoding='bgr8')
        self.publisher_.publish(msg)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CameraPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
