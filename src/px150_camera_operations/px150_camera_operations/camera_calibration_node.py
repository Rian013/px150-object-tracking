import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
import yaml
import os

class CameraCalibrationNode(Node):
    def __init__(self):
        super().__init__('camera_calibration_node')
        self.bridge = CvBridge()
        self.cap = cv2.VideoCapture(4)  # Access the camera directly
        self.image_count = 0
        self.objpoints = []  # 3D points in real-world space
        self.imgpoints = []  # 2D points in image plane
        self.calibration_file = os.path.expanduser('~/project_ws/src/px150_camera_operations/config/camera_calibration.yaml')

        # Prepare the object points (0,0,0), (1,0,0), (2,0,0) ... (6,8,0)
        self.objp = np.zeros((6 * 9, 3), np.float32)
        self.objp[:, :2] = np.mgrid[0:9, 0:6].T.reshape(-1, 2)

        self.get_logger().info("Starting unified camera and calibration node... Press 'c' to capture, 'q' to quit.")

        while True:
            ret, frame = self.cap.read()
            if not ret:
                self.get_logger().error("Failed to capture image from USB webcam.")
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            ret, corners = cv2.findChessboardCorners(gray, (9, 6), None)

            # Log the detection only once per appearance
            if ret:
                if not hasattr(self, 'logged_detection') or not self.logged_detection:
                    self.get_logger().info("Chessboard detected. Press 'c' to capture.")
                    self.logged_detection = True
                cv2.drawChessboardCorners(frame, (9, 6), corners, ret)
            else:
                # Reset the detection flag when chessboard is not found
                if hasattr(self, 'logged_detection') and self.logged_detection:
                    self.get_logger().info("Chessboard lost.")
                    self.logged_detection = False

            cv2.imshow("Camera Calibration - Press 'c' to capture", frame)
            key = cv2.waitKey(1)

            if key == ord('c') and ret:
                self.image_count += 1
                self.objpoints.append(self.objp)
                self.imgpoints.append(corners)
                self.get_logger().info(f"Captured image {self.image_count}")

            elif key == ord('q'):
                self.get_logger().info("Exiting calibration mode.")
                if self.image_count > 0:
                    self.calibrate_camera(gray.shape[::-1])
                break
        self.cap.release()
        cv2.destroyAllWindows()
        rclpy.shutdown()

    def calibrate_camera(self, image_size):
        self.get_logger().info("Starting camera calibration...")

        ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
            self.objpoints, self.imgpoints, image_size, None, None)

        if ret:
            self.get_logger().info("Camera calibration successful.")
            self.get_logger().info(f"Camera Matrix: \n{camera_matrix}")
            self.get_logger().info(f"Distortion Coefficients: \n{dist_coeffs}")

            calibration_data = {
                'camera_matrix': camera_matrix.tolist(),
                'distortion_coefficients': dist_coeffs.tolist()
            }
            try:
                with open(self.calibration_file, 'w') as f:
                    yaml.dump(calibration_data, f)
                self.get_logger().info(f"Calibration data saved to {self.calibration_file}")
            except Exception as e:
                self.get_logger().error(f"Failed to save calibration data: {str(e)}")
        else:
            self.get_logger().error("Calibration failed. Please try again.")

def main(args=None):
    rclpy.init(args=args)
    node = CameraCalibrationNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
