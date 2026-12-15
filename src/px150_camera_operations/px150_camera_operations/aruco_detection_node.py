import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseArray, Pose, PoseStamped, PointStamped

class ArucoTagDetector(Node):
    def __init__(self):
        super().__init__('aruco_tag_detector')
        self.get_logger().info("Starting ArUco Tag Detector Node with YOLO Integration")

        # Publishers
        self.pose_publisher = self.create_publisher(PoseArray, 'aruco_tag_poses', 10)
        self.ee_publisher = self.create_publisher(PoseStamped, 'end_effector_pose', 10)
        self.object_publisher = self.create_publisher(PoseStamped, 'object_pose', 10)
        self.camera_publisher = self.create_publisher(Image, 'camera/image_raw', 10)

        # Subscriber for center point of detected objects from YOLO
        self.center_point_sub = self.create_subscription(
            PointStamped,
            'detected_object/center_point',
            self.center_point_callback,
            10
        )

        # OpenCV Bridge
        self.bridge = CvBridge()

        # Timer for capturing frames (approx. 30 fps)
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

        # Video capture from default camera (ID 0)
        self.cap = cv2.VideoCapture(4)
        if not self.cap.isOpened():
            self.get_logger().error("Camera failed to open.")
            raise RuntimeError("Camera not accessible.")

        # Load predefined dictionary
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters()
        
        # Tracking variables
        self.origin = None  # (x, y, theta) for marker ID 5
        self.end_effector = None  # (x, y) for marker ID 9
        self.tracked_object = None  # (x, y) for marker ID 12
        
        # Store detected object center from YOLO
        self.detected_object_center = None
        self.detected_object_transformed = None
        self.yolo_last_seen = None
        
        # Transformed coordinates storage
        self.ee_coords = {'x': 0.0, 'y': 0.0}
        self.obj_coords = {'x': 0.0, 'y': 0.0}
        self.detected_obj_coords = {'x': 0.0, 'y': 0.0}
        
        self.get_logger().info("Camera operations node initialized with YOLO integration")

    def center_point_callback(self, msg):
        """Callback for center point messages from object detection node"""
        self.detected_object_center = (msg.point.x, msg.point.y)
        self.yolo_last_seen = self.get_clock().now()
        self.get_logger().info(f"Received YOLO detection at: ({msg.point.x:.2f}, {msg.point.y:.2f})")
        
        # If we have an origin defined, transform the detected object coordinates
        if self.origin:
            # Transform to workspace coordinates
            transformed_coords = self.calculate_relative_coords(self.detected_object_center)
            self.detected_object_transformed = transformed_coords
            self.detected_obj_coords['x'] = transformed_coords[0]
            self.detected_obj_coords['y'] = transformed_coords[1]
            
            self.get_logger().info(f"Transformed YOLO detection: X: {transformed_coords[0]:.2f}, Y: {transformed_coords[1]:.2f}")
            
            # Create and publish PoseStamped message with YOLO detection coordinates
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = "workspace_origin"
            pose.pose.position.x = float(transformed_coords[0])
            pose.pose.position.y = float(transformed_coords[1])
            pose.pose.position.z = 0.0
            
            # Publish YOLO detection as the primary object pose
            self.object_publisher.publish(pose)

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn("Failed to grab frame.")
            return

        # Publish the raw camera frame for object detection
        try:
            img_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = "camera_frame"
            self.camera_publisher.publish(img_msg)
        except Exception as e:
            self.get_logger().error(f"Error publishing camera frame: {e}")

        # Reset tracking variables for ArUco markers
        self.origin = None
        self.end_effector = None
        self.tracked_object = None

        # Detect markers
        corners, ids, _ = cv2.aruco.detectMarkers(frame, self.aruco_dict, parameters=self.parameters)

        # Process ArUco detections
        if ids is not None:
            poses = PoseArray()
            poses.header.stamp = self.get_clock().now().to_msg()
            poses.header.frame_id = "camera_frame"

            for i, (marker_corners, marker_id) in enumerate(zip(corners, ids.flatten())):
                center = np.mean(marker_corners[0], axis=0)
                
                if marker_id == 5:  # Origin
                    # Calculate origin orientation
                    c0 = marker_corners[0][0]
                    c1 = marker_corners[0][1]
                    vec = c1 - c0
                    theta = np.arctan2(vec[1], vec[0])
                    self.origin = (center[0], center[1], theta)

                elif marker_id == 9:  # End effector
                    self.end_effector = (center[0], center[1])
                
                elif marker_id == 12:  # Tracked object (ArUco)
                    self.tracked_object = (center[0], center[1])

                # Add to PoseArray
                pose = Pose()
                pose.position.x = float(center[0])
                pose.position.y = float(center[1])
                pose.position.z = 0.0
                poses.poses.append(pose)

            self.pose_publisher.publish(poses)

            # Calculate and publish relative poses if origin is detected
            if self.origin:
                # Process and publish end effector pose
                if self.end_effector:
                    ee_pose = self.calculate_relative_pose(self.end_effector)
                    self.ee_publisher.publish(ee_pose)
                    self.ee_coords['x'] = ee_pose.pose.position.x
                    self.ee_coords['y'] = ee_pose.pose.position.y
                
                # Process ArUco object pose (ID 12) but DON'T publish it as primary object
                # Instead, just store it for visualization purposes
                if self.tracked_object:
                    aruco_obj_pose = self.calculate_relative_pose(self.tracked_object)
                    self.obj_coords['x'] = aruco_obj_pose.pose.position.x
                    self.obj_coords['y'] = aruco_obj_pose.pose.position.y
                    
                    # Only publish ArUco ID 12 as object_pose if no YOLO detection is available
                    if self.detected_object_center is None:
                        self.object_publisher.publish(aruco_obj_pose)
                        self.get_logger().info(f"Using ArUco ID 12 as object: X: {self.obj_coords['x']:.2f}, Y: {self.obj_coords['y']:.2f}")
                    
                # Update YOLO detection coordinates if available
                if self.detected_object_center:
                    self.detected_object_transformed = self.calculate_relative_coords(self.detected_object_center)
                    self.detected_obj_coords['x'] = self.detected_object_transformed[0]
                    self.detected_obj_coords['y'] = self.detected_object_transformed[1]

        # Visualization
        self.visualize_workspace(frame)
        cv2.imshow("Workspace Tracking", frame)
        cv2.waitKey(1)

    def calculate_relative_pose(self, target_pos):
        """Calculate position relative to origin coordinate system"""
        transformed_coords = self.calculate_relative_coords(target_pos)
        
        # Create and populate pose message
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "workspace_origin"
        pose.pose.position.x = float(transformed_coords[0])
        pose.pose.position.y = float(transformed_coords[1])
        pose.pose.position.z = 0.0
        
        return pose

    def calculate_relative_coords(self, target_pos):
        """Calculate coordinates relative to origin coordinate system"""
        ox, oy, theta = self.origin
        tx, ty = target_pos

        # Translation components
        dx = tx - ox
        dy = ty - oy

        # Transformation components
        cos_theta = np.cos(theta)
        sin_theta = np.sin(theta)
        
        # Apply rotation transformation
        transformed_x = dx * cos_theta + dy * sin_theta
        transformed_y = dx * sin_theta - dy * cos_theta
        
        return (transformed_x, transformed_y)

    def visualize_workspace(self, frame):
        """Draw coordinate systems and tracking information on the frame"""
        # Draw coordinate system at origin
        if self.origin:
            ox, oy, theta = self.origin
            origin_pt = (int(ox), int(oy))
            
            # Draw origin marker
            cv2.drawMarker(frame, origin_pt, (0, 255, 0), 
                          markerType=cv2.MARKER_CROSS, markerSize=40, thickness=2)
            cv2.putText(frame, "ORIGIN (ID5)", (origin_pt[0] - 30, origin_pt[1] - 40),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            
            # Draw coordinate axes
            axis_length = 60
            # X-axis (red)
            x_end = (
                int(ox + axis_length * np.cos(theta)),
                int(oy + axis_length * np.sin(theta))
            )
            cv2.arrowedLine(frame, origin_pt, x_end, (0, 0, 255), 2)
            
            # Y-axis (green)
            y_end = (
                int(ox + axis_length * np.cos(theta + np.pi/2)),
                int(oy + axis_length * np.sin(theta + np.pi/2))
            )
            cv2.arrowedLine(frame, origin_pt, y_end, (0, 255, 0), 2)
            
            cv2.putText(frame, "X", x_end, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
            cv2.putText(frame, "Y", y_end, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        # Draw end effector and its coordinates
        if self.end_effector and self.origin:
            ex, ey = self.end_effector
            ee_pt = (int(ex), int(ey))
            origin_pt = (int(self.origin[0]), int(self.origin[1]))
            
            # Draw marker
            cv2.drawMarker(frame, ee_pt, (0, 0, 255), 
                          markerType=cv2.MARKER_CROSS, markerSize=40, thickness=2)
            
            # Draw connection line
            cv2.line(frame, origin_pt, ee_pt, (0, 165, 255), 2)
            
            # Display coordinates
            ee_text = f"X: {self.ee_coords['x']:.2f}, Y: {self.ee_coords['y']:.2f}"
            self.draw_coordinate_text(frame, ee_pt, ee_text, (0, 165, 255))
            
            cv2.putText(frame, "END EFFECTOR (ID9)", (ee_pt[0] - 40, ee_pt[1] - 40),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

        # Draw YOLO detected object with enhanced emphasis
        if self.detected_object_center and self.origin:
            cx, cy = self.detected_object_center
            center_pt = (int(cx), int(cy))
            origin_pt = (int(self.origin[0]), int(self.origin[1]))
            
            # Draw marker with distinctive style for YOLO detection (primary object)
            cv2.drawMarker(frame, center_pt, (0, 255, 255), 
                          markerType=cv2.MARKER_STAR, markerSize=40, thickness=2)
            
            # Draw thicker connection line to origin
            self.draw_dashed_line(frame, origin_pt, center_pt, (0, 255, 255), dash_length=8)
            
            # Display coordinates with "PRIMARY" label
            if self.detected_object_transformed:
                center_text = f"X: {self.detected_obj_coords['x']:.2f}, Y: {self.detected_obj_coords['y']:.2f}"
                self.draw_coordinate_text(frame, center_pt, center_text, (0, 255, 255))
            
            # Add primary object label
            cv2.putText(frame, "PRIMARY OBJECT (YOLO)", (center_pt[0]+15, center_pt[1]-40),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
                   
        # Draw ArUco marker ID 12 with secondary emphasis
        if self.tracked_object and self.origin:
            ox, oy = self.tracked_object
            obj_pt = (int(ox), int(oy))
            origin_pt = (int(self.origin[0]), int(self.origin[1]))
            
            # Use thinner/lighter styling for the secondary object
            cv2.drawMarker(frame, obj_pt, (180, 0, 180), 
                          markerType=cv2.MARKER_DIAMOND, markerSize=30, thickness=1)
            
            # Draw thinner connection line
            cv2.line(frame, origin_pt, obj_pt, (180, 0, 180), 1)
            
            # Display coordinates
            obj_text = f"X: {self.obj_coords['x']:.2f}, Y: {self.obj_coords['y']:.2f}"
            self.draw_coordinate_text(frame, obj_pt, obj_text, (180, 0, 180))
            
            # Add secondary label
            cv2.putText(frame, "ARUCO ID 12", (obj_pt[0]+15, obj_pt[1]-40),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.4, (180, 0, 180), 1)

        # Add status information
        status_text = "Status: "
        if self.origin:
            status_text += "Origin detected | "
        else:
            status_text += "Origin NOT found | "
            
        if self.detected_object_center:
            status_text += "YOLO detection active"
        else:
            status_text += "No YOLO detection"
            
        cv2.putText(frame, status_text, (10, frame.shape[0] - 20),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    def draw_coordinate_text(self, frame, position, text, color):
        """Helper function to draw coordinate text with background"""
        text_x = position[0] + 20
        text_y = position[1] - 20
        text_size = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)[0]
        
        # Background rectangle
        cv2.rectangle(frame, 
                     (text_x - 5, text_y - text_size[1] - 5),
                     (text_x + text_size[0] + 5, text_y + 5),
                     (0, 0, 0), -1)
        
        # Text
        cv2.putText(frame, text, (text_x, text_y),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                   
    def draw_dashed_line(self, frame, pt1, pt2, color, dash_length=10):
        """Draw a dashed line between two points"""
        dx = pt2[0] - pt1[0]
        dy = pt2[1] - pt1[1]
        dist = np.sqrt(dx*dx + dy*dy)
        
        if dist <= 0:
            return
            
        segments = int(dist // dash_length)
        if segments == 0:
            segments = 1
            
        dx_unit = dx / segments
        dy_unit = dy / segments
        
        for i in range(segments):
            if i % 2 == 0:  # Draw only even segments
                start_x = int(pt1[0] + i * dx_unit)
                start_y = int(pt1[1] + i * dy_unit)
                end_x = int(pt1[0] + (i+1) * dx_unit)
                end_y = int(pt1[1] + (i+1) * dy_unit)
                
                cv2.line(frame, (start_x, start_y), (end_x, end_y), color, 2)

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ArucoTagDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
