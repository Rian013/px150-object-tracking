import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point, PointStamped
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import numpy as np
import os
from std_msgs.msg import String

class ObjectDetectionNode(Node):
    def __init__(self):
        super().__init__('object_detection_node')
        self.get_logger().info("Initializing Enhanced Object Detection Node")
        
        # Parameters
        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('confidence_threshold', 0.25)
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('display_window', True)
        
        # Define classes to ignore
        self.ignore_classes = ["person", "traffic light", "tv", "suitcase", "backpack"]
        
        # Get parameters
        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.confidence_threshold = self.get_parameter('confidence_threshold').get_parameter_value().double_value
        camera_topic = self.get_parameter('camera_topic').get_parameter_value().string_value
        self.display_window = self.get_parameter('display_window').get_parameter_value().bool_value
        
        # Initialize YOLO model
        self.get_logger().info(f"Loading YOLO model from {model_path}")
        try:
            self.model = YOLO(model_path)
            self.get_logger().info("YOLO model loaded successfully")
            self.get_logger().info(f"The following classes will be ignored: {', '.join(self.ignore_classes)}")
        except Exception as e:
            self.get_logger().error(f"Failed to load YOLO model: {str(e)}")
            raise
        
        # Initialize the CV Bridge
        self.bridge = CvBridge()
        
        # Publishers
        self.detection_pub = self.create_publisher(Image, 'object_detections/image', 10)
        self.object_point_pub = self.create_publisher(PointStamped, 'detected_object/position', 10)
        
        # NEW: Dedicated center point publisher
        self.center_point_pub = self.create_publisher(PointStamped, 'detected_object/center_point', 10)
        
        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            camera_topic,
            self.image_callback,
            10
        )
        
        # Statistics
        self.frame_count = 0
        self.detection_count = 0
        self.filtered_count = 0
        
        # Create display window if enabled
        if self.display_window:
            cv2.namedWindow("Object Detection", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("Object Detection", 800, 600)
            self.get_logger().info("Display window initialized")
        
        self.get_logger().info(f"Object detection node initialized. Listening on {camera_topic}")
        self.get_logger().info("Publishing center points to /detected_object/center_point")
        
    def image_callback(self, msg):
        """Process incoming camera images and detect objects"""
        try:
            self.frame_count += 1
            
            # Convert ROS Image to OpenCV image
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # Run YOLO detection
            results = self.model(cv_image, conf=self.confidence_threshold)
            
            # Process and visualize results
            annotated_image = self.draw_detections(cv_image, results, msg.header)
            
            # Publish the annotated image
            detection_msg = self.bridge.cv2_to_imgmsg(annotated_image, "bgr8")
            detection_msg.header = msg.header
            self.detection_pub.publish(detection_msg)
            
            # Display the frame after detection if enabled
            if self.display_window:
                cv2.imshow("Object Detection", annotated_image)
                cv2.waitKey(1)  # Process GUI events, wait 1ms
                
        except Exception as e:
            self.get_logger().error(f"Error processing image: {str(e)}")
    
    def draw_detections(self, image, results, header):
        """Draw bounding boxes and labels for detected objects"""
        # Create a copy of the input image
        annotated_image = image.copy()
        
        # Get the first result (only processing one image)
        result = results[0]
        
        # Count detections by class
        class_counts = {}
        filtered_count = 0
        valid_boxes = []
        
        # Process each detection and filter out ignored classes
        for box in result.boxes:
            # Get detection information
            class_id = int(box.cls[0])
            class_name = result.names[class_id]
            
            # Skip this detection if the class is in the ignore list
            if class_name.lower() in [cls.lower() for cls in self.ignore_classes]:
                filtered_count += 1
                continue
                
            # Store valid boxes for further processing
            valid_boxes.append(box)
            
            # Update class counter
            if class_name in class_counts:
                class_counts[class_name] += 1
            else:
                class_counts[class_name] = 1
        
        # Update filtered count statistic
        self.filtered_count += filtered_count
        
        # Process valid detections
        for i, box in enumerate(valid_boxes):
            # Get detection information
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
            confidence = float(box.conf[0])
            class_id = int(box.cls[0])
            class_name = result.names[class_id]
            
            # Calculate center point
            center_x = (x1 + x2) // 2
            center_y = (y1 + y2) // 2
            
            # Draw bounding box
            cv2.rectangle(annotated_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
            
            # Draw center point
            cv2.circle(annotated_image, (center_x, center_y), 5, (0, 0, 255), -1)
            
            # Prepare label with class name and confidence
            label = f"{class_name}: {confidence:.2f}"
            
            # Get size of the text for the background rectangle
            (text_width, text_height), _ = cv2.getTextSize(
                label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2
            )
            
            # Draw background for text
            cv2.rectangle(
                annotated_image, 
                (x1, y1 - text_height - 10), 
                (x1 + text_width + 10, y1), 
                (0, 0, 0), 
                -1
            )
            
            # Add label with class name and confidence
            cv2.putText(
                annotated_image, 
                label, 
                (x1 + 5, y1 - 5), 
                cv2.FONT_HERSHEY_SIMPLEX, 
                0.6, 
                (255, 255, 255), 
                2
            )
            
            # Publish center point of first valid detected object
            if i == 0:
                # Create PointStamped message for center point
                center_point = PointStamped()
                center_point.header = header
                center_point.point.x = float(center_x)
                center_point.point.y = float(center_y)
                center_point.point.z = 0.0
                
                # Publish to both topics
                self.object_point_pub.publish(center_point)
                
                # NEW: Publish to dedicated center point topic
                self.center_point_pub.publish(center_point)
                
                # Log
                self.get_logger().info(f"Published center point: ({center_x}, {center_y})")
                
                # Draw additional emphasis on primary detected object
                cv2.circle(annotated_image, (center_x, center_y), 10, (255, 255, 0), 2)
        
        # Display detection summary at the top
        total_objects = sum(class_counts.values())
        self.detection_count += total_objects
        
        # Current timestamp
        current_time = self.get_clock().now()
        time_str = f"{current_time.nanoseconds // 1000000000:02d}:{current_time.nanoseconds // 1000000 % 60:02d}"
        
        # Display summary with filtering information
        summary_text = f"Objects: {total_objects} | Filtered: {filtered_count} | Frame: {self.frame_count}"
        cv2.putText(
            annotated_image, 
            summary_text, 
            (20, 40), 
            cv2.FONT_HERSHEY_SIMPLEX, 
            0.8, 
            (0, 165, 255), 
            2
        )
        
        # Add filtered classes info
        filter_text = f"Ignored: {', '.join(self.ignore_classes)}"
        cv2.putText(
            annotated_image, 
            filter_text, 
            (20, 70), 
            cv2.FONT_HERSHEY_SIMPLEX, 
            0.6, 
            (0, 0, 255), 
            2
        )
        
        # Add class breakdown if objects were detected
        y_offset = 100
        for class_name, count in class_counts.items():
            class_text = f"- {class_name}: {count}"
            cv2.putText(
                annotated_image, 
                class_text, 
                (25, y_offset), 
                cv2.FONT_HERSHEY_SIMPLEX, 
                0.7, 
                (0, 215, 255), 
                2
            )
            y_offset += 30
        
        # Log detection results
        if total_objects > 0:
            detection_summary = ", ".join([f"{count} {name}" for name, count in class_counts.items()])
            self.get_logger().info(f"Detected {total_objects} objects: {detection_summary}")
        
        return annotated_image
    
    def destroy_node(self):
        """Clean shutdown procedure"""
        if self.display_window:
            cv2.destroyAllWindows()
            self.get_logger().info("Closed detection display window")
        
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
