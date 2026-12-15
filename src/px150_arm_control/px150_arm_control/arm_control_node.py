import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
from math import atan2, sqrt
import time

class PX150ArmController(Node):
    def __init__(self):
        super().__init__('px150_arm_controller')
        self.get_logger().info("Initializing PX150 Arm Controller Node")
        
        # Initialize the Interbotix arm with PX150 model
        self.robot = InterbotixManipulatorXS(
            robot_model="px150",
            group_name="arm",
            gripper_name="gripper"
        )
        
        # Create subscriber for object position from ArUco detection
        self.object_subscriber = self.create_subscription(
            PoseStamped,
            'object_pose',  # From ArUco marker ID 12
            self.object_callback,
            10
        )
        
        # Position tracking variables
        self.object_position = None
        self.is_moving = False
        self.last_detection_time = None
        self.detection_timeout = 3.0  # Seconds before considering object lost
        self.is_sleeping = False
        
        # Workspace parameters
        self.scale_factor = 0.001     # Convert pixels to meters
        self.workspace_height = 0.10  # Hover height above workspace in meters
        
        # Initialize arm to a safe position
        self.get_logger().info("Moving arm to ready position...")
        self.robot.arm.go_to_home_pose()
        time.sleep(1.0)
        
        # Go to initial hovering position
        self.hover_at_center()
        
        # Create timer to check object detection status
        self.detection_timer = self.create_timer(1.0, self.check_detection_status)
        
        self.get_logger().info("PX150 Arm Controller ready")
    
    def hover_at_center(self):
        """Position the arm at the center of the workspace at hover height"""
        try:
            # Move to center position with proper height
            self.robot.arm.set_ee_pose_components(
                x=0.2,     # Forward position from base
                y=0.0,     # Center position (left/right)
                z=self.workspace_height  # Hover height
            )
            self.get_logger().info(f"Positioned at workspace center at height {self.workspace_height}m")
        except Exception as e:
            self.get_logger().error(f"Error positioning at center: {str(e)}")
    
    def object_callback(self, msg):
        """Callback for tracked object position updates"""
        # Extract position from message
        self.object_position = (msg.pose.position.x, msg.pose.position.y)
        
        # Update detection timestamp
        self.last_detection_time = self.get_clock().now()
        
        # Log the detection
        self.get_logger().info(f"Object detected at: x={self.object_position[0]:.2f}, y={self.object_position[1]:.2f}")
        
        # Reset sleeping flag since we detected an object
        if self.is_sleeping:
            self.is_sleeping = False
        
        # Move end effector to position above the object
        if not self.is_moving:
            self.position_above_object()
    
    def check_detection_status(self):
        """Periodically check if object is still being detected"""
        # Skip if we're currently moving or already sleeping
        if self.is_moving or self.is_sleeping:
            return
            
        # If we've never detected an object, nothing to do
        if self.last_detection_time is None:
            return
            
        # Calculate time since last detection
        current_time = self.get_clock().now()
        time_diff = (current_time - self.last_detection_time).nanoseconds / 1e9
        
        # If detection timeout exceeded, return arm to home/sleep positions
        if time_diff > self.detection_timeout:
            self.get_logger().info(f"No object detected for {time_diff:.1f} seconds. Returning to home/sleep positions.")
            self.return_to_sleep()
    
    def return_to_sleep(self):
        """Return the arm to home position and then to sleep position"""
        if self.is_sleeping:
            return
            
        try:
            self.is_moving = True
            self.is_sleeping = True
            
            # Clear object position data
            self.object_position = None
            
            # First go to home position
            self.get_logger().info("Moving to home position...")
            self.robot.arm.go_to_home_pose()
            time.sleep(1.5)
            
            # Then go to sleep position
            self.get_logger().info("Moving to sleep position...")
            self.robot.arm.go_to_sleep_pose()
            time.sleep(1.5)
            
            self.get_logger().info("Arm in sleep position. Waiting for new object detection.")
            
        except Exception as e:
            self.get_logger().error(f"Error during return sequence: {str(e)}")
        finally:
            self.is_moving = False
    
    def position_above_object(self):
        """Position the end effector above the detected object"""
        if not self.object_position:
            return
            
        try:
            self.is_moving = True
            
            # Convert ArUco coordinates to robot arm coordinates
            # Note: Negating X to fix the direction issue as seen in the images
            robot_x = -(self.object_position[0] - 6.5)* self.scale_factor
            robot_y = -(self.object_position[1] - 231)* self.scale_factor  # Also negate Y based on coordinate system
            
            # Adjust for robot arm's operating envelope
            # Base values that work for PX150 (may need calibration)
            base_x = 0.2  # Base forward position
            base_y = 0.0  # Base center position
            
            # Apply relative offsets to base position
            target_x = base_x + robot_x
            target_y = base_y + robot_y
            
            # Ensure target is within reach
            # PX150 has ~25cm reach from base
            max_reach = 0.30
            distance = sqrt(target_x**2 + target_y**2)
            
            if distance > max_reach:
                # Scale down to maximum reach
                scale = max_reach / distance
                target_x *= scale
                target_y *= scale
                self.get_logger().warn(f"Target out of reach, scaled to ({target_x:.3f}, {target_y:.3f})")
            
            self.get_logger().info(f"Moving to position: x={target_x:.3f}, y={target_y:.3f}, z={self.workspace_height:.3f}")
            
            # If we were sleeping, first go to home position
            if self.is_sleeping:
                self.get_logger().info("Waking up from sleep position...")
                self.robot.arm.go_to_home_pose()
                time.sleep(1.0)
                self.is_sleeping = False
            
            # Move end effector to position above object
            self.robot.arm.set_ee_pose_components(
                x=target_x,
                y=target_y,
                z=self.workspace_height  # Maintain consistent height above workspace
            )
            
            self.get_logger().info("End effector positioned above object")
            
        except Exception as e:
            self.get_logger().error(f"Error during positioning: {str(e)}")
        finally:
            self.is_moving = False
    
    def destroy_node(self):
        """Clean shutdown procedure"""
        self.get_logger().info("Shutting down arm controller")
        # Return to a safe position before shutdown
        self.robot.arm.go_to_home_pose()
        time.sleep(1.0)
        self.robot.arm.go_to_sleep_pose()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    controller = PX150ArmController()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
