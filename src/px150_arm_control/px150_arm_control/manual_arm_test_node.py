import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS

class ManualArmTestNode(Node):
    def __init__(self):
        super().__init__('manual_arm_test_node')
        self.get_logger().info("🟢 Initializing PX150 robot...")

        self.arm = InterbotixManipulatorXS(
            robot_model='px150',
            group_name='arm',
            gripper_name='gripper'
        )

        # ✅ CRITICAL: Store subscription on self to prevent garbage collection
        self.subscription = self.create_subscription(
            Point,
            '/move_target',
            self.move_callback,
            10
        )

        self.get_logger().info("✅ Subscribed to /move_target")

    def move_callback(self, msg):
        x, y, z = msg.x, msg.y, msg.z
        self.get_logger().info(f"📍 Received: x={x:.3f}, y={y:.3f}, z={z:.3f}")
        try:
            success = self.arm.arm.set_ee_pose_components(x=x, y=y, z=z, moving_time=2.0)
            if success:
                self.get_logger().info("✅ Arm moved successfully!")
            else:
                self.get_logger().warn("⚠️ IK solution not found — target unreachable.")
        except Exception as e:
            self.get_logger().error(f"❌ Error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = ManualArmTestNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
