import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32
from std_srvs.srv import Trigger

from mazebot_bridge.robot_i2c import RobotI2C


class BridgeNode(Node):
    def __init__(self, robot=None):
        super().__init__('mazebot_bridge')

        self.declare_parameter('max_pwm', 255)
        self.declare_parameter('publish_hz', 10.0)

        self.max_pwm = int(self.get_parameter('max_pwm').value)
        publish_hz = float(self.get_parameter('publish_hz').value)

        self.robot = robot if robot is not None else RobotI2C()

        self.ultrasonic_pub = self.create_publisher(Int32, 'ultrasonic_cm', 10)

        self.cmd_vel_sub = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.stop_service = self.create_service(
            Trigger,
            'stop_robot',
            self.handle_stop_robot
        )

        self.timer = self.create_timer(1.0 / publish_hz, self.publish_ultrasonic)

        self.get_logger().info('mazebot_bridge node started')

    def cmd_vel_callback(self, msg: Twist):
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)

        left = linear - angular
        right = linear + angular

        left = max(-1.0, min(1.0, left))
        right = max(-1.0, min(1.0, right))

        left_pwm = int(left * self.max_pwm)
        right_pwm = int(right * self.max_pwm)

        try:
            self.robot.set_motors(left_pwm, right_pwm)
        except Exception as e:
            self.get_logger().error(f'Failed to send motor command: {e}')

    def publish_ultrasonic(self):
        try:
            distance_cm = self.robot.read_ultrasonic_cm()
            msg = Int32()
            msg.data = int(distance_cm)
            self.ultrasonic_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'Failed to read ultrasonic sensor: {e}')

    def handle_stop_robot(self, request, response):
        try:
            self.robot.stop()
            response.success = True
            response.message = 'Robot stopped'
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    def destroy_node(self):
        try:
            self.robot.stop()
            self.robot.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BridgeNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()