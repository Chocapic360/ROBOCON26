import rclpy
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

from mazebot_bridge.bridge_node import BridgeNode


class FakeRobotI2C:
    def __init__(self):
        self.motor_commands = []
        self.stopped = False
        self.closed = False
        self.ultrasonic_value = 42

    def set_motors(self, left_pwm, right_pwm):
        self.motor_commands.append((left_pwm, right_pwm))

    def stop(self):
        self.stopped = True

    def read_ultrasonic_cm(self):
        return self.ultrasonic_value

    def close(self):
        self.closed = True


def test_cmd_vel_forward():
    rclpy.init()
    fake_robot = FakeRobotI2C()
    node = BridgeNode(robot=fake_robot)

    msg = Twist()
    msg.linear.x = 1.0
    msg.angular.z = 0.0

    node.cmd_vel_callback(msg)

    assert fake_robot.motor_commands[-1] == (255, 255)

    node.destroy_node()
    rclpy.shutdown()


def test_cmd_vel_turn():
    rclpy.init()
    fake_robot = FakeRobotI2C()
    node = BridgeNode(robot=fake_robot)

    msg = Twist()
    msg.linear.x = 0.0
    msg.angular.z = 1.0

    node.cmd_vel_callback(msg)

    assert fake_robot.motor_commands[-1] == (-255, 255)

    node.destroy_node()
    rclpy.shutdown()


def test_publish_ultrasonic():
    rclpy.init()
    fake_robot = FakeRobotI2C()
    node = BridgeNode(robot=fake_robot)

    node.publish_ultrasonic()

    assert fake_robot.ultrasonic_value == 42

    node.destroy_node()
    rclpy.shutdown()


def test_stop_service():
    rclpy.init()
    fake_robot = FakeRobotI2C()
    node = BridgeNode(robot=fake_robot)

    request = Trigger.Request()
    response = Trigger.Response()

    response = node.handle_stop_robot(request, response)

    assert fake_robot.stopped is True
    assert response.success is True

    node.destroy_node()
    rclpy.shutdown()


def test_destroy_node():
    rclpy.init()
    fake_robot = FakeRobotI2C()
    node = BridgeNode(robot=fake_robot)

    node.destroy_node()

    assert fake_robot.stopped is True
    assert fake_robot.closed is True

    rclpy.shutdown()