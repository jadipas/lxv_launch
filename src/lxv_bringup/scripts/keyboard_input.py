#!/usr/bin/env python3


import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from control_msgs.msg import JointJog
import sys
import termios
import tty
import signal
from std_srvs.srv import Trigger


# Define used keys
KEYCODE_RIGHT = '\x43'
KEYCODE_LEFT = '\x44'
KEYCODE_UP = '\x41'
KEYCODE_DOWN = '\x42'
KEYCODE_PERIOD = '.'
KEYCODE_SEMICOLON = ';'
KEYCODE_1 = '1'
KEYCODE_2 = '2'
KEYCODE_3 = '3'
KEYCODE_4 = '4'
KEYCODE_5 = '5'
KEYCODE_6 = '6'
KEYCODE_7 = '7'
KEYCODE_Q = 'q'
KEYCODE_W = 'w'
KEYCODE_E = 'e'
KEYCODE_R = 'r'

# Constants
TWIST_TOPIC = "/servo_node/delta_twist_cmds"
JOINT_TOPIC = "/servo_node/delta_joint_cmds"
EEF_FRAME_ID = "fr3_hand"
BASE_FRAME_ID = "fer_link0"
VEL_INPUT = 0.5
START_SERVO_SERVICE = "/servo_node/start_servo"

class KeyboardReader:
    def __init__(self):
        self.settings = termios.tcgetattr(sys.stdin)

    def read_key(self):
        tty.setraw(sys.stdin.fileno())
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def shutdown(self):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)


class KeyboardServo(Node):
    def __init__(self):
        super().__init__('servo_keyboard_input')
        self.twist_pub = self.create_publisher(TwistStamped, TWIST_TOPIC, 10)
        self.joint_pub = self.create_publisher(JointJog, JOINT_TOPIC, 10)
        self.frame_to_publish = BASE_FRAME_ID
        self.joint_vel_cmd = VEL_INPUT

    def start_servo_service(self):
        # Create a client for the `/servo_node/start_servo` service
        client = self.create_client(Trigger, START_SERVO_SERVICE)
        self.get_logger().info("Waiting for start_servo service...")
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f"Service {START_SERVO_SERVICE} not available!")
            return False

        # Create and send the service request
        request = Trigger.Request()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is not None and future.result().success:
            self.get_logger().info("Servo started successfully.")
            return True
        else:
            self.get_logger().error(f"Failed to start servo: {future.result().message if future.result() else 'No response'}")
            return False

    def key_loop(self, input_reader):
        print("Reading from keyboard")
        print("---------------------------")
        print("Use arrow keys and '.' and ';' to Cartesian jog")
        print("Use 'W' to jog in the world frame, and 'E' for the End-Effector frame")
        print("Use 1|2|3|4|5|6|7 keys to joint jog. 'R' to reverse direction.")
        print("'Q' to quit.")

        while rclpy.ok():
            key = input_reader.read_key()
            twist_msg = TwistStamped()
            joint_msg = JointJog()
            publish_twist = False
            publish_joint = False

            if key == KEYCODE_LEFT:
                self.get_logger().debug("LEFT")
                twist_msg.twist.linear.y = -VEL_INPUT
                publish_twist = True
            elif key == KEYCODE_RIGHT:
                self.get_logger().debug("RIGHT")
                twist_msg.twist.linear.y = VEL_INPUT
                publish_twist = True
            elif key == KEYCODE_UP:
                self.get_logger().debug("UP")
                twist_msg.twist.linear.x = VEL_INPUT
                publish_twist = True
            elif key == KEYCODE_DOWN:
                self.get_logger().debug("DOWN")
                twist_msg.twist.linear.x = -VEL_INPUT
                publish_twist = True
            elif key == KEYCODE_PERIOD:
                self.get_logger().debug("PERIOD")
                twist_msg.twist.linear.z = -VEL_INPUT
                publish_twist = True
            elif key == KEYCODE_SEMICOLON:
                self.get_logger().debug("SEMICOLON")
                twist_msg.twist.linear.z = VEL_INPUT
                publish_twist = True
            elif key == KEYCODE_E:
                self.get_logger().debug("E")
                self.frame_to_publish = EEF_FRAME_ID
            elif key == KEYCODE_W:
                self.get_logger().debug("W")
                self.frame_to_publish = BASE_FRAME_ID
            elif key in (KEYCODE_1, KEYCODE_2, KEYCODE_3, KEYCODE_4, KEYCODE_5, KEYCODE_6, KEYCODE_7):
                joint_name = f"fer_joint{key}"
                self.get_logger().debug(f"Joint {key}")
                joint_msg.joint_names.append(joint_name)
                joint_msg.velocities.append(self.joint_vel_cmd)
                publish_joint = True
            elif key == KEYCODE_R:
                self.get_logger().debug("R")
                self.joint_vel_cmd *= -1
            elif key == KEYCODE_Q:
                self.get_logger().debug("QUIT")
                break

            if publish_twist:
                twist_msg.header.stamp = self.get_clock().now().to_msg()
                twist_msg.header.frame_id = self.frame_to_publish
                self.twist_pub.publish(twist_msg)

            if publish_joint:
                joint_msg.header.stamp = self.get_clock().now().to_msg()
                joint_msg.header.frame_id = BASE_FRAME_ID
                self.joint_pub.publish(joint_msg)


def main(args=None):
    rclpy.init(args=args)
    input_reader = KeyboardReader()
    keyboard_servo = KeyboardServo()

    def shutdown_handler(signum, frame):
        input_reader.shutdown()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, shutdown_handler)

    try:
        # Call the start_servo service before entering the loop
        if not keyboard_servo.start_servo_service():
            print("Failed to start the servo. Exiting...")
            return
        else:
            print("Servo started successfully.")
        keyboard_servo.key_loop(input_reader)
    finally:
        input_reader.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
