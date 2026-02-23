#!/usr/bin/env python3

import argparse

import rclpy
from franka_msgs.msg import FrankaRobotState


def main():
    parser = argparse.ArgumentParser(description="Publish a Franka REFLEX robot state for testing")
    parser.add_argument("--topic", default="/sim/franka_robot_state", help="Robot state topic")
    parser.add_argument("--count", type=int, default=5, help="Number of REFLEX messages to publish")
    parser.add_argument("--rate", type=float, default=10.0, help="Publish rate (Hz)")
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("reflex_publisher")
    pub = node.create_publisher(FrankaRobotState, args.topic, 10)

    msg = FrankaRobotState()
    msg.robot_mode = FrankaRobotState.ROBOT_MODE_REFLEX

    rate = node.create_rate(args.rate)
    try:
        for _ in range(max(args.count, 1)):
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
            rate.sleep()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
