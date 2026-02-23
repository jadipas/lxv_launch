#!/usr/bin/env python3

import queue
import threading
import tkinter as tk

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import Bool, Empty, Float32, Int8


class CommandEstimatorUI:
    def __init__(self):
        rclpy.init()

        self.node = rclpy.create_node("command_estimator_ui")

        self.play_topic = self.declare_or_get("play_topic", "/command_estimator/play")
        self.dir_topic = self.declare_or_get("dir_topic", "/command_estimator/dir")
        self.speed_topic = self.declare_or_get("speed_topic", "/command_estimator/speed_scale")
        self.exit_topic = self.declare_or_get("exit_topic", "/command_estimator/exit")
        self.ready_topic = self.declare_or_get("ready_topic", "/command_estimator/ready")
        self.done_topic = self.declare_or_get("done_topic", "/command_estimator/done")

        self.play_pub = self.node.create_publisher(Bool, self.play_topic, 10)
        self.dir_pub = self.node.create_publisher(Int8, self.dir_topic, 10)
        self.speed_pub = self.node.create_publisher(Float32, self.speed_topic, 10)
        self.exit_pub = self.node.create_publisher(Empty, self.exit_topic, 10)

        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.node.create_subscription(Empty, self.ready_topic, self.on_ready, qos_latched)
        self.node.create_subscription(Empty, self.done_topic, self.on_done, qos_latched)

        self.status_queue = queue.Queue()

        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()

        self.root = tk.Tk()
        self.root.title("Command Estimator Control")
        self.root.geometry("520x340")

        self.mode_label = tk.Label(self.root, text="Mode: PAUSE", font=("Helvetica", 14))
        self.mode_label.pack(pady=(10, 4))

        self.direction_value = tk.StringVar(value="Direction: FORWARD")
        self.direction_label = tk.Label(self.root, textvariable=self.direction_value, font=("Helvetica", 12))
        self.direction_label.pack(pady=(0, 6))

        mode_frame = tk.Frame(self.root)
        mode_frame.pack(pady=4)

        self.play_button = tk.Button(mode_frame, text="Play", width=12, command=self.send_play)
        self.play_button.grid(row=0, column=0, padx=6)

        self.pause_button = tk.Button(mode_frame, text="Pause", width=12, command=self.send_pause)
        self.pause_button.grid(row=0, column=1, padx=6)

        dir_frame = tk.Frame(self.root)
        dir_frame.pack(pady=(10, 4))

        tk.Label(dir_frame, text="Direction:", font=("Helvetica", 12)).grid(row=0, column=0, padx=6)
        self.forward_button = tk.Button(dir_frame, text="Forward", width=12, command=self.send_forward)
        self.forward_button.grid(row=0, column=1, padx=6)
        self.reverse_button = tk.Button(dir_frame, text="Reverse", width=12, command=self.send_reverse)
        self.reverse_button.grid(row=0, column=2, padx=6)
        self.update_direction_ui(1)

        speed_frame = tk.Frame(self.root)
        speed_frame.pack(pady=(12, 6))

        tk.Label(speed_frame, text="Speed Scale:", font=("Helvetica", 12)).grid(row=0, column=0, padx=6)
        self.speed_value = tk.StringVar(value="1.00")
        self.speed_label = tk.Label(speed_frame, textvariable=self.speed_value, width=6)
        self.speed_label.grid(row=0, column=1, padx=4)

        self.speed_slider = tk.Scale(
            speed_frame,
            from_=0.0,
            to=1.5,
            resolution=0.01,
            orient=tk.HORIZONTAL,
            length=260,
            command=self.on_speed_change,
        )
        self.speed_slider.set(1.0)
        self.speed_slider.grid(row=0, column=2, padx=6)

        status_frame = tk.Frame(self.root)
        status_frame.pack(pady=(12, 6))

        self.ready_status = tk.StringVar(value="READY: not received")
        self.done_status = tk.StringVar(value="DONE: not received")
        tk.Label(status_frame, textvariable=self.ready_status, font=("Helvetica", 11)).pack()
        tk.Label(status_frame, textvariable=self.done_status, font=("Helvetica", 11)).pack()

        exit_frame = tk.Frame(self.root)
        exit_frame.pack(pady=(10, 6))

        self.exit_button = tk.Button(exit_frame, text="Send Exit", width=16, command=self.send_exit)
        self.exit_button.pack()

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(100, self.process_status_queue)

    def declare_or_get(self, name, default_value):
        if self.node.has_parameter(name):
            return self.node.get_parameter(name).get_parameter_value().string_value
        return self.node.declare_parameter(name, default_value).value

    def on_ready(self, _msg):
        self.status_queue.put(("ready", "READY: received"))

    def on_done(self, _msg):
        self.status_queue.put(("done", "DONE: received"))

    def process_status_queue(self):
        while not self.status_queue.empty():
            key, text = self.status_queue.get()
            if key == "ready":
                self.ready_status.set(text)
            elif key == "done":
                self.done_status.set(text)
        self.root.after(100, self.process_status_queue)

    def send_play(self):
        self.play_pub.publish(Bool(data=True))
        self.mode_label.config(text="Mode: PLAY")

    def send_pause(self):
        self.play_pub.publish(Bool(data=False))
        self.mode_label.config(text="Mode: PAUSE")

    def send_forward(self):
        self.set_direction(1)

    def send_reverse(self):
        self.set_direction(-1)

    def set_direction(self, direction):
        self.dir_pub.publish(Int8(data=direction))
        self.update_direction_ui(direction)

    def update_direction_ui(self, direction):
        label = "FORWARD" if direction >= 0 else "REVERSE"
        self.direction_value.set(f"Direction: {label}")
        if direction >= 0:
            self.forward_button.config(relief=tk.SUNKEN)
            self.reverse_button.config(relief=tk.RAISED)
        else:
            self.forward_button.config(relief=tk.RAISED)
            self.reverse_button.config(relief=tk.SUNKEN)

    def on_speed_change(self, value):
        self.speed_value.set(f"{float(value):.2f}")
        self.speed_pub.publish(Float32(data=float(value)))

    def send_exit(self):
        self.exit_pub.publish(Empty())

    def on_close(self):
        try:
            self.send_pause()
        finally:
            self.executor.shutdown()
            self.node.destroy_node()
            rclpy.shutdown()
            self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    ui = CommandEstimatorUI()
    ui.run()


if __name__ == "__main__":
    main()
