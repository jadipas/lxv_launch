#!/usr/bin/env python3

import queue
import threading
import tkinter as tk

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import Bool, Empty, Float32, Float64MultiArray, Int8, String
from std_srvs.srv import Trigger


class RobotCommandUI:
    def __init__(self):
        rclpy.init()

        self.node = rclpy.create_node("robot_command_ui")
        self.command_topic = self.declare_or_get("command_topic", "/robot_command")
        self.repeat_rate = self.declare_or_get("repeat_rate", 10.0)
        self.start_service_name = self.declare_or_get("start_service_name", "/task_state/start")
        self.resume_service_name = self.declare_or_get("resume_service_name", "/task_state/resume")
        self.home_service_name = self.declare_or_get("home_service_name", "/task_state/home")
        self.collision_coll_id_topic = self.declare_or_get(
            "collision_coll_id_topic", "/franka_collision_svd/coll_id"
        )
        self.collision_test_joint = int(self.declare_or_get("collision_test_joint", 6))
        self.phase_topic = self.declare_or_get("phase_topic", "/task_state/phase")
        self.play_topic = self.declare_or_get("play_topic", "/command_estimator/play")
        self.dir_topic = self.declare_or_get("dir_topic", "/command_estimator/dir")
        self.speed_topic = self.declare_or_get("speed_topic", "/command_estimator/speed_scale")
        self.exit_topic = self.declare_or_get("exit_topic", "/command_estimator/exit")
        self.ready_topic = self.declare_or_get("ready_topic", "/command_estimator/ready")
        self.done_topic = self.declare_or_get("done_topic", "/command_estimator/done")

        self.command_pub = self.node.create_publisher(String, self.command_topic, 10)
        self.collision_coll_id_pub = self.node.create_publisher(
            Float64MultiArray, self.collision_coll_id_topic, 10
        )
        self.play_pub = self.node.create_publisher(Bool, self.play_topic, 10)
        self.dir_pub = self.node.create_publisher(Int8, self.dir_topic, 10)
        self.speed_pub = self.node.create_publisher(Float32, self.speed_topic, 10)
        self.exit_pub = self.node.create_publisher(Empty, self.exit_topic, 10)
        self.start_client = self.node.create_client(Trigger, self.start_service_name)
        self.resume_client = self.node.create_client(Trigger, self.resume_service_name)
        self.home_client = self.node.create_client(Trigger, self.home_service_name)

        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.phase_sub = self.node.create_subscription(String, self.phase_topic, self.on_phase, qos_latched)
        self.node.create_subscription(Empty, self.ready_topic, self.on_ready, qos_latched)
        self.node.create_subscription(Empty, self.done_topic, self.on_done, qos_latched)
        self.status_queue = queue.Queue()

        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()

        self.active_command = None
        self.hold_active = False
        self.hold_job = None
        self.repeat_ms = int(1000.0 / max(self.repeat_rate, 0.1))

        self.root = tk.Tk()
        self.root.title("Robot Command UI")
        self.root.geometry("1080x860")

        main_frame = tk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True)

        left_column = tk.Frame(main_frame)
        left_column.grid(row=0, column=0, sticky="n", padx=(10, 10), pady=10)
        right_column = tk.Frame(main_frame)
        right_column.grid(row=0, column=1, sticky="n", padx=(10, 10), pady=10)
        main_frame.grid_columnconfigure(0, weight=1)
        main_frame.grid_columnconfigure(1, weight=1)

        title = tk.Label(left_column, text="Robot Command Control", font=("Helvetica", 14))
        title.pack(pady=(10, 6))

        self.status_var = tk.StringVar(value="Last command: --")
        status_label = tk.Label(left_column, textvariable=self.status_var, font=("Helvetica", 11))
        status_label.pack(pady=(0, 10))

        move_frame = tk.LabelFrame(left_column, text="Move", padx=10, pady=10)
        move_frame.pack(padx=10, pady=6)

        self.btn_forward = tk.Button(move_frame, text="Forward", width=12)
        self.btn_forward.grid(row=0, column=1, padx=6, pady=4)

        self.btn_left = tk.Button(move_frame, text="Left", width=12)
        self.btn_left.grid(row=1, column=0, padx=6, pady=4)
        self.btn_stop = tk.Button(move_frame, text="Stop", width=12, command=self.send_stop)
        self.btn_stop.grid(row=1, column=1, padx=6, pady=4)
        self.btn_right = tk.Button(move_frame, text="Right", width=12)
        self.btn_right.grid(row=1, column=2, padx=6, pady=4)

        self.btn_backward = tk.Button(move_frame, text="Backward", width=12)
        self.btn_backward.grid(row=2, column=1, padx=6, pady=4)

        height_frame = tk.LabelFrame(left_column, text="Height", padx=10, pady=10)
        height_frame.pack(padx=10, pady=6)

        self.btn_up = tk.Button(height_frame, text="Up", width=12)
        self.btn_up.grid(row=0, column=0, padx=6, pady=4)
        self.btn_down = tk.Button(height_frame, text="Down", width=12)
        self.btn_down.grid(row=0, column=1, padx=6, pady=4)

        turn_frame = tk.LabelFrame(left_column, text="Turn", padx=10, pady=10)
        turn_frame.pack(padx=10, pady=6)

        self.btn_turn_left = tk.Button(turn_frame, text="Turn Left", width=12)
        self.btn_turn_left.grid(row=0, column=0, padx=6, pady=4)
        self.btn_turn_right = tk.Button(turn_frame, text="Turn Right", width=12)
        self.btn_turn_right.grid(row=0, column=1, padx=6, pady=4)

        nullspace_frame = tk.LabelFrame(left_column, text="Null Space", padx=10, pady=10)
        nullspace_frame.pack(padx=10, pady=6)

        self.btn_nullspace_minus = tk.Button(nullspace_frame, text="-", width=8)
        self.btn_nullspace_minus.grid(row=0, column=0, padx=6, pady=4)
        self.btn_nullspace_plus = tk.Button(nullspace_frame, text="+", width=8)
        self.btn_nullspace_plus.grid(row=0, column=1, padx=6, pady=4)

        gripper_frame = tk.LabelFrame(left_column, text="Gripper", padx=10, pady=10)
        gripper_frame.pack(padx=10, pady=6)

        self.btn_gripper_open = tk.Button(
            gripper_frame, text="Open", width=12, command=lambda: self.publish_command("OPEN")
        )
        self.btn_gripper_open.grid(row=0, column=0, padx=6, pady=4)
        self.btn_gripper_close = tk.Button(
            gripper_frame, text="Close", width=12, command=lambda: self.publish_command("CLOSE")
        )
        self.btn_gripper_close.grid(row=0, column=1, padx=6, pady=4)

        self.bind_hold(self.btn_forward, "MOVE_FORWARD")
        self.bind_hold(self.btn_backward, "MOVE_BACK")
        self.bind_hold(self.btn_left, "MOVE_LEFT")
        self.bind_hold(self.btn_right, "MOVE_RIGHT")
        self.bind_hold(self.btn_up, "MOVE_UP")
        self.bind_hold(self.btn_down, "MOVE_DOWN")
        self.bind_hold(self.btn_turn_left, "TURN_LEFT")
        self.bind_hold(self.btn_turn_right, "TURN_RIGHT")
        self.bind_hold(self.btn_nullspace_minus, "NULLSPACE_MINUS")
        self.bind_hold(self.btn_nullspace_plus, "NULLSPACE_PLUS")

        task_title = tk.Label(right_column, text="Task Machine Control", font=("Helvetica", 14))
        task_title.pack(pady=(10, 6))

        self.phase_var = tk.StringVar(value="Current phase: --")
        phase_label = tk.Label(right_column, textvariable=self.phase_var, font=("Helvetica", 11))
        phase_label.pack(pady=(0, 10))

        task_services_frame = tk.LabelFrame(right_column, text="Task Services", padx=10, pady=10)
        task_services_frame.pack(padx=10, pady=6, fill=tk.X)

        self.btn_start = tk.Button(task_services_frame, text="Start", width=16, command=self.call_start_service)
        self.btn_start.grid(row=0, column=0, padx=6, pady=4)
        self.btn_resume = tk.Button(task_services_frame, text="Resume", width=16, command=self.call_resume_service)
        self.btn_resume.grid(row=1, column=0, padx=6, pady=4)
        self.btn_home = tk.Button(task_services_frame, text="Home", width=16, command=self.call_home_service)
        self.btn_home.grid(row=2, column=0, padx=6, pady=4)

        collision_frame = tk.LabelFrame(right_column, text="Operations Error", padx=10, pady=10)
        collision_frame.pack(padx=10, pady=6, fill=tk.X)

        self.collision_joint_var = tk.IntVar(value=max(0, self.collision_test_joint))
        tk.Label(collision_frame, text="Collision joint:", font=("Helvetica", 10)).grid(
            row=0, column=0, padx=6, pady=2, sticky="w"
        )
        self.collision_joint_spin = tk.Spinbox(
            collision_frame,
            from_=0,
            to=6,
            width=5,
            textvariable=self.collision_joint_var,
        )
        self.collision_joint_spin.grid(row=0, column=1, padx=6, pady=2, sticky="w")

        self.btn_collision = tk.Button(
            collision_frame,
            text="Publish Collision",
            width=16,
            command=lambda: self.publish_collision(True),
        )
        self.btn_collision.grid(row=1, column=0, padx=6, pady=4)

        self.btn_collision_clear = tk.Button(
            collision_frame,
            text="Clear Collision",
            width=16,
            command=lambda: self.publish_collision(False),
        )
        self.btn_collision_clear.grid(row=2, column=0, padx=6, pady=4)

        self.task_status_var = tk.StringVar(value="Task status: --")
        task_status_label = tk.Label(
            right_column,
            textvariable=self.task_status_var,
            font=("Helvetica", 11),
            justify=tk.LEFT,
            anchor="w",
            wraplength=360,
        )
        task_status_label.pack(padx=10, pady=(10, 0), fill=tk.X)

        estimator_frame = tk.LabelFrame(right_column, text="Command Estimator", padx=10, pady=10)
        estimator_frame.pack(padx=10, pady=(14, 6), fill=tk.X)

        self.estimator_mode_var = tk.StringVar(value="Mode: PAUSE")
        self.estimator_mode_label = tk.Label(
            estimator_frame, textvariable=self.estimator_mode_var, font=("Helvetica", 12)
        )
        self.estimator_mode_label.pack(pady=(2, 4))

        self.direction_value = tk.StringVar(value="Direction: FORWARD")
        self.direction_label = tk.Label(estimator_frame, textvariable=self.direction_value, font=("Helvetica", 11))
        self.direction_label.pack(pady=(0, 6))

        mode_frame = tk.Frame(estimator_frame)
        mode_frame.pack(pady=4)

        self.play_button = tk.Button(mode_frame, text="Play", width=12, command=self.send_estimator_play)
        self.play_button.grid(row=0, column=0, padx=6)

        self.pause_button = tk.Button(mode_frame, text="Pause", width=12, command=self.send_estimator_pause)
        self.pause_button.grid(row=0, column=1, padx=6)

        dir_frame = tk.Frame(estimator_frame)
        dir_frame.pack(pady=(8, 4))

        tk.Label(dir_frame, text="Direction:", font=("Helvetica", 11)).grid(row=0, column=0, padx=6)
        self.forward_button = tk.Button(dir_frame, text="Forward", width=10, command=self.send_estimator_forward)
        self.forward_button.grid(row=0, column=1, padx=4)
        self.reverse_button = tk.Button(dir_frame, text="Reverse", width=10, command=self.send_estimator_reverse)
        self.reverse_button.grid(row=0, column=2, padx=4)
        self.update_direction_ui(1)

        speed_frame = tk.Frame(estimator_frame)
        speed_frame.pack(pady=(10, 6))

        tk.Label(speed_frame, text="Speed Scale:", font=("Helvetica", 11)).grid(row=0, column=0, padx=4)
        self.speed_value = tk.StringVar(value="1.00")
        self.speed_label = tk.Label(speed_frame, textvariable=self.speed_value, width=6)
        self.speed_label.grid(row=0, column=1, padx=4)

        self.speed_slider = tk.Scale(
            speed_frame,
            from_=0.0,
            to=1.5,
            resolution=0.01,
            orient=tk.HORIZONTAL,
            length=220,
            command=self.on_speed_change,
        )
        self.speed_slider.set(1.0)
        self.speed_slider.grid(row=0, column=2, padx=4)

        status_frame = tk.Frame(estimator_frame)
        status_frame.pack(pady=(8, 4))

        self.ready_status = tk.StringVar(value="READY: not received")
        self.done_status = tk.StringVar(value="DONE: not received")
        tk.Label(status_frame, textvariable=self.ready_status, font=("Helvetica", 10)).pack()
        tk.Label(status_frame, textvariable=self.done_status, font=("Helvetica", 10)).pack()

        self.exit_button = tk.Button(estimator_frame, text="Send Exit", width=14, command=self.send_estimator_exit)
        self.exit_button.pack(pady=(8, 2))

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(100, self.process_status_queue)

    def declare_or_get(self, name, default_value):
        if self.node.has_parameter(name):
            value = self.node.get_parameter(name).get_parameter_value()
            if isinstance(default_value, float):
                return value.double_value
            if isinstance(default_value, int):
                return value.integer_value
            if isinstance(default_value, bool):
                return value.bool_value
            return value.string_value
        return self.node.declare_parameter(name, default_value).value

    def bind_hold(self, button, command):
        button.bind("<ButtonPress-1>", lambda _evt: self.start_hold(command))
        button.bind("<ButtonRelease-1>", lambda _evt: self.stop_hold())
        button.bind("<Leave>", lambda _evt: self.stop_hold())

    def start_hold(self, command):
        self.active_command = command
        self.hold_active = True
        self.publish_command(command)
        self.schedule_publish()

    def stop_hold(self):
        self.send_stop()

    def schedule_publish(self):
        if not self.hold_active or not self.active_command:
            return
        self.publish_command(self.active_command)
        self.hold_job = self.root.after(self.repeat_ms, self.schedule_publish)

    def send_stop(self):
        if self.hold_job is not None:
            self.root.after_cancel(self.hold_job)
            self.hold_job = None
        self.hold_active = False
        self.active_command = None
        self.publish_command("STOP")

    def publish_command(self, command):
        self.command_pub.publish(String(data=command))
        self.status_var.set(f"Last command: {command}")

    def on_phase(self, msg):
        self.status_queue.put(("phase", msg.data))

    def on_ready(self, _msg):
        self.status_queue.put(("ready", "READY: received"))

    def on_done(self, _msg):
        self.status_queue.put(("done", "DONE: received"))

    def set_task_status(self, text):
        self.status_queue.put(("task_status", text))

    def process_status_queue(self):
        while not self.status_queue.empty():
            key, text = self.status_queue.get()
            if key == "phase":
                self.phase_var.set(f"Current phase: {text}")
            elif key == "task_status":
                self.task_status_var.set(f"Task status: {text}")
            elif key == "ready":
                self.ready_status.set(text)
            elif key == "done":
                self.done_status.set(text)
        self.root.after(100, self.process_status_queue)

    def call_start_service(self):
        self.call_trigger_service(self.start_client, "start")

    def call_resume_service(self):
        self.call_trigger_service(self.resume_client, "resume")

    def call_home_service(self):
        self.call_trigger_service(self.home_client, "home")

    def call_trigger_service(self, client, action_name):
        if not client.wait_for_service(timeout_sec=0.5):
            self.set_task_status(f"{action_name} service unavailable")
            return

        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda result_future, action=action_name: self.on_trigger_response(action, result_future)
        )
        self.set_task_status(f"{action_name} request sent")

    def on_trigger_response(self, action_name, future):
        try:
            response = future.result()
        except Exception as exc:
            self.set_task_status(f"{action_name} request failed: {exc}")
            return

        if response is None:
            self.set_task_status(f"{action_name} request failed: empty response")
            return

        status = "ok" if response.success else "rejected"
        message = response.message if response.message else "(no message)"
        self.set_task_status(f"{action_name} {status}: {message}")

    def publish_collision(self, value):
        collision_joint = int(self.collision_joint_var.get())
        payload = Float64MultiArray()
        scores = [0.0] * 7
        if bool(value) and 0 <= collision_joint < 7:
            scores[collision_joint] = 1.0
        payload.data = scores + [float(collision_joint)]
        self.collision_coll_id_pub.publish(payload)

        self.set_task_status(
            "published coll_id payload "
            f"joint={collision_joint} active={str(value).lower()} "
            f"to {self.collision_coll_id_topic}"
        )

    def send_estimator_play(self):
        self.play_pub.publish(Bool(data=True))
        self.estimator_mode_var.set("Mode: PLAY")

    def send_estimator_pause(self):
        self.play_pub.publish(Bool(data=False))
        self.estimator_mode_var.set("Mode: PAUSE")

    def send_estimator_forward(self):
        self.set_estimator_direction(1)

    def send_estimator_reverse(self):
        self.set_estimator_direction(-1)

    def set_estimator_direction(self, direction):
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

    def send_estimator_exit(self):
        self.exit_pub.publish(Empty())

    def on_close(self):
        try:
            self.stop_hold()
            self.send_estimator_pause()
        finally:
            self.executor.shutdown()
            self.node.destroy_node()
            rclpy.shutdown()
            self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    ui = RobotCommandUI()
    ui.run()


if __name__ == "__main__":
    main()
