#!/usr/bin/env python3
import argparse
import math
import threading
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node

from aerial_interfaces.msg import GimbalCmd


class ManualGimbalNode(Node):
    def __init__(self, topic: str, publish_hz: float):
        super().__init__("manual_gimbal_ui")
        self.publisher_ = self.create_publisher(GimbalCmd, topic, 10)
        self.yaw_deg = 60.0
        self.pitch_deg = 30.0
        self.publish_timer_ = self.create_timer(1.0 / publish_hz, self._publish)

    def set_angles(self, yaw_deg: float, pitch_deg: float) -> None:
        self.yaw_deg = yaw_deg
        self.pitch_deg = pitch_deg

    def _publish(self) -> None:
        msg = GimbalCmd()
        msg.yaw = math.radians(self.yaw_deg)
        msg.pitch = math.radians(self.pitch_deg)
        msg.tracking = True
        self.publisher_.publish(msg)


class ManualGimbalUI:
    def __init__(self, node: ManualGimbalNode, step_deg: float):
        self.node = node
        self.step_deg = step_deg

        self.root = tk.Tk()
        self.root.title("Manual Gimbal UI")

        self.yaw_var = tk.StringVar(value=f"{self.node.yaw_deg:.1f}")
        self.pitch_var = tk.StringVar(value=f"{self.node.pitch_deg:.1f}")
        self.step_var = tk.StringVar(value=f"{self.step_deg:.1f}")

        self._build_layout()
        self._bind_keys()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._update_labels()

    def _build_layout(self) -> None:
        main = ttk.Frame(self.root, padding=10)
        main.grid(row=0, column=0, sticky="nsew")

        status = ttk.LabelFrame(main, text="Angles (deg)")
        status.grid(row=0, column=0, columnspan=3, sticky="ew", pady=(0, 10))
        ttk.Label(status, text="Yaw:").grid(row=0, column=0, sticky="w")
        ttk.Label(status, textvariable=self.yaw_var, width=8).grid(row=0, column=1, sticky="w")
        ttk.Label(status, text="Pitch:").grid(row=1, column=0, sticky="w")
        ttk.Label(status, textvariable=self.pitch_var, width=8).grid(row=1, column=1, sticky="w")

        step_frame = ttk.LabelFrame(main, text="Step (deg)")
        step_frame.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(0, 10))
        step_entry = ttk.Entry(step_frame, textvariable=self.step_var, width=8)
        step_entry.grid(row=0, column=0, padx=5, pady=5, sticky="w")
        ttk.Button(step_frame, text="Apply", command=self._apply_step).grid(
            row=0, column=1, padx=5, pady=5
        )

        controls = ttk.LabelFrame(main, text="Controls")
        controls.grid(row=2, column=0, columnspan=3, sticky="ew")

        ttk.Button(controls, text="Pitch + (W)", command=lambda: self._adjust(0, 1)).grid(
            row=0, column=1, padx=5, pady=5
        )
        ttk.Button(controls, text="Yaw - (A)", command=lambda: self._adjust(-1, 0)).grid(
            row=1, column=0, padx=5, pady=5
        )
        ttk.Button(controls, text="Center", command=self._center).grid(
            row=1, column=1, padx=5, pady=5
        )
        ttk.Button(controls, text="Yaw + (D)", command=lambda: self._adjust(1, 0)).grid(
            row=1, column=2, padx=5, pady=5
        )
        ttk.Button(controls, text="Pitch - (S)", command=lambda: self._adjust(0, -1)).grid(
            row=2, column=1, padx=5, pady=5
        )

    def _bind_keys(self) -> None:
        self.root.bind("w", lambda _e: self._adjust(0, 1))
        self.root.bind("s", lambda _e: self._adjust(0, -1))
        self.root.bind("a", lambda _e: self._adjust(-1, 0))
        self.root.bind("d", lambda _e: self._adjust(1, 0))
        self.root.bind("q", lambda _e: self._center())

    def _apply_step(self) -> None:
        try:
            step = float(self.step_var.get())
        except ValueError:
            return
        if step > 0:
            self.step_deg = step

    def _adjust(self, yaw_dir: int, pitch_dir: int) -> None:
        self.node.yaw_deg += yaw_dir * self.step_deg
        self.node.pitch_deg += pitch_dir * self.step_deg
        self._update_labels()

    def _center(self) -> None:
        self.node.yaw_deg = 60.0
        self.node.pitch_deg = 30.0
        self._update_labels()

    def _update_labels(self) -> None:
        self.yaw_var.set(f"{self.node.yaw_deg:.1f}")
        self.pitch_var.set(f"{self.node.pitch_deg:.1f}")
        self.node.set_angles(self.node.yaw_deg, self.node.pitch_deg)

    def _on_close(self) -> None:
        self.root.quit()
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def main() -> None:
    parser = argparse.ArgumentParser(description="Manual gimbal UI publisher")
    parser.add_argument("--topic", default="/manual_gimbal_cmd")
    parser.add_argument("--rate", type=float, default=20.0)
    parser.add_argument("--step", type=float, default=1.0)
    parser.add_argument("--yaw", type=float, default=60.0)
    parser.add_argument("--pitch", type=float, default=30.0)
    args = parser.parse_args()

    rclpy.init()
    node = ManualGimbalNode(args.topic, args.rate)
    node.set_angles(args.yaw, args.pitch)

    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()

    ui = ManualGimbalUI(node, args.step)
    ui.run()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
