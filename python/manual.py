#!/usr/bin/env python3
"""
Limit Calibration UI - Move 6 servos with sliders (2 arms: black and white)
"""

import tkinter as tk
from tkinter import ttk

from serial import Serial


class LimitCalibrationUI:
    TICK_PER_DEG = 10

    # Hard limits from arm.py
    JOINT1_HARD_MIN = 60  # shoulder min
    JOINT1_HARD_MAX = 150  # shoulder max

    def __init__(self, port="/dev/cu.usbserial-0001", baudrate=115200):
        self.root = tk.Tk()
        self.root.title("Arm Limit Calibration")

        try:
            self.serial_port = Serial(port=port, baudrate=baudrate)
            print(f"Connected to {port}")
        except Exception as e:
            print(f"Warning: Could not open serial port: {e}")
            self.serial_port = None

        # Black arm (joints 0, 1, 2)
        self.black_joint0_deg = 0.0
        self.black_joint1_deg = 90.0
        self.black_joint2_deg = 0.0

        # White arm (joints 4, 5, 6)
        self.white_joint0_deg = 0.0
        self.white_joint1_deg = 90.0
        self.white_joint2_deg = 0.0

        self._ui_ready = False
        self._build_ui()
        self._ui_ready = True

    def _get_joint2_limits(self, joint1_deg):
        """Calculate dynamic joint 2 limits based on joint 1 position (from arm.py)"""
        upper = (
            35
            if joint1_deg < 90
            else (55 if joint1_deg > 135 else 0.4469 * joint1_deg - 3.603)
        )
        lower = (
            -30
            if joint1_deg < 90
            else (-5 if joint1_deg > 150 else joint1_deg * 0.4166667 - 67.5)
        )
        return lower, upper

    def _build_ui(self):
        # Create two frames side by side
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill="both", expand=True, padx=10, pady=10)

        # Black arm frame (left)
        black_frame = ttk.LabelFrame(main_frame, text="Black Arm (Joints 0, 1, 2)")
        black_frame.pack(side="left", fill="both", expand=True, padx=5)

        # White arm frame (right)
        white_frame = ttk.LabelFrame(main_frame, text="White Arm (Joints 4, 5, 6)")
        white_frame.pack(side="right", fill="both", expand=True, padx=5)

        # === Black Arm Controls ===
        # Joint 0 (turntable)
        frame0 = ttk.LabelFrame(black_frame, text="Joint 0 (Turntable)")
        frame0.pack(fill="x", padx=10, pady=5)
        self.black_slider0 = ttk.Scale(
            frame0,
            from_=-90,
            to=90,
            orient="horizontal",
            command=self._on_slider_change,
        )
        self.black_slider0.pack(fill="x", padx=5, pady=5)
        self.black_slider0.set(0)
        self.black_label0 = ttk.Label(frame0, text="0.0 deg")
        self.black_label0.pack()

        # Joint 1 (shoulder) - with hard limits indicator
        frame1 = ttk.LabelFrame(
            black_frame,
            text=f"Joint 1 (Shoulder) [HARD: {self.JOINT1_HARD_MIN}-{self.JOINT1_HARD_MAX}]",
        )
        frame1.pack(fill="x", padx=10, pady=5)
        self.black_slider1 = ttk.Scale(
            frame1, from_=0, to=180, orient="horizontal", command=self._on_slider_change
        )
        self.black_slider1.pack(fill="x", padx=5, pady=5)
        self.black_slider1.set(90)
        self.black_label1 = ttk.Label(frame1, text="90.0 deg")
        self.black_label1.pack()
        self.black_limit1_label = ttk.Label(frame1, text="", foreground="red")
        self.black_limit1_label.pack()

        # Joint 2 (elbow) - with dynamic hard limits indicator
        frame2 = ttk.LabelFrame(black_frame, text="Joint 2 (Elbow) [HARD: dynamic]")
        frame2.pack(fill="x", padx=10, pady=5)
        self.black_slider2 = ttk.Scale(
            frame2,
            from_=-90,
            to=90,
            orient="horizontal",
            command=self._on_slider_change,
        )
        self.black_slider2.pack(fill="x", padx=5, pady=5)
        self.black_slider2.set(0)
        self.black_label2 = ttk.Label(frame2, text="0.0 deg")
        self.black_label2.pack()
        self.black_limit2_label = ttk.Label(
            frame2, text="Current limits: -30.0 to 35.0", foreground="orange"
        )
        self.black_limit2_label.pack()

        # === White Arm Controls ===
        # Joint 4 (turntable)
        frame4 = ttk.LabelFrame(white_frame, text="Joint 4 (Turntable)")
        frame4.pack(fill="x", padx=10, pady=5)
        self.white_slider0 = ttk.Scale(
            frame4,
            from_=-90,
            to=90,
            orient="horizontal",
            command=self._on_slider_change,
        )
        self.white_slider0.pack(fill="x", padx=5, pady=5)
        self.white_slider0.set(0)
        self.white_label0 = ttk.Label(frame4, text="0.0 deg")
        self.white_label0.pack()

        # Joint 5 (shoulder) - with hard limits indicator
        frame5 = ttk.LabelFrame(
            white_frame,
            text=f"Joint 5 (Shoulder) [HARD: {self.JOINT1_HARD_MIN}-{self.JOINT1_HARD_MAX}]",
        )
        frame5.pack(fill="x", padx=10, pady=5)
        self.white_slider1 = ttk.Scale(
            frame5, from_=0, to=180, orient="horizontal", command=self._on_slider_change
        )
        self.white_slider1.pack(fill="x", padx=5, pady=5)
        self.white_slider1.set(90)
        self.white_label1 = ttk.Label(frame5, text="90.0 deg")
        self.white_label1.pack()
        self.white_limit1_label = ttk.Label(frame5, text="", foreground="red")
        self.white_limit1_label.pack()

        # Joint 6 (elbow) - with dynamic hard limits indicator
        frame6 = ttk.LabelFrame(white_frame, text="Joint 6 (Elbow) [HARD: dynamic]")
        frame6.pack(fill="x", padx=10, pady=5)
        self.white_slider2 = ttk.Scale(
            frame6,
            from_=-90,
            to=90,
            orient="horizontal",
            command=self._on_slider_change,
        )
        self.white_slider2.pack(fill="x", padx=5, pady=5)
        self.white_slider2.set(0)
        self.white_label2 = ttk.Label(frame6, text="0.0 deg")
        self.white_label2.pack()
        self.white_limit2_label = ttk.Label(
            frame6, text="Current limits: -30.0 to 35.0", foreground="orange"
        )
        self.white_limit2_label.pack()

    def _on_slider_change(self, _=None):
        if not self._ui_ready:
            return

        # Black arm values
        self.black_joint0_deg = float(self.black_slider0.get())
        self.black_joint1_deg = float(self.black_slider1.get())
        self.black_joint2_deg = float(self.black_slider2.get())

        # White arm values
        self.white_joint0_deg = float(self.white_slider0.get())
        self.white_joint1_deg = float(self.white_slider1.get())
        self.white_joint2_deg = float(self.white_slider2.get())

        # Update black arm labels
        self.black_label0.config(text=f"{self.black_joint0_deg:.1f} deg")
        self.black_label1.config(text=f"{self.black_joint1_deg:.1f} deg")
        self.black_label2.config(text=f"{self.black_joint2_deg:.1f} deg")

        # Update white arm labels
        self.white_label0.config(text=f"{self.white_joint0_deg:.1f} deg")
        self.white_label1.config(text=f"{self.white_joint1_deg:.1f} deg")
        self.white_label2.config(text=f"{self.white_joint2_deg:.1f} deg")

        # Check and display hard limit warnings for black arm
        self._update_limit_warnings(
            "black",
            self.black_joint1_deg,
            self.black_joint2_deg,
            self.black_limit1_label,
            self.black_limit2_label,
        )

        # Check and display hard limit warnings for white arm
        self._update_limit_warnings(
            "white",
            self.white_joint1_deg,
            self.white_joint2_deg,
            self.white_limit1_label,
            self.white_limit2_label,
        )

        self._send_to_arm()

    def _update_limit_warnings(
        self, arm_name, joint1_deg, joint2_deg, limit1_label, limit2_label
    ):
        """Update hard limit warning labels"""
        # Joint 1 (shoulder) warning
        if joint1_deg < self.JOINT1_HARD_MIN or joint1_deg > self.JOINT1_HARD_MAX:
            limit1_label.config(text="WARNING: Outside hard limits!")
        else:
            limit1_label.config(text="")

        # Joint 2 (elbow) dynamic limits
        j2_lower, j2_upper = self._get_joint2_limits(joint1_deg)
        limit2_label.config(text=f"Current limits: {j2_lower:.1f} to {j2_upper:.1f}")

        if joint2_deg < j2_lower or joint2_deg > j2_upper:
            limit2_label.config(
                text=f"WARNING: Outside limits [{j2_lower:.1f}, {j2_upper:.1f}]!",
                foreground="red",
            )
        else:
            limit2_label.config(foreground="orange")

    def _send_to_arm(self):
        if self.serial_port is None:
            return

        # Black arm servos (0, 1, 2)
        black_servo0 = round(self.black_joint0_deg * self.TICK_PER_DEG + 1500)
        black_servo1 = round(-(self.black_joint1_deg - 90) * self.TICK_PER_DEG + 1500)
        black_servo2 = round(-self.black_joint2_deg * self.TICK_PER_DEG + 1500)

        # White arm servos (4, 5, 6)
        white_servo0 = round(self.white_joint0_deg * self.TICK_PER_DEG + 1500)
        white_servo1 = round(-(self.white_joint1_deg - 90) * self.TICK_PER_DEG + 1500)
        white_servo2 = round(
            -(self.white_joint2_deg * self.TICK_PER_DEG * 180 / 324) + 1500
        )

        try:
            # Send black arm commands
            self.serial_port.write(f"0{black_servo0:04d}".encode())
            self.serial_port.write(f"9{black_servo1:04d}".encode())
            self.serial_port.write(f"2{black_servo2:04d}".encode())
            print(
                f"Sending black servos: {black_servo0}, {black_servo1}, {black_servo2}"
            )
            for _ in range(3):
                self.serial_port.readline()

            # Send white arm commands
            self.serial_port.write(f"8{white_servo0:04d}".encode())
            self.serial_port.write(f"5{white_servo1:04d}".encode())
            self.serial_port.write(f"6{white_servo2:04d}".encode())
            print(
                f"Sending white servos: {white_servo0}, {white_servo1}, {white_servo2}"
            )
            for _ in range(3):
                self.serial_port.readline()
        except Exception as e:
            print(f"Serial error: {e}")

    def run(self):
        self.root.mainloop()
        if self.serial_port:
            self.serial_port.close()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Arm limit calibration UI")
    parser.add_argument("--port", default="/dev/cu.usbserial-0001", help="Serial port")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate")
    args = parser.parse_args()

    ui = LimitCalibrationUI(port=args.port, baudrate=args.baud)
    ui.run()
