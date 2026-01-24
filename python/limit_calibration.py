#!/usr/bin/env python3
"""
Limit Calibration UI - Move 3 servos with sliders
"""

import tkinter as tk
from tkinter import ttk
from serial import Serial
import sys


class LimitCalibrationUI:
    TICK_PER_DEG = 10

    def __init__(self, port="/dev/cu.usbserial-0001", baudrate=115200):
        self.root = tk.Tk()
        self.root.title("Arm Limit Calibration")

        try:
            self.serial_port = Serial(port=port, baudrate=baudrate)
            print(f"Connected to {port}")
        except Exception as e:
            print(f"Warning: Could not open serial port: {e}")
            self.serial_port = None

        self.joint0_deg = 0.0
        self.joint1_deg = 90.0
        self.joint2_deg = 0.0

        self._ui_ready = False
        self._build_ui()
        self._ui_ready = True

    def _build_ui(self):
        # Joint 0 (turntable)
        frame0 = ttk.LabelFrame(self.root, text="Joint 0 (Turntable)")
        frame0.pack(fill="x", padx=10, pady=5)
        self.slider0 = ttk.Scale(
            frame0,
            from_=-90,
            to=90,
            orient="horizontal",
            command=self._on_slider_change,
        )
        self.slider0.pack(fill="x", padx=5, pady=5)
        self.slider0.set(0)
        self.label0 = ttk.Label(frame0, text="0.0 deg")
        self.label0.pack()

        # Joint 1 (shoulder)
        frame1 = ttk.LabelFrame(self.root, text="Joint 1 (Shoulder)")
        frame1.pack(fill="x", padx=10, pady=5)
        self.slider1 = ttk.Scale(
            frame1, from_=0, to=180, orient="horizontal", command=self._on_slider_change
        )
        self.slider1.pack(fill="x", padx=5, pady=5)
        self.slider1.set(90)
        self.label1 = ttk.Label(frame1, text="90.0 deg")
        self.label1.pack()

        # Joint 2 (elbow)
        frame2 = ttk.LabelFrame(self.root, text="Joint 2 (Elbow)")
        frame2.pack(fill="x", padx=10, pady=5)
        self.slider2 = ttk.Scale(
            frame2,
            from_=-90,
            to=90,
            orient="horizontal",
            command=self._on_slider_change,
        )
        self.slider2.pack(fill="x", padx=5, pady=5)
        self.slider2.set(0)
        self.label2 = ttk.Label(frame2, text="0.0 deg")
        self.label2.pack()

    def _on_slider_change(self, _=None):
        if not self._ui_ready:
            return
        self.joint0_deg = float(self.slider0.get())
        self.joint1_deg = float(self.slider1.get())
        self.joint2_deg = float(self.slider2.get())

        self.label0.config(text=f"{self.joint0_deg:.1f} deg")
        self.label1.config(text=f"{self.joint1_deg:.1f} deg")
        self.label2.config(text=f"{self.joint2_deg:.1f} deg")

        self._send_to_arm()

    def _send_to_arm(self):
        if self.serial_port is None:
            return

        servo0 = round(self.joint0_deg * self.TICK_PER_DEG + 1500)
        servo1 = round(-(self.joint1_deg - 90) * self.TICK_PER_DEG + 1500)
        servo2 = round(-self.joint2_deg * self.TICK_PER_DEG + 1500)

        try:
            self.serial_port.write(f"0{servo0:04d}".encode())
            self.serial_port.write(f"1{servo1:04d}".encode())
            self.serial_port.write(f"2{servo2:04d}".encode())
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
