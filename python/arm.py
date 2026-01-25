import math
import time

import numpy as np
import serial
from kinematics import InverseKinematics


def printify(x):
    return ", ".join([f"{i:.3f}" for i in x])


class RobotArm:
    IDLE_POS = np.array([6, 0, 10])
    IN_PER_SEC = 4
    TICK_PER_DEG = 10

    def __init__(self, x, y, orientation, visualize=False, scaleElbow=False):
        self.ik = InverseKinematics(x, y, 0, 3.693, 5.31496, 5.7874)
        self.orientation = orientation

        self.target_pos = self.IDLE_POS.copy()
        self.target_time = time.time()

        self.initial_pos = self.IDLE_POS.copy()
        self.initial_time = time.time() - 2

        self.last_commanded_pos = self.IDLE_POS
        self.iteration = 0
        self.scaleElbow = scaleElbow

        # Visualization
        self.visualizer = None
        if visualize:
            from visualizer import ArmVisualizer

            self.visualizer = ArmVisualizer(self)

    def update(self) -> tuple[float, float, float]:
        ct = time.time()
        progress = (ct - self.initial_time) / (self.target_time - self.initial_time)
        progress = np.clip(progress, 0, 1)

        target = (self.target_pos - self.initial_pos) * progress + self.initial_pos

        cmd = self.ik(target[0], target[1], target[2])
        if cmd == None:
            cmd = self.ik(*self.last_commanded_pos)
        else:
            self.last_commanded_pos = target

        # Convert to degrees and add safety constraints
        cmd_deg = [math.degrees(cmd[0]), math.degrees(cmd[1]), -math.degrees(cmd[2])]
        unlimited_deg = [i for i in cmd_deg]
        unlimited_deg[1] = 180 - unlimited_deg[1]
        cmd_deg[1] = np.clip(180 - cmd_deg[1], 60, 150)
        cmd_2_ul = (
            35
            if cmd_deg[1] < 90
            else (55 if cmd_deg[1] > 135 else 0.4469 * cmd_deg[1] - 3.603)
        )
        cmd_2_ll = (
            -30
            if cmd_deg[1] < 90
            else (-5 if cmd_deg[1] > 150 else cmd_deg[1] * 0.4166667 - 67.5)
        )
        cmd_deg[2] = np.clip(cmd_deg[2], cmd_2_ll, cmd_2_ul)

        if any([abs(i - j) > 0.001 for i, j in zip(cmd_deg, unlimited_deg)]):
            print(f"LIMIT HIT! {cmd_deg} {unlimited_deg}")

        if self.scaleElbow:
            servo_pos = [
                (cmd_deg[0] - self.orientation) * self.TICK_PER_DEG + 1500,
                (cmd_deg[1] - 90) * self.TICK_PER_DEG + 1500,
                -(cmd_deg[2] * self.TICK_PER_DEG * 180.0 / 324.0) + 1575.55556,
            ]
        else:
            servo_pos = [
                (cmd_deg[0] - self.orientation) * self.TICK_PER_DEG + 1500,
                (cmd_deg[1] - 90) * self.TICK_PER_DEG + 1500,
                -(cmd_deg[2] * self.TICK_PER_DEG) + 1636,
            ]

        servo_pos = [round(i) for i in servo_pos]
        # print(printify(target), printify(unlimited_deg), printify(cmd_deg), servo_pos)

        # Update visualization
        if self.iteration % 10 == 0 and self.visualizer:
            self.visualizer.update(target, cmd_deg, unlimited_deg)

        self.iteration += 1
        return servo_pos

    @property
    def at_target(self):
        return time.time() > self.target_time + 0.75

    def set_target(self, x, y, z):
        target = np.array([x, y, z])
        self.target_pos = target
        self.initial_pos = self.last_commanded_pos
        self.initial_time = time.time()

        self.target_time = (
            self.initial_time
            + np.linalg.norm(self.target_pos - self.initial_pos) / self.IN_PER_SEC
        )


if __name__ == "__main__":
    serialPort = serial.Serial(port="/dev/cu.usbserial-0001", baudrate=115200)

    black = RobotArm(0, 0, 0, visualize=False)
    white = RobotArm(0, 0, 0, visualize=False, scaleElbow=True)

    whitegoals = [
        (8, 0, 2.5),
        (8, 0, 8.5),
    ]
    blackgoals = [
        (8, 0, 2.5),
        (8, 0, 8.5),
    ]
    white.set_target(*whitegoals.pop(0))
    black.set_target(*blackgoals.pop(0))

    while True:
        start = time.time()
        cmd = black.update()
        # print(cmd)
        serialPort.write(f"0{cmd[0]:04d}".encode())
        serialPort.write(f"9{cmd[1]:04d}".encode())
        serialPort.write(f"2{cmd[2]:04d}".encode())

        cmd = white.update()
        serialPort.write(f"8{cmd[0]:04d}".encode())
        serialPort.write(f"5{cmd[1]:04d}".encode())
        serialPort.write(f"6{cmd[2]:04d}".encode())
        _ = [serialPort.readline() for _ in range(6)]
        # print(*data)

        if white.at_target and len(whitegoals) > 0:
            print(f"New white goal! {whitegoals[0]}")
            white.set_target(*whitegoals.pop(0))
        if black.at_target and len(blackgoals) > 0:
            print(f"New black goal! {blackgoals[0]}")
            black.set_target(*blackgoals.pop(0))

        wait = (1.0 / 100.0) - (time.time() - start)
        if wait > 0:
            time.sleep(wait)
            # print(f"waiting for {wait:.3f} seconds")
