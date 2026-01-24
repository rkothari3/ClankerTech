from kinematics import InverseKinematics
import numpy as np
import time
import math
import serial

def printify(x):
    return ", ".join([f"{i:.3f}" for i in x])

class RobotArm:

    IDLE_POS = np.array([0, 6, 11])
    IN_PER_SEC = 2
    TICK_PER_DEG = 10

    def __init__(self, x, y, orientation):
        self.ik = InverseKinematics(x, y, 0, 3.692, 5.31496, 5.7874)
        self.orientation = orientation

        self.target_pos = self.IDLE_POS.copy()
        self.target_time = time.time()

        self.initial_pos = self.IDLE_POS.copy()
        self.initial_time = time.time() - 2

        self.last_commanded_pos = self.IDLE_POS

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
        cmd_deg[1] = np.clip(cmd_deg[1], 45, 150)
        cmd_2_ul = 0.6882*cmd_deg[1] - 26.69
        cmd_2_ll = -20 if cmd_deg[1] < 125 else 0.7500*cmd_deg[1] - 112.1
        cmd_deg[2] = np.clip(cmd_deg[2], cmd_2_ll, cmd_2_ul)
        
        servo_pos = [
            (cmd_deg[0] - self.orientation) * self.TICK_PER_DEG + 1500,
            -(cmd_deg[1] - 90) * self.TICK_PER_DEG + 1500,
            -cmd_deg[2] * self.TICK_PER_DEG + 1500
        ]
        servo_pos = [round(i) for i in servo_pos]
        print(printify(target), printify(unlimited_deg), printify(cmd_deg))

      

        
        return servo_pos
    
    @property
    def at_target(self):
        return time.time() > self.target_time + .25


    def set_target(self, x, y, z):
        target = np.array([x, y, z])
        self.target_pos = target
        self.initial_pos = self.last_commanded_pos
        self.initial_time = time.time()

        self.target_time = self.initial_time + np.linalg.norm(self.target_pos - self.initial_pos) / self.IN_PER_SEC


if __name__ == "__main__":
    serialPort = serial.Serial(port="/dev/cu.usbserial-0001", baudrate=115200)

    arm = RobotArm(0, 0, 0)
    arm.set_target(0, 9, 2.5)

    while True:
        cmd = arm.update()
        #print(cmd)
        serialPort.write(f'0{cmd[0]:04d}'.encode())
        serialPort.write(f'1{cmd[1]:04d}'.encode())
        serialPort.write(f'2{cmd[2]:04d}'.encode())
        print(serialPort.readline(), serialPort.readline(), serialPort.readline())



