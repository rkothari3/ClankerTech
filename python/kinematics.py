import math
import numpy as np

class InverseKinematics:

    def __init__(self, robot_x, robot_y, forward_offset, base_height, arm_length, forearm_length):
        self.robot_x = robot_x
        self.robot_y = robot_y
        self.forward_offset = forward_offset
        self.base_height = base_height
        self.arm_length = arm_length
        self.forearm_length = forearm_length

    @staticmethod
    def get_circle_intersections(x0, y0, r0, x1, y1, r1):
        """
        Calculates the intersection points of two circles.
        Circle 1: (x0, y0), radius r0
        Circle 2: (x1, y1), radius r1
        """
        # Distance between centers
        d = math.sqrt((x1 - x0)**2 + (y1 - y0)**2)

        # Check for possible conditions
        if d > r0 + r1:
            # Circles are separate, no intersection
            return None
        if d < abs(r0 - r1):
            # One circle is contained within the other, no intersection
            return None
        if d == 0 and r0 == r1:
            # Circles are coincident, infinite intersection points
            return None

        # Calculate intersection points using the algebra method
        a = (r0**2 - r1**2 + d**2) / (2 * d)
        h = math.sqrt(r0**2 - a**2)
        
        x2 = x0 + a * (x1 - x0) / d
        y2 = y0 + a * (y1 - y0) / d
        
        x3 = x2 + h * (y1 - y0) / d
        y3 = y2 - h * (x1 - x0) / d
        
        x4 = x2 - h * (y1 - y0) / d
        y4 = y2 + h * (x1 - x0) / d
        
        # Return the intersection points
        return [(x3, y3), (x4, y4)]

    def __call__(self, target_x, target_y, target_z) -> tuple[float, float, float] | None:
        angle_vector = (target_x - self.robot_x, target_y - self.robot_y)
        turntable_angle = math.atan2(angle_vector[1], angle_vector[0])

        arm_extension_length = math.hypot(angle_vector[0], angle_vector[1]) - self.forward_offset

        gripper_circle_pos = (arm_extension_length, target_z - self.base_height)

        if intersections := self.get_circle_intersections(gripper_circle_pos[0], gripper_circle_pos[1], self.forearm_length, 0, 0, self.arm_length):
            i1, i2 = intersections
        else:
            return None
        intermediate_point = i1 if i1[1] > i2[1] else i2

        shoulder_angle = math.atan2(intermediate_point[1], intermediate_point[0])
        elbow_angle = math.atan2(gripper_circle_pos[1] - intermediate_point[1], gripper_circle_pos[0] - intermediate_point[0])

        return turntable_angle, shoulder_angle, elbow_angle

import matplotlib.pyplot as plt 
def plot_arm(a0, a1, a2, ik: InverseKinematics):               
        fig = plt.figure(figsize=(7, 7))
        ax = fig.add_subplot(projection="3d")
        for_vec = np.array([
            ik.forward_offset, 
            ik.forward_offset + math.cos(a1)*ik.arm_length, 
            ik.forward_offset + math.cos(a1)*ik.arm_length + math.cos(a2)*ik.forearm_length
        ])
        ax.plot(
            for_vec * math.cos(a0),
            for_vec * math.sin(a0),
            [ik.base_height, ik.base_height + math.sin(a1)*ik.arm_length, ik.base_height + math.sin(a1)*ik.arm_length + math.sin(a2)*ik.forearm_length]
        )
        plt.show()

if __name__ == "__main__":
    

    ik = InverseKinematics(0, 0, 5, 5, 8, 6)

    
    vals = ik(12, 8, 4)
    print(vals)
    plot_arm(vals[0], vals[1], vals[2], ik)