import math
import time
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Wedge, Circle
from matplotlib.widgets import Slider
from mpl_toolkits.mplot3d import Axes3D
from kinematics import InverseKinematics


class ArmVisualizer:
    """Real-time visualization for the RobotArm class."""

    def __init__(self, arm):
        self.arm = arm
        self.ik = arm.ik

        # Store history for trails
        self.position_history = []
        self.max_history = 50

        # Setup the figure with subplots
        self.fig = plt.figure(figsize=(14, 10))
        self.fig.suptitle("Robot Arm Visualization", fontsize=14, fontweight="bold")

        # 3D arm view (top left)
        self.ax_3d = self.fig.add_subplot(2, 2, 1, projection="3d")

        # Top-down view (top right)
        self.ax_top = self.fig.add_subplot(2, 2, 2)

        # Side view (bottom left)
        self.ax_side = self.fig.add_subplot(2, 2, 3)

        # Joint angles display (bottom right)
        self.ax_angles = self.fig.add_subplot(2, 2, 4)

        plt.tight_layout(rect=[0, 0.03, 1, 0.95])

    def compute_arm_points(self, angles):
        """Compute 3D points for arm segments given joint angles."""
        a0, a1, a2 = angles  # turntable, shoulder, elbow (radians)

        # Base position
        base = np.array([self.ik.robot_x, self.ik.robot_y, 0])

        # Shoulder position (at base height, with forward offset)
        shoulder = np.array(
            [
                self.ik.robot_x + self.ik.forward_offset * math.cos(a0),
                self.ik.robot_y + self.ik.forward_offset * math.sin(a0),
                self.ik.base_height,
            ]
        )

        # Elbow position
        elbow = np.array(
            [
                shoulder[0] + self.ik.arm_length * math.cos(a1) * math.cos(a0),
                shoulder[1] + self.ik.arm_length * math.cos(a1) * math.sin(a0),
                shoulder[2] + self.ik.arm_length * math.sin(a1),
            ]
        )

        # End effector position
        end_effector = np.array(
            [
                elbow[0] + self.ik.forearm_length * math.cos(a2) * math.cos(a0),
                elbow[1] + self.ik.forearm_length * math.cos(a2) * math.sin(a0),
                elbow[2] + self.ik.forearm_length * math.sin(a2),
            ]
        )

        return base, shoulder, elbow, end_effector

    def draw_3d_arm(self, current_pos, target_pos, angles, cmd_deg, unlimited_deg):
        """Draw the 3D arm view."""
        self.ax_3d.clear()

        # Compute arm points
        base, shoulder, elbow, end_effector = self.compute_arm_points(angles)

        # Draw arm segments
        # Base to shoulder (vertical post)
        self.ax_3d.plot(
            [base[0], shoulder[0]],
            [base[1], shoulder[1]],
            [base[2], shoulder[2]],
            "k-",
            linewidth=4,
            label="Base",
        )

        # Shoulder to elbow (upper arm)
        self.ax_3d.plot(
            [shoulder[0], elbow[0]],
            [shoulder[1], elbow[1]],
            [shoulder[2], elbow[2]],
            "b-",
            linewidth=6,
            label="Upper Arm",
        )

        # Elbow to end effector (forearm)
        self.ax_3d.plot(
            [elbow[0], end_effector[0]],
            [elbow[1], end_effector[1]],
            [elbow[2], end_effector[2]],
            "c-",
            linewidth=5,
            label="Forearm",
        )

        # Draw joints
        self.ax_3d.scatter(*base, c="gray", s=100, marker="s")
        self.ax_3d.scatter(*shoulder, c="blue", s=80, marker="o")
        self.ax_3d.scatter(*elbow, c="cyan", s=80, marker="o")
        self.ax_3d.scatter(
            *end_effector, c="green", s=100, marker="^", label="End Effector"
        )

        # Draw target position
        self.ax_3d.scatter(
            *target_pos, c="red", s=150, marker="*", label="Target", alpha=0.8
        )

        # Draw current interpolated position
        self.ax_3d.scatter(
            *current_pos, c="orange", s=100, marker="o", label="Current", alpha=0.8
        )

        # Draw position history trail
        if len(self.position_history) > 1:
            trail = np.array(self.position_history)
            self.ax_3d.plot(
                trail[:, 0], trail[:, 1], trail[:, 2], "g--", alpha=0.3, linewidth=1
            )

        # Draw workspace boundary (approximate)
        max_reach = self.ik.arm_length + self.ik.forearm_length + self.ik.forward_offset
        u = np.linspace(0, 2 * np.pi, 30)
        v = np.linspace(0, np.pi / 2, 15)
        x = max_reach * np.outer(np.cos(u), np.sin(v)) + self.ik.robot_x
        y = max_reach * np.outer(np.sin(u), np.sin(v)) + self.ik.robot_y
        z = max_reach * np.outer(np.ones(np.size(u)), np.cos(v))
        self.ax_3d.plot_wireframe(x, y, z, alpha=0.1, color="gray")

        # Set labels and limits
        self.ax_3d.set_xlabel("X (in)")
        self.ax_3d.set_ylabel("Y (in)")
        self.ax_3d.set_zlabel("Z (in)")
        self.ax_3d.set_title("3D Arm View")

        limit = max_reach + 2
        self.ax_3d.set_xlim([-limit / 2, limit])
        self.ax_3d.set_ylim([-limit / 2, limit / 2])
        self.ax_3d.set_zlim([0, limit])
        self.ax_3d.legend(loc="upper left", fontsize=8)

    def draw_top_view(self, current_pos, target_pos, angles):
        """Draw top-down XY view."""
        self.ax_top.clear()

        a0 = angles[0]
        max_reach = self.ik.arm_length + self.ik.forearm_length + self.ik.forward_offset

        # Draw workspace circle
        theta = np.linspace(0, 2 * np.pi, 100)
        self.ax_top.plot(
            max_reach * np.cos(theta) + self.ik.robot_x,
            max_reach * np.sin(theta) + self.ik.robot_y,
            "k--",
            alpha=0.3,
            label="Max Reach",
        )

        # Draw minimum reach
        min_reach = abs(self.ik.arm_length - self.ik.forearm_length)
        self.ax_top.plot(
            min_reach * np.cos(theta) + self.ik.robot_x,
            min_reach * np.sin(theta) + self.ik.robot_y,
            "r--",
            alpha=0.3,
            label="Min Reach",
        )

        # Draw current arm direction
        arm_dir = np.array([math.cos(a0), math.sin(a0)]) * max_reach
        self.ax_top.arrow(
            self.ik.robot_x,
            self.ik.robot_y,
            arm_dir[0] * 0.9,
            arm_dir[1] * 0.9,
            head_width=0.5,
            head_length=0.3,
            fc="blue",
            ec="blue",
            alpha=0.5,
        )

        # Draw base
        self.ax_top.scatter(
            self.ik.robot_x, self.ik.robot_y, c="gray", s=200, marker="s", zorder=5
        )

        # Draw target
        self.ax_top.scatter(
            target_pos[0], target_pos[1], c="red", s=150, marker="*", label="Target"
        )

        # Draw current position
        self.ax_top.scatter(
            current_pos[0],
            current_pos[1],
            c="green",
            s=100,
            marker="o",
            label="Current",
        )

        # Draw history trail
        if len(self.position_history) > 1:
            trail = np.array(self.position_history)
            self.ax_top.plot(trail[:, 0], trail[:, 1], "g--", alpha=0.3, linewidth=1)

        self.ax_top.set_xlabel("X (in)")
        self.ax_top.set_ylabel("Y (in)")
        self.ax_top.set_title(f"Top View (Turntable: {math.degrees(a0):.1f}deg)")
        self.ax_top.set_aspect("equal")
        self.ax_top.grid(True, alpha=0.3)
        self.ax_top.legend(loc="upper right", fontsize=8)

        limit = max_reach + 2
        self.ax_top.set_xlim([-limit / 2, limit])
        self.ax_top.set_ylim([-limit / 2, limit / 2])

    def draw_side_view(self, current_pos, target_pos, angles, cmd_deg):
        """Draw side view showing arm in the plane of extension."""
        self.ax_side.clear()

        a0, a1, a2 = angles

        # Project to the arm's plane (extension vs height)
        base, shoulder, elbow, end_effector = self.compute_arm_points(angles)

        # Convert to 2D side view (horizontal distance from base, height)
        def to_side_view(point):
            dx = point[0] - self.ik.robot_x
            dy = point[1] - self.ik.robot_y
            horiz = math.sqrt(dx * dx + dy * dy)
            return horiz, point[2]

        base_2d = to_side_view(base)
        shoulder_2d = to_side_view(shoulder)
        elbow_2d = to_side_view(elbow)
        end_2d = to_side_view(end_effector)
        target_2d = to_side_view(target_pos)
        current_2d = to_side_view(current_pos)

        # Draw arm segments
        self.ax_side.plot(
            [base_2d[0], shoulder_2d[0]],
            [base_2d[1], shoulder_2d[1]],
            "k-",
            linewidth=4,
        )
        self.ax_side.plot(
            [shoulder_2d[0], elbow_2d[0]],
            [shoulder_2d[1], elbow_2d[1]],
            "b-",
            linewidth=6,
            label=f"Shoulder: {cmd_deg[1]:.1f}deg",
        )
        self.ax_side.plot(
            [elbow_2d[0], end_2d[0]],
            [elbow_2d[1], end_2d[1]],
            "c-",
            linewidth=5,
            label=f"Elbow: {cmd_deg[2]:.1f}deg",
        )

        # Draw joints
        self.ax_side.scatter(*shoulder_2d, c="blue", s=80, zorder=5)
        self.ax_side.scatter(*elbow_2d, c="cyan", s=80, zorder=5)
        self.ax_side.scatter(*end_2d, c="green", s=100, marker="^", zorder=5)

        # Draw target and current
        self.ax_side.scatter(*target_2d, c="red", s=150, marker="*", label="Target")
        self.ax_side.scatter(
            *current_2d, c="orange", s=100, marker="o", label="Current"
        )

        # Draw limit zones for shoulder (joint 1)
        # Shoulder limits: 60 to 150 degrees
        shoulder_min, shoulder_max = 60, 150
        for limit_angle in [shoulder_min, shoulder_max]:
            rad = math.radians(180 - limit_angle)
            x_end = self.ik.forward_offset + self.ik.arm_length * math.cos(rad)
            y_end = self.ik.base_height + self.ik.arm_length * math.sin(rad)
            self.ax_side.plot(
                [self.ik.forward_offset, x_end],
                [self.ik.base_height, y_end],
                "r--",
                alpha=0.3,
                linewidth=2,
            )

        self.ax_side.set_xlabel("Horizontal Distance (in)")
        self.ax_side.set_ylabel("Height (in)")
        self.ax_side.set_title("Side View (Arm Plane)")
        self.ax_side.set_aspect("equal")
        self.ax_side.grid(True, alpha=0.3)
        self.ax_side.legend(loc="upper right", fontsize=8)

        max_reach = self.ik.arm_length + self.ik.forearm_length + self.ik.forward_offset
        self.ax_side.set_xlim([-2, max_reach + 2])
        self.ax_side.set_ylim([-2, max_reach])

    def draw_angle_gauges(self, cmd_deg, unlimited_deg):
        """Draw joint angle gauges with limits."""
        self.ax_angles.clear()
        self.ax_angles.set_xlim(0, 10)
        self.ax_angles.set_ylim(0, 10)
        self.ax_angles.axis("off")
        self.ax_angles.set_title("Joint Angles & Limits", fontweight="bold")

        # Joint configurations
        joints = [
            {
                "name": "J0: Turntable",
                "current": cmd_deg[0],
                "unlimited": unlimited_deg[0],
                "min": -180,
                "max": 180,
                "center": (2, 7),
                "color": "purple",
            },
            {
                "name": "J1: Shoulder",
                "current": cmd_deg[1],
                "unlimited": unlimited_deg[1],
                "min": 60,
                "max": 150,
                "center": (5, 7),
                "color": "blue",
            },
            {
                "name": "J2: Elbow",
                "current": cmd_deg[2],
                "unlimited": unlimited_deg[2],
                "min": -30,  # Varies with shoulder, using approximate
                "max": 55,
                "center": (8, 7),
                "color": "cyan",
            },
        ]

        for joint in joints:
            cx, cy = joint["center"]
            radius = 1.2

            # Draw full range arc (gray background)
            arc_bg = Wedge(
                (cx, cy),
                radius,
                0,
                360,
                width=0.3,
                facecolor="lightgray",
                edgecolor="gray",
            )
            self.ax_angles.add_patch(arc_bg)

            # Draw valid range arc
            # Map angle range to arc degrees (0 is right, counterclockwise)
            range_size = joint["max"] - joint["min"]
            start_arc = 90 - joint["max"]
            end_arc = 90 - joint["min"]
            arc_valid = Wedge(
                (cx, cy),
                radius,
                start_arc,
                end_arc,
                width=0.3,
                facecolor="lightgreen",
                edgecolor="green",
                alpha=0.5,
            )
            self.ax_angles.add_patch(arc_valid)

            # Draw current angle indicator
            angle_rad = math.radians(90 - joint["current"])
            ind_x = cx + (radius - 0.15) * math.cos(angle_rad)
            ind_y = cy + (radius - 0.15) * math.sin(angle_rad)
            self.ax_angles.plot(
                [cx, ind_x], [cy, ind_y], color=joint["color"], linewidth=3
            )
            self.ax_angles.scatter(ind_x, ind_y, c=joint["color"], s=50, zorder=5)

            # Draw unlimited angle if different (in red)
            if abs(joint["current"] - joint["unlimited"]) > 0.1:
                ul_rad = math.radians(90 - joint["unlimited"])
                ul_x = cx + radius * math.cos(ul_rad)
                ul_y = cy + radius * math.sin(ul_rad)
                self.ax_angles.plot(
                    [cx, ul_x], [cy, ul_y], "r--", linewidth=2, alpha=0.5
                )
                self.ax_angles.scatter(ul_x, ul_y, c="red", s=30, marker="x", zorder=5)

            # Labels
            self.ax_angles.text(
                cx, cy - 1.8, joint["name"], ha="center", fontsize=9, fontweight="bold"
            )
            self.ax_angles.text(
                cx, cy - 2.2, f"{joint['current']:.1f}deg", ha="center", fontsize=10
            )

            # Limit labels
            self.ax_angles.text(
                cx - radius - 0.3,
                cy,
                f"{joint['min']}",
                ha="right",
                fontsize=7,
                color="gray",
            )
            self.ax_angles.text(
                cx + radius + 0.3,
                cy,
                f"{joint['max']}",
                ha="left",
                fontsize=7,
                color="gray",
            )

        # Add info text
        info_y = 3
        self.ax_angles.text(
            5,
            info_y + 1,
            "Angle Info",
            ha="center",
            fontsize=11,
            fontweight="bold",
        )

        # Check for limit hits
        limit_hit = any([abs(c - u) > 0.001 for c, u in zip(cmd_deg, unlimited_deg)])
        status_color = "red" if limit_hit else "green"
        status_text = "LIMIT HIT!" if limit_hit else "Within Limits"
        self.ax_angles.text(
            5,
            info_y,
            status_text,
            ha="center",
            fontsize=12,
            color=status_color,
            fontweight="bold",
        )

        # Show commanded vs unlimited
        self.ax_angles.text(1, info_y - 1, "Commanded:", fontsize=9, color="black")
        self.ax_angles.text(
            1,
            info_y - 1.5,
            f"  [{cmd_deg[0]:.1f}, {cmd_deg[1]:.1f}, {cmd_deg[2]:.1f}]",
            fontsize=8,
            fontfamily="monospace",
        )

        self.ax_angles.text(5.5, info_y - 1, "Unlimited:", fontsize=9, color="gray")
        self.ax_angles.text(
            5.5,
            info_y - 1.5,
            f"  [{unlimited_deg[0]:.1f}, {unlimited_deg[1]:.1f}, {unlimited_deg[2]:.1f}]",
            fontsize=8,
            fontfamily="monospace",
            color="gray",
        )

    def update(self):
        """Update the visualization with current arm state."""
        # Get current interpolated position
        ct = time.time()
        progress = (ct - self.arm.initial_time) / (
            self.arm.target_time - self.arm.initial_time
        )
        progress = np.clip(progress, 0, 1)
        current_pos = (
            self.arm.target_pos - self.arm.initial_pos
        ) * progress + self.arm.initial_pos

        # Compute IK
        angles = self.ik(current_pos[0], current_pos[1], current_pos[2])
        if angles is None:
            angles = self.ik(*self.arm.last_commanded_pos)
            if angles is None:
                return

        # Convert to degrees with limits (same logic as arm.py)
        cmd_deg = [
            math.degrees(angles[0]),
            math.degrees(angles[1]),
            -math.degrees(angles[2]),
        ]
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

        # Update position history
        self.position_history.append(current_pos.copy())
        if len(self.position_history) > self.max_history:
            self.position_history.pop(0)

        # Draw all views
        self.draw_3d_arm(
            current_pos, self.arm.target_pos, angles, cmd_deg, unlimited_deg
        )
        self.draw_top_view(current_pos, self.arm.target_pos, angles)
        self.draw_side_view(current_pos, self.arm.target_pos, angles, cmd_deg)
        self.draw_angle_gauges(cmd_deg, unlimited_deg)

        self.fig.canvas.draw_idle()
        plt.pause(0.01)

    def run(self, update_interval=0.05):
        """Run the visualization loop."""
        plt.ion()
        plt.show()

        try:
            while plt.fignum_exists(self.fig.number):
                self.update()
                time.sleep(update_interval)
        except KeyboardInterrupt:
            pass

        plt.ioff()
        plt.close()


# Demo/test mode - mirrors arm.py behavior exactly
if __name__ == "__main__":
    import serial
    from arm import RobotArm

    # Connect to serial port (same as arm.py)
    serialPort = serial.Serial(port="/dev/cu.usbserial-0001", baudrate=115200)

    # Create arm instance (same as arm.py)
    arm = RobotArm(0, 0, 0)

    # Create visualizer
    viz = ArmVisualizer(arm)

    # Same goals as arm.py
    goals = [
        (8, 0, 2.5),
        (8, 0, 8.5),
    ]

    arm.set_target(*goals[0])
    goals.pop(0)

    print("Robot Arm Visualizer")
    print("Controlling arm via serial port")
    print("-" * 40)

    plt.ion()
    plt.show()

    try:
        while plt.fignum_exists(viz.fig.number):
            # Update arm and get servo commands (same as arm.py)
            cmd = arm.update()

            # Send commands to serial port (same as arm.py)
            serialPort.write(f"0{cmd[0]:04d}".encode())
            serialPort.write(f"1{cmd[1]:04d}".encode())
            serialPort.write(f"2{cmd[2]:04d}".encode())
            data = serialPort.readline(), serialPort.readline(), serialPort.readline()

            # Update visualization
            viz.update()

            # Same logic as arm.py - move to next goal when at target
            if arm.at_target and len(goals) > 0:
                print(f"New goal! {goals[0]}")
                arm.set_target(*goals[0])
                goals.pop(0)

    except KeyboardInterrupt:
        print("\nExiting...")

    serialPort.close()
    plt.ioff()
    plt.close()
