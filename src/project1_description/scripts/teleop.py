#!/usr/bin/env python3
"""
Keyboard Teleoperation Node for ROS2
This node allows manual control of a robot with steering using keyboard input.
Controls: W=forward, S=reverse, A=left, D=right, Q/Space=stop, R=reset steering, Esc=quit
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import sys
import select
import tty
import termios
from pynput import keyboard
import math

# ==================== CONTROL PARAMETERS ====================
# Define incremental step sizes for velocity and steering
LIN_VEL_STEP_SIZE = 10  # Linear velocity increment per key press (m/s)
ANG_VEL_STEP_SIZE = (
    0.1  # Angular velocity (steering angle) increment per key press (radians)
)

# ==================== ROBOT PHYSICAL PARAMETERS ====================


class KeyboardControlNode(Node):
    """
    ROS2 Node for keyboard-based teleoperation of an steered robot
    """

    def __init__(self):
        """Initialize the keyboard control node and publishers"""
        super().__init__("keyboard_control_node")

        # ==================== PUBLISHERS ====================
        # Publisher for front wheel steering angles (position control)
        self.joint_position_pub = self.create_publisher(
            Float64MultiArray, "/position_controller/commands", 10
        )

        # Publisher for rear wheel velocities (velocity control)
        self.wheel_velocities_pub = self.create_publisher(
            Float64MultiArray, "/velocity_controller/commands", 10
        )

        # Publisher for joint states (general robot state information)
        self.joint_state_pub = self.create_publisher(JointState, "/joint_states", 10)

        # Save terminal settings to restore later
        self.settings = termios.tcgetattr(sys.stdin)

    def getKey(self):
        """
        Get a single character from keyboard input without waiting for Enter
        Uses raw terminal mode for immediate key detection

        Returns:
            str: The pressed key character, or empty string if no key pressed
        """
        # Set terminal to raw mode (no buffering, no echo)
        tty.setraw(sys.stdin.fileno())

        # Use select to check if input is available (0.1 second timeout)
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)

        if rlist:
            # Read one character from stdin
            key = sys.stdin.read(1)
        else:
            # No key pressed within timeout
            key = ""

        # Restore terminal settings
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def run_keyboard_control(self):
        """
        Main control loop for keyboard teleoperation
        Continuously reads keyboard input and sends corresponding commands to the robot
        """
        # ==================== DISPLAY CONTROL INSTRUCTIONS ====================
        self.msg = """
        Control Your Car!
        ---------------------------
        Moving around:
            w
        a    s    d

        q : force stop

        Esc to quit
        """

        self.get_logger().info(self.msg)

        # ==================== INITIALIZE COMMAND MESSAGES ====================
        joint_positions = Float64MultiArray()  # For steering angles
        wheel_velocities = Float64MultiArray()  # For wheel velocities

        # ==================== INITIALIZE STATE VARIABLES ====================
        linear_vel = 0.0  # Current linear velocity
        steer_angle = 0.0  # Current steering angle

        # ==================== MAIN CONTROL LOOP ====================
        while True:
            # Get keyboard input
            key = self.getKey()

            if key is not None:
                # ==================== HANDLE EXIT CONDITIONS ====================
                if key == "\x1b":  # Escape key pressed
                    self.get_logger().info("Exiting...")
                    break

                elif key == "\x03":  # Ctrl+C pressed
                    # Stop robot before exiting
                    linear_vel = 0.0
                    steer_angle = 0.0

                    self.joint_position_pub.publish(joint_positions)
                    self.wheel_velocities_pub.publish(wheel_velocities)
                    self.get_logger().info("Ctrl+C detected - Exiting...")
                    break

                # ==================== HANDLE MOVEMENT COMMANDS ====================
                elif key == " " or key == "q":  # Space or 'q' to emergency stop
                    linear_vel = 0.0
                    steer_angle = 0.0
                    self.get_logger().info("STOP - All velocities set to zero")

                elif key == "w":  # Forward - increase velocity
                    linear_vel += LIN_VEL_STEP_SIZE
                    print("Steer Angle", steer_angle)
                    print("Linear Velocity", linear_vel)

                elif key == "s":  # Reverse - decrease velocity
                    linear_vel -= LIN_VEL_STEP_SIZE
                    print("Steer Angle", steer_angle)
                    print("Linear Velocity", linear_vel)

                elif key == "d":  # Right - decrease steering angle (turn right)
                    steer_angle -= ANG_VEL_STEP_SIZE
                    print("Steer Angle", steer_angle)
                    print("Linear Velocity", linear_vel)

                elif key == "a":  # Left - increase steering angle (turn left)
                    steer_angle += ANG_VEL_STEP_SIZE
                    print("Steer Angle", steer_angle)
                    print("Linear Velocity", linear_vel)

                elif key == "r":  # Reset steering to center
                    steer_angle = 0.0

                # ==================== APPLY SAFETY LIMITS ====================
                # Clamp linear velocity to safe range
                if linear_vel > 50.0:
                    linear_vel = 50.0
                if linear_vel < -50.0:
                    linear_vel = -50.0

                # Clamp steering angle to safe range
                if steer_angle > 0.6:
                    steer_angle = 0.6
                if steer_angle < -0.6:
                    steer_angle = -0.6

                # ==================== PUBLISH COMMANDS ====================
                # Set wheel velocities (all 6 wheels get same base velocity)
                # Order: [wheel_3_rotate, wheel_4_rotate, trailer_1_left,
                #         trailer_1_right, trailer_2_left, trailer_2_right]
                wheel_velocities.data = [
                    linear_vel,  # Main rear left wheel
                    linear_vel,  # Main rear right wheel
                    linear_vel * 0.3,  # Trailer 1 left wheel (reduced speed)
                    linear_vel * 0.3,  # Trailer 1 right wheel (reduced speed)
                    linear_vel * 0.3,  # Trailer 2 left wheel (reduced speed)
                    linear_vel * 0.3,  # Trailer 2 right wheel (reduced speed)
                ]
                # Set steering angles for front wheels
                # Order: [wheel_1_turn (right), wheel_2_turn (left)]
                joint_positions.data = [steer_angle, steer_angle]

                # Publish to robot
                self.joint_position_pub.publish(joint_positions)
                self.wheel_velocities_pub.publish(wheel_velocities)


def main(args=None):
    """
    Main function to initialize and run the keyboard control node

    Args:
        args: Command line arguments (optional)
    """
    # Initialize ROS2 Python client library
    rclpy.init(args=args)

    # Create keyboard control node
    node = KeyboardControlNode()

    # Run the keyboard control loop
    node.run_keyboard_control()

    # Cleanup
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
