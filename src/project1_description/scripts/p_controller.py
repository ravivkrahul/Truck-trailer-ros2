#!/usr/bin/env python3
"""
P Controller Navigation Node for ROS2
This node implements a proportional controller for navigating a robot with steering
to a goal position and orientation using odometry feedback.
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
import math

# Try to import tf_transformations, fall back to transforms3d if not available
try:
    from tf_transformations import euler_from_quaternion
except ImportError:
    from transforms3d.euler import quat2euler

    def euler_from_quaternion(q):
        """
        Convert quaternion to euler angles using transforms3d library
        Args:
            q: Quaternion in [x, y, z, w] format
        Returns:
            tuple: (roll, pitch, yaw) in radians
        """
        # transforms3d uses w,x,y,z order, tf uses x,y,z,w order
        euler = quat2euler([q[3], q[0], q[1], q[2]])
        return euler  # returns (roll, pitch, yaw)


# ==================== CONTROLLER PARAMETERS ====================
# P Controller Gains - tuned for smooth navigation
KP_LINEAR = 3.5  # Proportional gain for linear velocity
KP_ANGULAR = 5.0  # Proportional gain for angular velocity (steering)
KP_HEADING = 9.2  # Proportional gain for final heading alignment

# Velocity limits - prevent excessive speeds
MAX_LINEAR_VEL = 60.0  # Maximum linear velocity command
MAX_STEER_ANGLE = 0.7  # Maximum steering angle in radians (~40 degrees)

# Tolerances - determine when goals are reached
POSITION_TOLERANCE = 0.20  # Position error threshold in meters
HEADING_TOLERANCE = 0.05  # Heading error threshold in radians (~2.9 degrees)


class PControllerNavigation(Node):
    """
    ROS2 Node that implements proportional control for robot navigation
    """

    def __init__(self):
        """Initialize the P Controller Navigation node"""
        super().__init__("p_controller_navigation")

        # ==================== PUBLISHERS ====================
        # Publisher for rear wheel velocities (velocity control)
        self.wheel_velocities_pub = self.create_publisher(
            Float64MultiArray, "/velocity_controller/commands", 10
        )

        # Publisher for front wheel steering angles (position control)
        self.joint_position_pub = self.create_publisher(
            Float64MultiArray, "/position_controller/commands", 10
        )

        # ==================== SUBSCRIBERS ====================
        # Subscribe to odometry data from gazebo_ros_planar_move plugin
        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self.odom_callback, 10
        )

        # ==================== STATE VARIABLES ====================
        # Current robot pose (updated by odometry callback)
        self.current_x = 0.0  # Current x position in meters
        self.current_y = 0.0  # Current y position in meters
        self.current_theta = 0.0  # Current heading in radians
        self.odom_received = False  # Flag to check if odometry data is available

        # ==================== GOAL CONFIGURATION ====================
        # Target pose for the robot to reach
        self.goal_x = 10.0  # Goal x position in meters
        self.goal_y = 10.0  # Goal y position in meters
        self.goal_theta = 0.785  # Goal heading in radians (45 degrees)

        # ==================== CONTROL STATE MACHINE ====================
        # States: MOVING_TO_GOAL -> ALIGNING_HEADING -> DONE
        self.state = "MOVING_TO_GOAL"

        # ==================== CONTROL TIMER ====================
        # Timer for control loop running at 1000 Hz (0.001 second period)
        self.control_timer = self.create_timer(0.001, self.control_loop)

        # Log initialization information
        self.get_logger().info("P Controller Navigation Node Started")
        self.get_logger().info(
            f"Goal: ({self.goal_x}, {self.goal_y}, {math.degrees(self.goal_theta)}°)"
        )
        self.get_logger().info("Using steering control")

    def odom_callback(self, msg):
        """
        Callback function for odometry messages
        Updates the current position and orientation of the robot

        Args:
            msg (Odometry): Odometry message containing pose and twist information
        """
        # Extract position from odometry message
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        # Extract orientation quaternion and convert to euler angles
        orientation_q = msg.pose.pose.orientation
        orientation_list = [
            orientation_q.x,
            orientation_q.y,
            orientation_q.z,
            orientation_q.w,
        ]
        # Convert quaternion to euler angles and extract yaw (heading)
        (_, _, yaw) = euler_from_quaternion(orientation_list)
        self.current_theta = yaw

        # Mark that we've received odometry data
        self.odom_received = True

    def normalize_angle(self, angle):
        """
        Normalize angle to [-pi, pi] range
        This ensures angle wrapping is handled correctly

        Args:
            angle (float): Angle in radians

        Returns:
            float: Normalized angle in [-pi, pi] range
        """
        # Wrap angle if it's greater than pi
        while angle > math.pi:
            angle -= 2.0 * math.pi
        # Wrap angle if it's less than -pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def control_loop(self):
        """
        Main control loop executed at 1000 Hz
        Implements a state machine for navigation:
        1. MOVING_TO_GOAL: Drive towards goal position
        2. ALIGNING_HEADING: Rotate to match goal orientation
        3. DONE: Goal reached, stop robot
        """
        # Wait until we have odometry data
        if not self.odom_received:
            self.get_logger().warn(
                "Waiting for odometry data...", throttle_duration_sec=2.0
            )
            return

        # ==================== CALCULATE ERRORS ====================
        # Calculate position error (distance to goal)
        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y
        distance_error = math.sqrt(dx**2 + dy**2)

        # Calculate heading error (angle to point towards goal)
        angle_to_goal = math.atan2(dy, dx)
        heading_error = self.normalize_angle(angle_to_goal - self.current_theta)

        # Calculate final heading error (difference from goal orientation)
        final_heading_error = self.normalize_angle(self.goal_theta - self.current_theta)

        # ==================== STATE MACHINE ====================
        if self.state == "MOVING_TO_GOAL":
            """
            State 1: Moving to goal position
            Robot drives towards goal while steering to face the goal
            """
            # Check if robot reached position tolerance
            if distance_error < POSITION_TOLERANCE:
                # Transition to heading alignment state
                self.state = "ALIGNING_HEADING"
                self.get_logger().info("✓ Reached position! Now aligning heading...")
            else:
                # ==================== P CONTROLLER FOR POSITION ====================
                # Calculate linear velocity proportional to distance error
                linear_vel = KP_LINEAR * distance_error
                # Clamp linear velocity to maximum allowed
                linear_vel = max(-MAX_LINEAR_VEL, min(MAX_LINEAR_VEL, linear_vel))

                # Calculate steering angle proportional to heading error
                steer_angle = KP_ANGULAR * heading_error
                # Clamp steering angle to maximum allowed
                steer_angle = max(-MAX_STEER_ANGLE, min(MAX_STEER_ANGLE, steer_angle))

                # Send commands to robot
                self.send_commands(linear_vel, steer_angle)

                # ==================== LOGGING ====================
                # Log progress every 50 iterations (approximately 1 second at 50 Hz)
                if hasattr(self, "log_counter"):
                    self.log_counter += 1
                else:
                    self.log_counter = 0

                if self.log_counter % 50 == 0:
                    self.get_logger().info(
                        f"Position: ({self.current_x:.2f}, {self.current_y:.2f}), "
                        f"orientation: {math.degrees(self.current_theta):.1f}°, "
                        f"Distance: {distance_error:.2f}m, "
                        f"Heading error: {math.degrees(heading_error):.1f}°"
                        f"Target Pose: {self.goal_x, self.goal_y, self.goal_theta}"
                    )

        elif self.state == "ALIGNING_HEADING":
            """
            State 2: Aligning to goal heading
            Robot rotates in place (with small forward velocity) to match goal orientation
            """
            # Check if heading is within tolerance
            if abs(final_heading_error) < HEADING_TOLERANCE:
                # Transition to done state
                self.state = "DONE"
                self.get_logger().info("✓✓ Goal reached! Stopping...")
                self.send_commands(0.0, 0.0)
            else:
                # ==================== P CONTROLLER FOR HEADING ====================
                # Use small forward velocity to allow steering to work
                # Higher velocity for larger errors, lower for fine adjustments
                linear_vel = 2.0 if abs(final_heading_error) > 0.2 else 1.0

                # Calculate steering angle proportional to heading error
                steer_angle = KP_HEADING * final_heading_error
                # Clamp steering angle to maximum allowed
                steer_angle = max(-MAX_STEER_ANGLE, min(MAX_STEER_ANGLE, steer_angle))

                # Send commands to robot
                self.send_commands(linear_vel, steer_angle)

                # ==================== LOGGING ====================
                # Log alignment progress every 25 iterations
                if hasattr(self, "align_counter"):
                    self.align_counter += 1
                else:
                    self.align_counter = 0

                if self.align_counter % 25 == 0:
                    self.get_logger().info(
                        f"Aligning heading... Error: {math.degrees(final_heading_error):.1f}°"
                    )

        elif self.state == "DONE":
            """
            State 3: Goal reached
            Robot stops and maintains zero velocity
            """
            # Keep sending zero commands to ensure robot stays stopped
            self.send_commands(0.0, 0.0)

    

    def send_commands(self, linear_vel, steer_angle):
        """
        Send velocity and steering commands to the robot

        Control architecture:
        - Rear wheels (4 wheels): Controlled by velocity commands (drive motors)
        - Front wheels (2 wheels): Controlled by position commands (steering servos)

        Args:
            linear_vel (float): Desired linear velocity in m/s
            steer_angle (float): Desired center steering angle in radians
        """

        # ==================== REAR WHEEL VELOCITY COMMANDS ====================
        # Publish velocities for all 6 velocity-controlled joints
        # Order: [wheel_3_rotate, wheel_4_rotate, trailer_1_left, trailer_1_right,
        #         trailer_2_left, trailer_2_right]
        wheel_velocities = Float64MultiArray()
        wheel_velocities.data = [
            linear_vel,  # Main rear left wheel
            linear_vel,  # Main rear right wheel
            linear_vel * 0.3,  # Trailer 1 left wheel (reduced speed)
            linear_vel * 0.3,  # Trailer 1 right wheel (reduced speed)
            linear_vel * 0.3,  # Trailer 2 left wheel (reduced speed)
            linear_vel * 0.3,  # Trailer 2 right wheel (reduced speed)
        ]
        self.wheel_velocities_pub.publish(wheel_velocities)
        

        # Publish front wheel steering angles
        # Order: [wheel_1_turn (left), wheel_2_turn (right)]
        joint_positions = Float64MultiArray()
        joint_positions.data = [steer_angle, steer_angle]
        self.joint_position_pub.publish(joint_positions)


def main(args=None):
    """
    Main function to initialize and run the P Controller Navigation node

    Args:
        args: Command line arguments (optional)
    """
    # Initialize ROS2 Python client library
    rclpy.init(args=args)

    # Create the navigation node
    node = PControllerNavigation()

    try:
        # Spin the node to process callbacks
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Handle keyboard interrupt (Ctrl+C)
        node.get_logger().info("Keyboard interrupt, shutting down...")
    finally:
        # ==================== CLEANUP ====================
        # Stop the robot before shutting down
        stop_vel = Float64MultiArray()
        stop_vel.data = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # Stop all 6 velocity joints
        stop_pos = Float64MultiArray()
        stop_pos.data = [0.0, 0.0]  # Straighten steering wheels

        # Publish stop commands
        node.wheel_velocities_pub.publish(stop_vel)
        node.joint_position_pub.publish(stop_pos)

        # Destroy node and shutdown ROS2
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
