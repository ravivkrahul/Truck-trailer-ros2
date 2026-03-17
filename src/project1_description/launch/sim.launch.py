#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
ROS2 Launch File for Robot Simulation
This launch file sets up a complete simulation environment including:
- Gazebo physics simulator
- Robot model spawning
- ROS2 control controllers
- RViz visualization
- TF tree publishers
"""

# ==================== IMPORTS ====================
# Import required Python and ROS2 launch modules
import os
import random
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
import launch
import launch.conditions
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution, LaunchConfiguration
from launch_ros.actions import Node
import launch_ros.actions
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """
    Generate the launch description for the robot simulation

    Returns:
        LaunchDescription: Complete launch configuration with all nodes
    """

    # ==================== PACKAGE CONFIGURATION ====================
    # Define package names and locate their installation directories
    package_description_name = "project1_description"
    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")
    package_description = get_package_share_directory("project1_description")

    # ==================== GAZEBO ENVIRONMENT SETUP ====================
    # Setup environment variables so Gazebo can find models and plugins
    install_dir = get_package_prefix(package_description_name)
    gazebo_models_path = os.path.join(package_description, "models")

    # Add model paths to GAZEBO_MODEL_PATH environment variable
    # This tells Gazebo where to find model files (.sdf, .urdf, meshes, etc.)
    if "GAZEBO_MODEL_PATH" in os.environ:
        # Append to existing path if already set
        os.environ["GAZEBO_MODEL_PATH"] = (
            os.environ["GAZEBO_MODEL_PATH"]
            + ":"
            + install_dir
            + "/share"
            + ":"
            + gazebo_models_path
        )
    else:
        # Create new path if not already set
        os.environ["GAZEBO_MODEL_PATH"] = (
            install_dir + "/share" + ":" + gazebo_models_path
        )

    # Add plugin library paths to GAZEBO_PLUGIN_PATH
    # This tells Gazebo where to find plugin shared libraries (.so files)
    if "GAZEBO_PLUGIN_PATH" in os.environ:
        # Append to existing path if already set
        os.environ["GAZEBO_PLUGIN_PATH"] = (
            os.environ["GAZEBO_PLUGIN_PATH"] + ":" + install_dir + "/lib"
        )
    else:
        # Create new path if not already set
        os.environ["GAZEBO_PLUGIN_PATH"] = install_dir + "/lib"

    # Print paths to console for debugging purposes
    print("GAZEBO MODELS PATH==" + str(os.environ["GAZEBO_MODEL_PATH"]))
    print("GAZEBO PLUGINS PATH==" + str(os.environ["GAZEBO_PLUGIN_PATH"]))

    # ==================== INCLUDE GAZEBO LAUNCH FILE ====================
    # Include the main Gazebo server and client launch file
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gazebo.launch.py"),
        )
    )

    # ==================== ROBOT DESCRIPTION ====================
    # Define the path to the robot's URDF file
    urdf_file = "robot.urdf"
    robot_desc_path = os.path.join(
        get_package_share_directory(package_description_name), "urdf", urdf_file
    )

    # ==================== CONTROLLER CONFIGURATION ====================
    # Path to the YAML configuration file for ros2_control controllers
    # This file defines position and velocity controllers for wheels
    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare(package_description_name),
            "config",
            "config.yaml",
        ]
    )

    # ==================== SPAWN POSITION AND ORIENTATION ====================
    # Define where the robot will spawn in the Gazebo world
    position = [45.0, 45.0, 0.8]  # [x, y, z] in meters
    orientation = [0.0, 0.0, -1.7]  # [roll, pitch, yaw] in radians
    robot_base_name = "robot_with trailers"

    # Randomize entity name to prevent naming conflicts when spawning multiple robots
    entity_name = robot_base_name + "-" + str(int(random.random() * 100000))

    # ==================== RVIZ CONFIGURATION ====================
    # Path to the RViz configuration file for visualization
    rviz_config_dir = os.path.join(
        get_package_share_directory(package_description_name),
        "rviz",
        "urdf_config_description.rviz",
    )

    # ==================== NODE DEFINITIONS ====================

    # ------------------------------------------------------------------------------
    # 1. ROBOT STATE PUBLISHER
    # Publishes the robot's kinematic tree (TF transforms) based on URDF
    # ------------------------------------------------------------------------------
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        emulate_tty=True,  # Enable terminal output
        parameters=[
            {
                "use_sim_time": True,  # Use simulated time from Gazebo
                "robot_description": Command(
                    ["xacro ", robot_desc_path]
                ),  # Process URDF with xacro
            }
        ],
        output="screen",  # Print output to console
    )

    # ------------------------------------------------------------------------------
    # 2. ROS2 CONTROL NODE
    # Launches the controller manager which manages all hardware interfaces
    # and controllers (velocity controller, position controller)
    # ------------------------------------------------------------------------------
    control_node_remapped = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_controllers],  # Load controller configuration
        output="both",  # Print to both stdout and stderr
        remappings=[("~/robot_description", "/robot_description")],  # Remap topic
    )

    # ------------------------------------------------------------------------------
    # 3. JOINT STATE BROADCASTER SPAWNER
    # Spawns the joint state broadcaster controller which publishes
    # all joint states to the /joint_states topic
    # ------------------------------------------------------------------------------
    spawn_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],  # Name of controller to spawn
        output="screen",
    )

    # ------------------------------------------------------------------------------
    # 4. VELOCITY CONTROLLER SPAWNER
    # Spawns the velocity controller for rear wheels
    # This controller accepts velocity commands on /velocity_controller/commands
    # ------------------------------------------------------------------------------
    robot_velocity_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "velocity_controller",  # Controller name
            "--controller-manager",
            "/controller_manager",  # Controller manager node name
        ],
    )

    # ------------------------------------------------------------------------------
    # 5. POSITION CONTROLLER SPAWNER
    # Spawns the position controller for front wheel steering
    # This controller accepts position commands on /position_controller/commands
    # ------------------------------------------------------------------------------
    robot_position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "position_controller",  # Controller name
            "--controller-manager",
            "/controller_manager",  # Controller manager node name
        ],
    )

    # ------------------------------------------------------------------------------
    # 6. SPAWN ROBOT IN GAZEBO
    # Spawns the robot entity in the Gazebo world using the URDF description
    # ------------------------------------------------------------------------------
    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_entity",
        output="screen",
        arguments=[
            "-entity",  # Flag for entity name
            entity_name,  # Unique robot name
            "-x",  # X position
            str(position[0]),
            "-y",  # Y position
            str(position[1]),
            "-z",  # Z position
            str(position[2]),
            "-R",  # Roll orientation
            str(orientation[0]),
            "-P",  # Pitch orientation
            str(orientation[1]),
            "-Y",  # Yaw orientation
            str(orientation[2]),
            "-topic",  # Topic containing robot description
            "/robot_description",
        ],
    )

    # ------------------------------------------------------------------------------
    # 7. JOINT STATE PUBLISHER
    # Publishes joint states for joints not controlled by ros2_control
    # Only runs if 'gui' launch argument is false
    # ------------------------------------------------------------------------------
    joint_state_publisher_node = launch_ros.actions.Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        condition=launch.conditions.UnlessCondition(LaunchConfiguration("gui")),
    )

    # ------------------------------------------------------------------------------
    # 8. STATIC TRANSFORM: ODOM TO MAP
    # Publishes a static transform from 'map' frame to 'odom' frame
    # This is needed for proper TF tree structure in RViz
    # Arguments: [x, y, z, qx, qy, qz, qw, parent_frame, child_frame]
    # ------------------------------------------------------------------------------
    tf_odom_to_map = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_to_map_publisher",
        output="screen",
        arguments=["1", "0", "0", "0", "0", "1", "map", "odom"],
    )

    # ------------------------------------------------------------------------------
    # 9. RVIZ VISUALIZATION
    # Launches RViz2 for 3D visualization of the robot and sensor data
    # ------------------------------------------------------------------------------
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        name="rviz_node",
        parameters=[{"use_sim_time": True}],  # Sync with simulation time
        arguments=["-d", rviz_config_dir],  # Load RViz configuration file
    )

    # ==================== LAUNCH DESCRIPTION ====================
    # Combine all nodes and launch files into a single launch description
    return LaunchDescription(
        [
            # Declare launch argument for custom world file
            DeclareLaunchArgument(
                name="world",
                default_value=os.path.join(
                    package_description, "worlds", "competition_arena.world"
                ),
                description="SDF world file",
            ),
            gazebo,  # Launch Gazebo simulator
            robot_state_publisher_node,  # Publish robot TF tree
            joint_state_publisher_node,  # Publish joint states
            control_node_remapped,  # Launch controller manager
            spawn_controller,  # Spawn joint state broadcaster
            robot_velocity_controller_spawner,  # Spawn velocity controller
            robot_position_controller_spawner,  # Spawn position controller
            spawn_robot,  # Spawn robot in Gazebo world
            tf_odom_to_map,  # Publish static transform (map->odom)
            rviz_node,  # Launch RViz visualization
        ]
    )
