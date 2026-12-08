import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, EnvironmentVariable
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    # Set model directory explicitly for Gazebo to find the models
    models_dir = PathJoinSubstitution([
        FindPackageShare("final_demo"),
        "model"
    ])
    set_model_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[models_dir, ":", EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value="")]
    )

    # Initialize controller arguments
    initial_joint_controllers = PathJoinSubstitution(
        [FindPackageShare("final_demo"), "config", "controllers.yaml"]
    )

    # World file
    world_file = os.path.join(
        get_package_share_directory("final_demo"), "world", "workcell.sdf"
    )

    # RViz config
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("final_demo"), "config", "config.rviz"]
    )

    # Find the robot description file
    # Use camera and gripper
    robot_description_xacro = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("franka_description"),
                 "urdf",
                 "effort_fr3_arm.urdf.xacro"]
            ),
            " ",
            "sim_ignition:=true",
            " ",
            "simulation_controllers:=",
            initial_joint_controllers,
            " ",
            "effort_commands:=true",
            " ",
            "end_effector:=gripper",
            " ",
            "camera:=true"
        ]
    )

    # Nodes
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"use_sim_time": True,
                    "robot_description": ParameterValue(robot_description_xacro, value_type=str)
        }],
        remappings=[("robot_description", "robot_description")]
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    demo_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["demo_controller", "--controller-manager", "/controller_manager"],
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_action_controller", "--controller-manager", "/controller_manager"],
    )

    # GZ nodes
    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-string",
            robot_description_xacro,
            "-name",
            "fr3_arm",
            "-allow_renaming",
            "true",
        ],
    )

    gazebo_gui_config = PathJoinSubstitution(
        [FindPackageShare("final_demo"), "config", "gazebo.config"]
    )

    # launch arguments for Gazebo {args, world (- v 1 = log level)}
    gz_launch_description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={
        "gz_args": [
            "-r -v 4 --gui-config ",
            gazebo_gui_config,
            " ",
            world_file,
        ]
        }.items(),
    )

    # RViz node
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=[
            '-d',
            rviz_config,
        ]
    )

    # Bridge Gazebo topics to ROS
    camera_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/camera/image@sensor_msgs/msg/Image@ignition.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo",
        ],
    )

    # Bridge Gazebo set_pose service to ros
    set_pose_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="pose_bridge",
        arguments=[
            "/world/workcell/set_pose@ros_gz_interfaces/srv/SetEntityPose",
            "/world/workcell/create@ros_gz_interfaces/srv/SpawnEntity"
        ],
        output="screen",
    )

    # Aruco marker pose estimation node
    pose_estimate = Node(
        package='final_demo',
        executable='pose_estimate.py',  
        output='screen',
        arguments=[
            '--ros-args',
            '-p', 'image_topic:=/camera/image',
            '-p', 'camera_info_topic:=/camera/camera_info',
            '-p', 'dictionary:=DICT_4X4_50',
            '-p', 'marker_id:=0',
            '-p', 'marker_length_m:=0.045',
        ],
    )

    box_spawner = Node(
        package='final_demo',
        executable='box_spawner.py',  
        output='screen',
    )

    nodes_to_start = [
        set_model_path,
        robot_state_publisher_node,
        joint_state_broadcaster_spawner,
        demo_controller_spawner,
        gripper_controller_spawner,
        gz_spawn_entity,
        gz_launch_description,
        rviz_node,
        set_pose_bridge,
        camera_bridge,
        pose_estimate,
        box_spawner,
        SetEnvironmentVariable('IGN_GAZEBO_VERBOSE', '1'),
    ]

    return LaunchDescription(nodes_to_start)