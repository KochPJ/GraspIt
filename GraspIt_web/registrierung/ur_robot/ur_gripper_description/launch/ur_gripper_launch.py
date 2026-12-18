from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node

def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument("ur_type", default_value="ur5e"),
        DeclareLaunchArgument("robot_ip", default_value="192.168.12.180"),
        DeclareLaunchArgument("use_fake_hardware", default_value="false"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        DeclareLaunchArgument("launch_dashboard_client",default_value="true"),
        DeclareLaunchArgument("kinematics_params_file", default_value=PathJoinSubstitution([
            FindPackageShare("ur_gripper_description"),
            "config",
            "ur_calibration_file.yaml"
        ]))
    ]
    
    ur_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("ur_robot_driver"),
                "launch",
                "ur_control.launch.py",
            ])
        ]),
        launch_arguments={
            "ur_type": LaunchConfiguration("ur_type"),
            "robot_ip": LaunchConfiguration("robot_ip"),
            "use_fake_hardware": LaunchConfiguration("use_fake_hardware"),
            #set it false explicitely, since we use our own rviz config
            "launch_rviz": "false",
            "description_package": "ur_gripper_description",
            "description_file": "ur5_with_gripper.xacro",
            "kinematics_params_file": LaunchConfiguration("kinematics_params_file"),
        }.items(),
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d",
            PathJoinSubstitution([
                FindPackageShare("ur_gripper_description"),
                "rviz",
                "view.rviz"
            ])
        ],
        condition=IfCondition(LaunchConfiguration("launch_rviz")),
    )
    #     ros2 run tf2_ros static_transform_publisher -0.0070767 0.1048824 0.1391918 \
    #  0.25789515  0.00250987 -0.001242 0.96616885 tool0 camera_link
    cam_tf_pub = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='static_tf_camera_mount_to_azure',
    arguments=['-0.006056', '0.090700', '0.080564', '0.086947', '-0.002139', '-0.010563', '0.996155', 'tool0', 'camera_link'],
    output='screen'
    )
    # dashboard_client_node = Node(
    #     package="ur_robot_driver",
    #     condition=IfCondition(LaunchConfiguration("launch_dashboard_client")),
    #     executable="dashboard_client",
    #     name="dashboard_client",
    #     output="screen",
    #     emulate_tty=True,
    #     parameters=[{"robot_ip": LaunchConfiguration("robot_ip")},
    #                 {"receive_timeout": 5.0}],
    # )

    #dashboard_client_node
    return LaunchDescription(declared_arguments + [ur_control_launch, rviz_node, cam_tf_pub ])
