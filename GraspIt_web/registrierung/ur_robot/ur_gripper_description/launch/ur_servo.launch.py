"""MoveIt Servo only (no move_group), for SpaceMouse / il_controller teleop.

Gives servo_node the same parameters ur_moveit_config's ur_moveit.launch.py gives it
(stock UR description and SRDF), which is what ran on the robot PC before, but reads the
servo settings from servo_params_file instead of the copy baked into ur_moveit_config.
Servo is started (start_servo) as soon as the node is up.
"""

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    ur_type = LaunchConfiguration('ur_type')
    ur_config = [FindPackageShare('ur_description'), 'config', ur_type]
    robot_description = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare('ur_description'), 'urdf', 'ur.urdf.xacro']),
        ' robot_ip:=xxx.yyy.zzz.www',
        ' joint_limit_params:=', PathJoinSubstitution(ur_config + ['joint_limits.yaml']),
        ' kinematics_params:=', PathJoinSubstitution(ur_config + ['default_kinematics.yaml']),
        ' physical_params:=', PathJoinSubstitution(ur_config + ['physical_parameters.yaml']),
        ' visual_params:=', PathJoinSubstitution(ur_config + ['visual_parameters.yaml']),
        ' safety_limits:=true safety_pos_margin:=0.15 safety_k_position:=20',
        ' name:=ur ur_type:=', ur_type, ' prefix:=""',
    ])
    robot_description_semantic = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare('ur_moveit_config'), 'srdf', 'ur.srdf.xacro']),
        ' name:=ur prefix:=""',
    ])
    with open(LaunchConfiguration('servo_params_file').perform(context)) as f:
        servo_params = yaml.safe_load(f)

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        output='screen',
        parameters=[
            {'moveit_servo': servo_params},
            {'robot_description': ParameterValue(robot_description, value_type=str)},
            {'robot_description_semantic': ParameterValue(robot_description_semantic, value_type=str)},
        ],
    )
    # ros2 service call waits until the service exists, so no fixed sleep is needed.
    start_servo = ExecuteProcess(
        cmd=['ros2', 'service', 'call', '/servo_node/start_servo', 'std_srvs/srv/Trigger'],
        output='screen',
    )
    return [servo_node,
            RegisterEventHandler(OnProcessStart(target_action=servo_node, on_start=[start_servo]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur5e'),
        DeclareLaunchArgument('servo_params_file', default_value='/ros2_ws/config/ur_servo.yaml'),
        OpaqueFunction(function=launch_setup),
    ])
