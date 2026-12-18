"""Hand-E driver (TCP, via the UR's Robotiq URCap) plus SpaceMouse open/close buttons.

Every argument defaults to a GRIPPER_* environment variable, so the docker compose
service sets them; they can also be overridden on the command line (name:=value).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# (argument, environment variable, default, type, description)
ARGS = [
    ('host', 'GRIPPER_HOST', '192.168.12.180', str, 'UR controller IP (Robotiq URCap socket)'),
    ('port', 'GRIPPER_PORT', '63352', int, 'Robotiq URCap socket port'),
    ('open_position', 'GRIPPER_OPEN_POSITION', '155', int, 'Position for "open", 0 (fully open) .. 255'),
    ('close_position', 'GRIPPER_CLOSE_POSITION', '255', int, 'Position for "close", 0 .. 255 (fully closed)'),
    ('speed', 'GRIPPER_SPEED', '255', int, 'Speed 0..255'),
    ('force', 'GRIPPER_FORCE', '100', int, 'Grip force 0..255'),
    ('joy_topic', 'GRIPPER_JOY_TOPIC', '/spacenav/joy', str, 'sensor_msgs/Joy topic of the SpaceMouse'),
    ('open_button', 'GRIPPER_OPEN_BUTTON', '0', int, 'Joy button index that opens'),
    ('close_button', 'GRIPPER_CLOSE_BUTTON', '1', int, 'Joy button index that closes'),
    ('use_spacenav', 'GRIPPER_USE_SPACENAV', 'true', str, 'Start the SpaceMouse button node'),
]


def generate_launch_description():
    declared = [
        DeclareLaunchArgument(name, default_value=EnvironmentVariable(env, default_value=default),
                              description=desc)
        for name, env, default, _, desc in ARGS
    ]
    p = {name: ParameterValue(LaunchConfiguration(name), value_type=typ)
         for name, _, _, typ, _ in ARGS if name != 'use_spacenav'}

    driver = Node(
        package='robotiq_hand_e_gripper_driver',
        executable='hand_e_gripper_node',
        name='robotiq_gripper',
        output='screen',
        parameters=[{k: p[k] for k in ('host', 'port', 'open_position', 'close_position', 'speed', 'force')}],
    )
    spacenav = Node(
        package='robotiq_hand_e_gripper_driver',
        executable='spacenav_gripper_node',
        name='spacenav_gripper',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_spacenav')),
        parameters=[{k: p[k] for k in ('joy_topic', 'open_button', 'close_button')}],
    )
    return LaunchDescription(declared + [driver, spacenav])
