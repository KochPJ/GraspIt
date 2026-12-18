from setuptools import find_packages, setup

package_name = 'robotiq_hand_e_gripper_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/hand_e_gripper.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # TCP driver via the UR's Robotiq URCap (what docker compose runs)
            'hand_e_gripper_node = robotiq_hand_e_gripper_driver.tcp.gripper_node:main',
            'spacenav_gripper_node = robotiq_hand_e_gripper_driver.tcp.spacenav_gripper_node:main',
            # RS485/USB (Modbus RTU) nodes
            'robotiq_hand_e_gripper_rtu_node_srv = robotiq_hand_e_gripper_driver.Robotiq2FGripperRtuNodeSrv:main',
            'robotiq_hand_e_gripper_ctrl_node_srv = robotiq_hand_e_gripper_driver.Robotiq2FGripperCtrlNodeSrv:main',
            'robotiq_hand_e_gripper_status_listener_node = robotiq_hand_e_gripper_driver.Robotiq2FGripperStatusListenerNode:main',
            'robotiq_hand_e_gripper_status_listener_node_srv = robotiq_hand_e_gripper_driver.Robotiq2FGripperStatusListenerNodeSrv:main',
            'robotiq_hand_e_gripper_simple_controller_node = robotiq_hand_e_gripper_driver.Robotiq2FGripperSimpleControllerNode:main',
            'robotiq_hand_e_gripper_simple_controller_node_srv = robotiq_hand_e_gripper_driver.Robotiq2FGripperSimpleControllerNodeSrv:main'

        ],
    },
)
