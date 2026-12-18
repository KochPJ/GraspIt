# robotiq_hand_e_gripper: Driver for Robotiq Hand e using ROS2

This repository is based on the official Robotiq package: https://github.com/ros-industrial/robotiq.git.

This branch uses services and topics for the communication. Both provide the same information so you would only need one of them. If you want to use only services or only topics or want to use it without ros, select a different branch.

## Installation

Prerequisite: This depends on ROS2 (humble). So make sure you have it installed before continuing. (Don't want to use ROS2? Switch to the branch no-ros.)

 1. Open a terminal and clone this repository:

		 git clone https://gitlab.cc-asp.fraunhofer.de/ipk_aut/tend-o-bot/robotiq_hand_e_gripper.git

 3. Get the required packages:
 
		 cd robotiq_hand_e_gripper
		 pip install -r robotiq_hand_e_gripper_driver/requirements.txt

## Set-up

 1. Add yourself to the group dialout in order to get access the serial port

		 sudo usermod -a -G dialout $USER

	 If the last  command did not work, try instead:

		 sudo usermod -a -G tty $USER

 2. You now need to LOGOUT and login to apply the changes.

 3. Plug in the USB cable that connects you to the gripper. You may need to wait 30s.

 4. Source and build:

		 source /opt/ros/humble/setup.bash
		 colcon build

## Usage

 ### Start driver node:
 Open a NEW TERMINAL in the repository:

	source install/setup.bash
	ros2 run robotiq_hand_e_gripper_driver robotiq_hand_e_gripper_rtu_node_srv /dev/ttyACM0
	
(When you are finished using it, press Ctrl+C to close the serial connection correctly.)

Now you can use the other nodes to interact with the gripper.
Start the other nodes from the list below by opening a new terminal and execute the above code by replacing the rtu_node_srv with the node you want to start (without the port argument). Don't forget to source every new terminal that you open.

### List of nodes:
- **rtu_node_srv**: (Server, Publisher, Subscriber) This is the driver node. It serves both services, subscribes to the command topic and publishes on the status topic. It communicates with the gripper.
- **ctrl_node_srv**: (Client) Use this node if you want to embed the driver in your code. It provides abstracted funktions that you can use in your code. It has a client for each service. You can send commands and request the status. In current state a short example sequence is executed that can be replaces with your custom code. It does not interact with the topics.
- **simple_controller_node_srv**: (Client) Test client to check functionalities. It provides a simple command line menu for interacting with the gripper. A list of control options will be displayed. Enter the correct letter and optional digits in the terminal and hit 'Enter'. It has a client for the command service.
- **simple_controller_node**: (Publisher) Same as the simple_controller_node_srv, but uses a topic instead of a service. It publishes on the the command topic.
- **status_listener_node_srv**: (Client) Test client to check functionalities. Hit 'Enter' to request the current status information. It has a client for the status service.
- **status_listener_node**: (Subscriber) Same as the status_listener_node_srv, but uses a topic instead of a service. It subscribes to the status topic.

### List of services:
- **Robotiq2FGripperRobotInputSrv**: Carries status information.
- **Robotiq2FGripperRobotOutputSrv**: Carries the control command.

### List of topics:
- **Robotiq2FGripperRobotInputMsg**: Carries status information.
- **Robotiq2FGripperRobotOutputMsg**: Carries the control command.

### Example service calls:

If you want to directly interact with the driver via the services without one of the client nodes, here are a few command line examples:

Request Status:

    ros2 service call /Robotiq2FGripperRobotInputSrv robotiq_hand_e_gripper_interfaces/srv/Robotiq2FGripperRobotInput "{}"

Command reset:

    ros2 service call /Robotiq2FGripperRobotOutputSrv robotiq_hand_e_gripper_interfaces/srv/Robotiq2FGripperRobotOutput "{r_act: 0, r_gto: 0, r_atr: 0, r_pr: 0, r_sp: 0, r_fr: 0}"

Command activation:

    ros2 service call /Robotiq2FGripperRobotOutputSrv robotiq_hand_e_gripper_interfaces/srv/Robotiq2FGripperRobotOutput "{r_act: 1, r_gto: 1, r_atr: 0, r_pr: 0, r_sp: 255, r_fr: 150}"

Interested what the numbers in the argument mean? You can find more information in the hand e intruction manual.



### Example topic communication:

If you want to directly interact with the driver via the topics without one of the nodes, here are a few command line examples:

Get Status:

    ros2 topic echo /Robotiq2FGripperRobotInputMsg

Command reset:

    ros2 topic pub -r 1 /Robotiq2FGripperRobotOutputMsg robotiq_hand_e_gripper_interfaces/msg/Robotiq2FGripperRobotOutput "{r_act: 0, r_gto: 0, r_atr: 0, r_pr: 0, r_sp: 0, r_fr: 0}"

Command activation:

    ros2 topic pub -r 1 /Robotiq2FGripperRobotOutputMsg robotiq_hand_e_gripper_interfaces/msg/Robotiq2FGripperRobotOutput "{r_act: 1, r_gto: 1, r_atr: 0, r_pr: 0, r_sp: 255, r_fr: 150}"

## Mesh information
 Include into your URDF
>>>>>>> main
```xml
  <!-- Robotiq Hand-E Gripper -->
  <xacro:include filename="$(find robotiq_hand_e_gripper_description)/urdf/hand_e_gripper.urdf.xacro" />
  <xacro:robotiq_hand_e_gripper  parent="${namespace}wrist_camera_module_flange" prefix="${namespace}"/>

  <!-- Fingers 
    - mesh origin has to be at gripper mount surface where finger is screwed on (innermost screw)
    - Z-axis pointing towards fingertips
    - one mesh for both sides, assuming point symmetry between fingers
    - X-axis have to point towards the other finger

    view onto the gripper finger tips
        
        Y ^                  
          |                  
          |      X    X      
       Z (.)____>      <____(.) Z
                             |
                             |
                             v  Y
                      
        Left Finger    Right Finger
  -->
  <xacro:include filename="$(find robotiq_hand_e_gripper_description)/urdf/hand_e_gripper_fingers.urdf.xacro" />
  <xacro:hand_e_gripper_fingers
    prefix="${namespace}"
    parent="${namespace}wrist_camera_module_flange"
    finger_visual_mesh_path="package://robotiq_hand_e_gripper_description/meshes/visual/hand_e_finger_left.stl"
    finger_collision_mesh_path="package://robotiq_hand_e_gripper_description/meshes/collision/hand_e_finger_left.stl"/>
```

## Troubleshooting and Important notes

### Serial connection setup troubleshooting:

- "No such file or directory": Is cable plugt in? Still not working? -> restart gripper

- "Device or resource busy": Wait for 30s. Still not working? -> restart gripper

- To find out which port the gripper uses issue the command:

		 dmesg | grep tty

  Normally you should see port */dev/ttyACM0* and */dev/ttyACM1*. In this case */dev/ttyACM0* is the port you should use for the communication.


### Note concerning code: 
The code waits about 50ms between (serial) sending and receiving! (Hand e instruction manual says 5ms, but is not enough for us).
