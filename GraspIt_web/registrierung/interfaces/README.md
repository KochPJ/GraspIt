# Shared ROS interface packages

Message/service definitions the data_acquisition GUI imports in robot mode
(`DATA_ACQUIS_ROBOT=1`). Copied unchanged from the SteriBot UR12 project:

- `steribot_interfaces` - from `ros_ws/src/steribot_interfaces`
- `grasp_transformer_msgs` - from `modules/grasp_transformer/ros/grasp_transformer_msgs`

Mounted into the data_acquisition containers by docker-compose.yml. The other two it
needs live with their nodes: `robotiq_hand_e_gripper/robotiq_hand_e_gripper_interfaces`
and `moveit_services/interfaces/ur_move_interfaces`.
