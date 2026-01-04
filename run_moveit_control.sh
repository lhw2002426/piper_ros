# All topic will be published in namespace /arm:
# /arm/arm_status
# /arm/enable_flag
# /arm/end_pose
# /arm/joint_ctrl
# /arm/joint_states_single
# /arm/pos_cmd

source install/setup.bash
ros2 launch piper_moveit_control moveit_control.launch.py