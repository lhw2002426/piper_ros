source /opt/ros/humble/setup.bash
source install/setup.bash
# bash can_activate.sh can2 1000000 "1-4.4:1.0"
# bash can_activate.sh can_piper 1000000 "1-4.3:1.0"
bash can_activate.sh can_ranger 1000000 "1-4.3:1.0"
# Start start_single_piper in background
ros2 launch piper start_single_piper.launch.py can_port:=can_ranger auto_enable:=True gripper_exist:=True gripper_val_mutiple:=2

# # Shell 2:
# source /opt/ros/humble/setup.bash
# source install/setup.bash
# # Start graspnet_to_poscmd in background
# ros2 run piper graspnet_to_poscmd &

# # Shell 3:
# source /opt/ros/humble/setup.bash
# python3 ./publish_camera_tf.py &

# Wait for all background processes
# wait