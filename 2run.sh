#!/bin/bash
cmds=(  
"ros2 launch livox_ros_driver2 msg_MID360_launch.py"
# "ros2 run circle_detector circle_detector"
"ros2 launch circle_detector circle_detector.launch.py"
"ros2 launch pointcloud_to_laserscan pointcloud_to_laserscan_launch.py "
"ros2 launch serial_py serial_comm.launch.py "
"ros2 launch rc_bringup robot_distcription.launch.py"
#		"rviz2"
	 )

#"ros2 launch pcd2pgm pcd2pgm.launch.py"

# "ros2 launch octomap_server2 octomap_server_launch.py"
for cmd in "${cmds[@]}"
do
	echo Current CMD : "$cmd"
	gnome-terminal -- bash -c "cd $(pwd);source install/setup.bash;$cmd;exec bash;export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH;"
	sleep 0.2 
done
