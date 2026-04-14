#!/bin/bash
cmds=(  
"ros2 launch rc_bringup real_bringup.launch.py     world:=test     mode:=nav      lio:=fastlio\
     lio_rviz:=False     nav_rviz:=True     use_sim_time:=False    localization:=icp"
#"ros2 launch serial_py serial_comm.launch.py"
"ros2 launch rim_decision rimpose.launch.py"
"ros2 run rim_decision keyboard_move_rim"
		
	 )

#"ros2 launch pcd2pgm pcd2pgm.launch.py"

# "ros2 launch octomap_server2 octomap_server_launch.py"
for cmd in "${cmds[@]}"
do
	echo Current CMD : "$cmd"
	gnome-terminal -- bash -c "cd $(pwd);source install/setup.bash;$cmd;exec bash;export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH;"
	sleep 0.2 
done
