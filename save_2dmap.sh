#!/bin/bash
cmds=(  "ros2 run nav2_map_server map_saver_cli -t /map -f /home/r2/Desktop/robocon_hsh_ros2/src/rc_bringup/map/test")


for cmd in "${cmds[@]}"
do
	echo Current CMD : "$cmd"
	gnome-terminal -- bash -c "cd $(pwd);source install/setup.bash;$cmd;exec bash;"
	sleep 0.2 
done



