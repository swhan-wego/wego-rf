#!/bin/bash

SESSION="rf_test"

tmux kill-session -t "$SESSION" 2>/dev/null

tmux new-session -d -s "$SESSION" -n main

tmux split-window -h -t "$SESSION:0"
tmux split-window -v -t "$SESSION:0.0"
tmux split-window -v -t "$SESSION:0.2"

tmux select-layout -t "$SESSION:0" tiled

tmux send-keys -t "$SESSION:0.0" 'ros2 launch slamware_ros_sdk slamware_ros_sdk_server_and_view.xml' C-m
tmux send-keys -t "$SESSION:0.1" 'ros2 launch wego teleop_launch.py' C-m
tmux send-keys -t "$SESSION:0.2" 'ros2 launch wego nav2_bringup_launch.py' C-m

tmux select-pane -t "$SESSION:0.3"

tmux attach-session -t "$SESSION"
