#!/bin/bash

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

ros2 launch as2_visualization swarm_viz.launch.py \
  drone_model:=quadrotor_base \
  namespace_list:=drone0 \
  use_sim_time:=true \
  rviz_config:=$script_dir/config_ground_station/rviz2_config.rviz
