#!/bin/bash

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

export GZ_SIM_RESOURCE_PATH="$script_dir/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
exec ros2 launch as2_visualization swarm_viz.launch.py \
  drone_model:=pegasus_iris \
  namespace_list:="${1:-drone0}" \
  use_sim_time:="${2:-true}" \
  rviz_config:="$script_dir/config_ground_station/rviz2_config.rviz"
