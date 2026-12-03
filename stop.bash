#!/usr/bin/env bash

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# Detached xterm/MAVProxy windows are outside the tmux sessions.
python3 "$project_dir/scripts/autopilot/ardupilot/cleanup.py"

bash "$project_dir/stop_tmuxinator.bash" "$@"
bash "$project_dir/stop_tmuxinator_as2.bash" "$@"
bash "$project_dir/stop_tmuxinator_ground_station.bash" "$@"
bash "$project_dir/stop_tmuxinator_sitl.bash" "$@"
