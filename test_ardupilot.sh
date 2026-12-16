#!/bin/bash

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

#opts=( -x --no-attach
#  --physics_device cuda --physics_hz 250 --physics_threads 0
#  --render_quality fast --direct_tensors --profile )

opts=( -x --no-attach --profile )

$script_dir/launch_as2.bash "${opts[@]}" --config ./config/custom_world.yaml --video-relay --headless --no-attach --autopilot ardupilot
