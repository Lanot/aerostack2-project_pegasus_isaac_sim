#!/bin/bash

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

#opts=( -x --no-attach
#  --physics_device cuda --physics_hz 250 --physics_threads 0
#  --render_quality fast --direct_tensors --profile )

autopilot="${1:-}"

case "$autopilot" in
    px4|ardupilot) ;;
    *)
        printf 'Invalid autopilot: "%s". Expected px4 or ardupilot.\n' \
            "$autopilot" >&2
        exit 1
        ;;
esac

opts=( -x --no-attach --profile )
$script_dir/launch_as2.bash "${opts[@]}" --config ./config/custom_world.yaml --headless --no-attach --autopilot $autopilot --video-relay
#$script_dir/launch_as2.bash "${opts[@]}" --config ./config/camera_rig_world.yaml --headless --no-attach --autopilot px4
