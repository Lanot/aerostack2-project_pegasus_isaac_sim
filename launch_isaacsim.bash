#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
isaacsim_dir="${ISAACSIM_PATH:-$HOME/IsaacSim}"
isaacsim_python="${ISAACSIM_PYTHON:-$isaacsim_dir/python.sh}"
entrypoint="scripts/isaac_sim_run.py"

if [[ ! -x "$isaacsim_python" ]]; then
    echo "Isaac Sim python.sh not found: $isaacsim_python. Set ISAACSIM_PATH or ISAACSIM_PYTHON." >&2
    exit 1
fi

if [[ -z "${ROS_DISTRO:-}" ]]; then
    # Source ROS in the launcher, not inside the simulator's Python process.
    if [[ -f /opt/ros/jazzy/setup.bash ]]; then
        set +u
        source /opt/ros/jazzy/setup.bash
        set -u
    else
        echo 'Source your ROS 2 environment before launching with ROS publishers.' >&2
    fi
fi

autopilot="px4"
px4_env_file=""
ardupilot_param_file=""
world_config_file=""
world_swarm="false"
arguments=()
while (($#)); do
    case "$1" in
        --config|--simulation-config-file)
            world_config_file="${2:?Missing world config file}"
            arguments+=("$1" "$2"); shift 2 ;;
        --config=*|--simulation-config-file=*)
            world_config_file="${1#*=}"
            arguments+=("$1"); shift ;;
        -m|--swarm) world_swarm="true"; arguments+=("$1"); shift ;;
        --autopilot=*) autopilot="${1#*=}"; arguments+=("$1"); shift ;;
        --autopilot) autopilot="${2:?Missing autopilot}"; arguments+=("$1" "$2"); shift 2 ;;
        --px4-env-file|--px4_env_file|--ardupilot-param-file|--ardupilot_param_file)
            option="${1#--}"
            variable="${option//-/_}"
            printf -v "$variable" '%s' "${2:?Missing autopilot tuning file}"
            shift 2
            ;;
        --px4-env-file=*|--px4_env_file=*|--ardupilot-param-file=*|--ardupilot_param_file=*)
            option="${1%%=*}"
            option="${option#--}"
            variable="${option//-/_}"
            value="${1#*=}"
            if [[ -z "$value" ]]; then
                echo "Missing value for --$option" >&2
                exit 2
            fi
            printf -v "$variable" '%s' "$value"
            shift
            ;;
        *) arguments+=("$1"); shift ;;
    esac
done
if [[ -z "$world_config_file" ]]; then
    world_config_file="$project_dir/config/world.yaml"
    [[ "$world_swarm" == "true" ]] && world_config_file="$project_dir/config/world_swarm.yaml"
fi
tuning_variable="${autopilot}_env_file"
[[ "$autopilot" == "ardupilot" ]] && tuning_variable="ardupilot_param_file"
if [[ "$autopilot" == "px4" || "$autopilot" == "ardupilot" ]]; then
    if [[ -z "${!tuning_variable}" ]]; then
        configured_tuning="$(python3 "$project_dir/scripts/autopilot/files.py" --config "$world_config_file" --autopilot "$autopilot")"
        printf -v "$tuning_variable" '%s' "$configured_tuning"
    fi
fi
for file_option in px4_env_file ardupilot_param_file; do
    selected_file="${!file_option}"
    [[ -z "$selected_file" ]] && continue
    selected_autopilot="${file_option%%_*}"
    option="--${file_option//_/-}"
    if [[ "$autopilot" != "$selected_autopilot" ]]; then
        echo "$option requires --autopilot=$selected_autopilot." >&2
        exit 2
    fi
    if [[ ! -f "$selected_file" || ! -r "$selected_file" ]]; then
        echo "$option is not a readable file: $selected_file" >&2
        exit 2
    fi
    if [[ "$selected_autopilot" == "px4" ]]; then
        bash -n -- "$selected_file"
        arguments+=("--px4-env-file" "$(realpath -- "$selected_file")")
    else
        arguments+=("--ardupilot-param-file" "$(realpath -- "$selected_file")")
    fi
done

# This is a startup reminder, not a live DDS connectivity check.
if [[ "$autopilot" == "px4" ]]; then
cat >&2 <<'AS2_NOTICE'
[AS2 reminder] Autonomous takeoff requires a running Micro XRCE-DDS Agent and live PX4 odometry.
[AS2 reminder] Start the agent once: MicroXRCEAgent udp4 -p 8888 (or launch_as2.bash -x).
[AS2 reminder] AS2 arm/offboard service success does not confirm PX4 accepted the commands.
[AS2 reminder] If takeoff waits, check PX4 DDS odometry, AS2 sensor_measurements/odom, and the odom TF.
[AS2 reminder] Match the PX4 DDS namespace and AS2 fmu_prefix (configured model_name).
AS2_NOTICE
elif [[ "$autopilot" == "ardupilot" ]]; then
    echo '[AS2 reminder] ArduPilot selected: using the Pegasus ArduPilot backend; PX4 DDS routing does not apply.' >&2
fi

if [[ -n "$px4_env_file" && "${PEGASUS_PX4_ENV_FILE_APPLIED:-}" != "$(realpath -- "$px4_env_file")" ]]; then
    exec bash "$project_dir/scripts/with_px4_env.bash" "$px4_env_file" \
        "$isaacsim_python" "$project_dir/$entrypoint" "${arguments[@]}"
fi
exec "$isaacsim_python" "$project_dir/$entrypoint" "${arguments[@]}"
