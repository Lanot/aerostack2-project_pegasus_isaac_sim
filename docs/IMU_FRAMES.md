# IMU frames: PX4, ArduPilot, MAVROS and OpenVINS

## The distinction in this project

**Both PX4 and ArduPilot use an aircraft body frame with FRD axes.** The
ArduPilot IMU topic used by this project is FLU because **MAVROS converts the
measurements before publishing them to ROS**.

The current `project_pegasus_isaac_sim/tmuxinator/aerostack2.yaml` has two paths:

| Active path | Source | Bridge output | Output axes |
| --- | --- | --- | --- |
| PX4 | `fmu/out/vehicle_imu` | `bridge/fmu/out/imu` | FRD |
| ArduPilot/MAVROS | `mavros/imu/data_raw` | `bridge/fmu/out/imu` | FLU |

The PX4 conversion divides integration deltas by their integration times and
preserves sample timestamps and FRD axes. The ArduPilot bridge relays the FLU
IMU message that MAVROS has already converted. Both outputs use `sensor_msgs/Imu`.

MAVROS also publishes FLU IMU measurements when connected to PX4. Therefore,
choose the OpenVINS calibration according to the actual message path and axes,
rather than the autopilot name alone. The suffix `data_raw` does not mean that
MAVROS skips its coordinate conversion.

```mermaid
flowchart TB
    subgraph PX4["PX4 DDS path"]
        P["PX4 IMU: FRD"] --> B["Bridge preserves body axes"]
        B --> O["OpenVINS: FRD calibration"]
    end
    subgraph AP["ArduPilot through MAVROS"]
        A["ArduPilot IMU: FRD"] --> M["MAVROS converts FRD to FLU"]
        M --> F["OpenVINS: FLU calibration"]
    end
```

## Axis illustration and comparison

Look down on a level drone, with its nose toward the top of the page. Both
conventions describe the same physical vehicle and use a right-handed frame.

| Positive axis | FRD: Forward, Right, Down | FLU: Forward, Left, Up |
| --- | --- | --- |
| X | ↑ Forward, toward the nose | ↑ Forward, toward the nose |
| Y | → Right side of the drone | ← Left side of the drone |
| Z | ⊗ Down, into the page | ⊙ Up, out of the page |

The circled cross represents an arrow pointing away from the viewer; the circled
dot represents an arrow pointing toward the viewer. These are body axes: they
rotate with the aircraft and are not fixed north/east directions.

## Convert acceleration and angular velocity

For either a linear-acceleration vector or an angular-velocity vector:

```text
x_FLU =  x_FRD
y_FLU = -y_FRD
z_FLU = -z_FRD
```

Equivalently:

$$
\mathbf{v}_{FLU} = R_{FLU\leftarrow FRD}\mathbf{v}_{FRD},
\qquad
R_{FLU\leftarrow FRD} =
\begin{bmatrix}
1 & 0 & 0 \\
0 & -1 & 0 \\
0 & 0 & -1
\end{bmatrix}.
$$

This is a **180-degree rotation about the forward X axis**. The same matrix
converts FLU back to FRD because its inverse equals itself.

For example, for vectors expressed at the same origin:

```python
import numpy as np

R_flu_from_frd = np.diag([1.0, -1.0, -1.0])
acceleration_flu = R_flu_from_frd @ acceleration_frd
angular_velocity_flu = R_flu_from_frd @ angular_velocity_frd
```

The example is the conversion rule, not an instruction to add another conversion
to the current MAVROS path. MAVROS already applies it. Converting that output
again would change its axes back to FRD.

For a vector covariance matrix, use `C_FLU = R @ C_FRD @ R.T`. Do not convert an
orientation quaternion by simply negating its Y and Z components: an orientation
relates two frames, so its conversion must account for the definitions of both
the body frame and its world/reference frame.

## What a stationary IMU should report

An accelerometer normally reports **specific force**, including the support
force opposing gravity when the vehicle is stationary. For a level drone at
rest, without gravity removal:

| Measurement | Body FRD | Body FLU |
| --- | --- | --- |
| Acceleration X | Approximately 0 m/s² | Approximately 0 m/s² |
| Acceleration Y | Approximately 0 m/s² | Approximately 0 m/s² |
| Acceleration Z | Approximately **−9.81 m/s²** | Approximately **+9.81 m/s²** |
| Angular velocity | Approximately zero on all axes | Approximately zero on all axes |

Noise, bias and small tilt affect these values. A negative accelerometer Z value
in FRD is expected and does not by itself indicate a fault. These signs describe
the accelerometer measurement, not the gravity vector. Gravity itself points
along positive FRD Z and negative FLU Z.

## Body axes and world axes are separate

| Purpose | Common flight-controller convention | Common ROS convention |
| --- | --- | --- |
| Vehicle body | FRD | FLU |
| Local world | NED: North, East, Down | ENU: East, North, Up |

Changing FRD to FLU flips the body Y and Z components. Changing NED to ENU also
exchanges the horizontal axes. Do not substitute one transformation for the other.
OpenVINS' initialized `global` frame is its own local estimation frame and is not
automatically aligned to the simulator map or GPS ENU origin.

## OpenVINS profiles in this package

The current source configurations are:

| IMU path and axes | Main estimator configuration | Camera calibration |
| --- | --- | --- |
| PX4 DDS bridge, FRD | [estimator_config_px4.yaml](../config/quad-iris/stereo/estimator_config_px4.yaml) | [kalibr_imucam_chain_px4.yaml](../../as2_open_vins_isaac_sim/config/quad-iris/stereo/kalibr_imucam_chain_px4.yaml) |
| ArduPilot/MAVROS bridge, FLU | [estimator_config_ardupilot.yaml](../config/quad-iris/stereo/estimator_config_ardupilot.yaml) | [kalibr_imucam_chain_ardupilot.yaml](../../as2_open_vins_isaac_sim/config/quad-iris/stereo/kalibr_imucam_chain_ardupilot.yaml) |

Both stereo profiles use
[kalibr_imu_chain.yaml](../../as2_open_vins_isaac_sim/config/quad-iris/stereo/kalibr_imu_chain.yaml) and
`bridge/fmu/out/imu`. Their camera-to-IMU extrinsics differ because the IMU
measurement axes differ. The mono folder now follows the same pattern with its
own shared IMU chain and two camera calibrations, described below.

`T_imu_cam` maps camera optical coordinates into the selected IMU frame:

$$
\mathbf{p}_{IMU} = R_{C\to IMU}\mathbf{p}_{camera} + \mathbf{t}_{C\text{ in }IMU}.
$$

Both the rotation and translation must match that frame. For example, the left
camera center in the current `stereo_camera_nadir` declaration is:

| Reference frame | Camera center in that frame, metres |
| --- | --- |
| Body FLU / MAVROS IMU | `[0.30, 0.10, -0.025]` |
| Body FRD / PX4 IMU | `[0.30, -0.10, 0.025]` |

This includes the left camera's 0.05 m offset from the center of the 0.10 m stereo
rig. The comparison assumes the IMU origin coincides with the simulated body
origin and the rig uses its declared `[0, 90, 0]` degree ZYX nadir orientation.

The string `frame_id: imu` does not rotate a message. A relay, namespace or topic
rename also does not rotate its vectors. Both autopilots publish on the shared
`/drone0/bridge/fmu/out/imu` topic: PX4 provides FRD samples, while
ArduPilot/MAVROS provides FLU samples. Each main configuration selects the matching
camera extrinsics. Run the selected autopilot's bridge for that vehicle.

Launch the matching source profile explicitly:

```bash
# PX4 DDS bridge: FRD IMU samples.
ros2 launch as2_open_vins_isaac_sim openvins.launch.py \
  namespace:=drone0 use_sim_time:=true \
  config_path:=/home/tolik/workspaces/aerostack2_ws/src/as2_open_vins_isaac_sim/config/quad-iris/stereo/estimator_config_px4.yaml

# ArduPilot through MAVROS: FLU IMU samples. Run instead of the PX4 command.
ros2 launch as2_open_vins_isaac_sim openvins.launch.py \
  namespace:=drone0 use_sim_time:=true \
  config_path:=/home/tolik/workspaces/aerostack2_ws/src/as2_open_vins_isaac_sim/config/quad-iris/stereo/estimator_config_ardupilot.yaml
```

## Mono profiles

The mono folder follows the same naming pattern and shared IMU topic:

| Main configuration | IMU measurements | Camera calibration |
| --- | --- | --- |
| [mono/estimator_config_px4.yaml](../config/quad-iris/mono/estimator_config_px4.yaml) | FRD | [mono/kalibr_imucam_chain_px4.yaml](../../as2_open_vins_isaac_sim/config/quad-iris/mono/kalibr_imucam_chain_px4.yaml) |
| [mono/estimator_config_ardupilot.yaml](../config/quad-iris/mono/estimator_config_ardupilot.yaml) | FLU | [mono/kalibr_imucam_chain_ardupilot.yaml](../../as2_open_vins_isaac_sim/config/quad-iris/mono/kalibr_imucam_chain_ardupilot.yaml) |

Both use [mono/kalibr_imu_chain.yaml](../../as2_open_vins_isaac_sim/config/quad-iris/mono/kalibr_imu_chain.yaml)
and `bridge/fmu/out/imu`. These mono extrinsics describe the standalone
`camera_nadir` at `[0.30, 0.05, -0.025]` m and `[0, 90, 0]` degrees ZYX in
`project_pegasus_isaac_sim/config/world.yaml`, with the corrected camera quaternion
ordering. They differ from the old pre-fix mono rotation and from the left eye
of the stereo rig. See the [mono profile guide](../../as2_open_vins_isaac_sim/config/quad-iris/mono/README.md)
for camera positions, launch commands and initialization requirements.

## Quick verification

With the drone level and stationary, inspect several samples rather than one
noisy measurement:

```bash
# Shared topic: check it while running the selected autopilot's bridge.
ros2 topic echo /drone0/bridge/fmu/out/imu \
  --qos-reliability best_effort
ros2 topic info -v /drone0/bridge/fmu/out/imu
ros2 param get /drone0/openvins config_path
```

Use the publisher/source path and expected stationary signs together to identify
the convention. The matching profile should be selected before initialization.
Check timestamps against simulation time as a separate concern; axis conversion
does not synchronize clocks.

## References

- [PX4: ROS 2 and PX4 frame conventions](https://docs.px4.io/main/en/ros2/user_guide#ros-2-px4-frame-conventions)
- [MAVROS: coordinate-frame conversions](https://mavros.readthedocs.io/en/latest/frames/)
- [ArduPilot: body-frame X forward, Y right, Z down](https://ardupilot.org/dev/docs/mavlink-precision-landing.html)
- [ROS REP 103: standard body and optical frame conventions](https://www.ros.org/reps/rep-0103.html)

Project-specific topic paths, profile filenames and bridge behavior were checked
against the source tree on 2026-12-19. Recheck these details after changing the
bridge, IMU origin or camera mounting.
