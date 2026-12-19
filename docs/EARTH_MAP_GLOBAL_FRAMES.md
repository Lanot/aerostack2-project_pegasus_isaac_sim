# earth, map and global in Aerostack2 and OpenVINS

## What the three frames mean in this project

`earth`, `drone0/map` and `global` are reference coordinate systems used by
different components. Their names do not automatically give them the same origin,
axis directions or relationship to GPS.

| Frame | Component | Purpose in this setup | How its origin and orientation are established |
| --- | --- | --- | --- |
| `earth` | Aerostack2 | Common reference shared by the drones | Defined by the AS2 state-estimation configuration; the inspected raw_odometry plugin uses identity or configured/GPS-derived local offsets to connect each map |
| `drone0/map` | Aerostack2 | Drone 0's local navigation reference, fixed relative to its environment | Connected to `earth` by the state estimator; the exact translation and rotation depend on configuration |
| `global` | OpenVINS | Local visual-inertial reference used for estimated IMU poses and paths | Established during VIO initialization; it is not automatically GPS-anchored or aligned with AS2's map |

These are world/reference frames. They do not rotate and move with the drone in
the way a vehicle-body frame does.

## The ROS convention and the current implementation

ROS REP-105 formally defines:

- **earth:** the Earth-Centered, Earth-Fixed (ECEF) reference, useful for relating
  multiple robot maps.
- **map:** a world-fixed, Z-up localization reference intended for long-term
  consistency. Localization corrections can cause jumps in the estimated pose.
- **odom:** a world-fixed reference intended for smooth, continuous local
  odometry. Its pose estimates can accumulate drift.
- **base_link:** a frame rigidly attached to the robot.

In the inspected AS2 `raw_odometry` implementation, `earth` is used as a common
local reference. The earth-to-map transform defaults to identity when GPS/manual
placement is not enabled; configured transforms or local GPS-derived offsets can
place the map differently. This should not be interpreted as a literal ECEF
transform merely because the frame is named `earth`.

Likewise, a frame named `map` does not make raw odometry drift-free. The quality
of the pose comes from its estimator and any external corrections.

OpenVINS' name `global` means global relative to its local estimation problem.
It does not mean Earth-referenced, GPS-corrected or guaranteed drift-free.

## How the connected TF tree is organized

For the single-drone connection tested in this project:

```mermaid
flowchart TB
    E["earth"] --> M["drone0/map"]
    M --> G["global: OpenVINS reference"]
    G --> I["imu: OpenVINS estimate"]
    M --> O["drone0/odom"]
    O --> B["drone0/base_link: AS2 estimate"]
```

There are two estimation branches:

- The AS2 branch locates `drone0/base_link` through its odometry reference.
- The OpenVINS branch locates `imu` in its own `global` reference.

The `drone0/map` to `global` transform places the OpenVINS reference inside the
AS2 reference tree. It does not feed OpenVINS odometry into the AS2 estimator.
Two branches can therefore disagree about vehicle position even when TF is
connected correctly.

Each TF child must have only one parent. Replace an existing parent connection
when changing the tree rather than running conflicting broadcasters for the same
child.

## What an identity map-to-global transform means

The command that restored the path in RViz was:

```bash
ros2 run tf2_ros static_transform_publisher \
  --frame-id drone0/map \
  --child-frame-id global \
  --x 0 --y 0 --z 0 \
  --roll 0 --pitch 0 --yaw 0 \
  --ros-args \
  -r __node:=map_global_tf \
  -p use_sim_time:=true
```

This declares that `drone0/map` and `global` have identical origins and axis
directions. A point with coordinates `[1, 2, 3]` in `global` then also has
coordinates `[1, 2, 3]` in `drone0/map`.

This declaration makes the frames connected. It does **not**:

- Measure the actual offset or heading difference between the frames.
- Georeference the OpenVINS trajectory.
- Correct VIO drift, scale errors or bad initialization.
- Convert FRD IMU measurements into FLU measurements.
- Fuse OpenVINS with the autopilot or AS2 state estimator.

Use nonzero translation/rotation when the two references differ. For example,
if the origin of `global` is at `[10, 0, 0]` in map coordinates and their axes
are aligned, a point `[1, 2, 3]` in global is `[11, 2, 3]` in map.
This is an illustration, not a measured transform for the current simulation.

## Actual alignment between the two estimates

A rigid transform maps coordinates as:

```text
point_in_map = R_map_from_global * point_in_global + origin_global_in_map
```

The translation and rotation should be determined from the same physical
reference at matching times. If aligning the AS2 body pose with the OpenVINS IMU
pose, include the body-to-IMU mounting transform and the FRD/FLU convention.
Comparing unrelated timestamps or treating an FRD IMU frame as an FLU body frame
can produce an incorrect alignment.

A one-time alignment relates the two reference systems; subsequent estimator
drift remains visible. Continuously changing the transform to force agreement
has different semantics and should be an explicit localization/fusion design.

## Why the path was missing in RViz

The observed path header was:

```yaml
frame_id: global
```

RViz was configured with:

```yaml
Fixed Frame: earth
```

The diagnostic reported that `earth` and `global` belonged to disconnected TF
trees. RViz therefore had no transform with which to place the OpenVINS path in
its selected fixed frame.

The bridge to the correct namespaced map, `drone0/map`, connected those trees.
The unqualified frame `map` is a different TF identifier and did not provide the
same connection.

For an OpenVINS-only view, setting the RViz Fixed Frame to `global` avoids needing
the connection to `earth`. For an integrated AS2/OpenVINS view, keep `earth` and
provide the correctly aligned transform chain.

Useful checks:

```bash
ros2 topic echo /drone0/pathimu --field header --once

ros2 run tf2_ros tf2_echo earth drone0/map \
  --ros-args -p use_sim_time:=true

ros2 run tf2_ros tf2_echo drone0/map global \
  --ros-args -p use_sim_time:=true

ros2 run tf2_ros tf2_echo earth global \
  --ros-args -p use_sim_time:=true
```

## World frames versus FRD and FLU

| Concept | Examples | Meaning |
| --- | --- | --- |
| World/reference frame | `earth`, `drone0/map`, OpenVINS `global` | Reference against which vehicle poses are estimated |
| Body/IMU convention | FRD or FLU | Directions of the axes attached to the vehicle or its IMU |
| Optical camera convention | Right, down, forward | Directions of camera optical axes |

PX4's current bridge supplies FRD IMU samples. The ArduPilot/MAVROS bridge
supplies FLU samples. Both can publish on `bridge/fmu/out/imu`; the selected
OpenVINS camera-to-IMU calibration must match the actual measurement axes.

Connecting `earth`, `map` and `global` does not fix a camera-to-IMU calibration
mismatch. Renaming a frame also does not rotate its numerical measurements.

## Swarm considerations

AS2 defaults to a shared `earth` and namespaced navigation frames such as
`drone0/map` and `drone1/map`.

OpenVINS' currently inspected ROS 2 publisher hardcodes frame IDs including
`global`, `imu` and `cam0`. A ROS node namespace makes topic names unique, but
does not automatically prefix strings inside message headers or TF messages.

Consequently, multiple estimators publishing those same frame IDs into the same
TF tree can collide. A shared RViz swarm view needs distinct OpenVINS frame IDs
for each drone, consistently applied to both TF and published message headers.
For example, `drone0/global` and `drone1/global` would each connect to their own
AS2 map. These names are a desired arrangement, not an existing configuration
parameter in the inspected OpenVINS build.

Without changing OpenVINS source, an external frame-prefix relay can perform the
consistent rewriting. A static transform alone cannot rename OpenVINS headers or
isolate two identically named `global` frames in the same TF tree.

## References and inspected implementation

- [ROS REP-105: Coordinate Frames for Mobile Platforms](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)
- [ROS REP-103: units and coordinate conventions](https://www.ros.org/reps/rep-0103.html)
- AS2 canonical frame defaults:
  `/home/tolik/workspaces/aerostack2_ws/src/aerostack2/as2_core/src/node.cpp`
- AS2 raw-odometry frame placement:
  `/home/tolik/workspaces/aerostack2_ws/src/aerostack2/as2_state_estimator/plugins/raw_odometry/src/raw_odometry.cpp`
- OpenVINS output frame identifiers:
  `/home/tolik/workspaces/ros2_ws/src/open_vins/ov_msckf/src/ros/ROS2Visualizer.cpp`

Project-specific descriptions reflect the source inspected in this conversation
on 2026-12-19. Runtime frame names and transform placement can differ if frame
parameters, bridge behavior or localization configuration are changed.
