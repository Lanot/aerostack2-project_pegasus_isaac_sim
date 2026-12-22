# Controller bypass in Aerostack2 with PX4 and ArduPilot/MAVROS

**Keep `use_bypass: false` for this project's default PID teleop setup.**
It makes Aerostack2 (AS2) route speed commands through the selected controller
plugin even when the platform accepts velocity commands directly. The autopilot
still controls the vehicle. This setting neither arms it nor selects a flight mode.

The following block in [config/config.yaml](../config/config.yaml) applies to
every drone's `controller_manager`, including `/drone0/controller_manager`.

```yaml
/**:
  controller_manager:
    ros__parameters:
      use_bypass: false
```

## What changes when you switch it

When teleop requests a control mode, the manager asks the AS2 platform driver
which combinations of motion and yaw control it supports.

| Manager setting | If the platform accepts the requested mode and yaw | If it needs a different mode |
| --- | --- | --- |
| `false` | The plugin processes the reference and produces the command. | AS2 looks for a plugin input and output pair the platform can use. |
| `true` | AS2 can skip the plugin and forward the reference to the platform driver. | AS2 falls back to the plugin. |

If no compatible path exists, the mode request fails. The manager and platform
driver remain in the command path in both cases. Bypass does not send keyboard
input directly to the motors or disable the autopilot's control loops.

### Two different parameters share the name

These are separate ROS parameters on the **same node**. The values below
apply to the default `-c pid` launch.

| ROS parameter | Effective value | What it controls |
| --- | --- | --- |
| `use_bypass` | `false` from the project | The manager keeps the whole plugin in the command path. |
| `pid_speed_controller.use_bypass` | `true` from the plugin defaults | In `SPEED` mode the plugin passes through the transformed velocity reference without applying its own velocity PID loop. |

This combination lets AS2 handle the reference frame while the autopilot
tracks the requested velocity. A position target still uses the plugin's
position PID to compute velocity. The [project PID configuration](../config/pid_speed_controller.yaml)
sets all three `speed_control` gains to zero on every axis. If you also set
the **plugin** flag to `false`, the plugin rejects `SPEED` mode with those gains.

The choice of plugin matters. The differential flatness controller (`-c df`)
in this workspace accepts trajectory input with yaw angle. With manager
bypass disabled, it cannot handle the keyboard's speed request.

## PX4 example

The [launcher](../tmuxinator/aerostack2.yaml) starts keyboard teleop in speed
mode with `base_link` for velocity and `earth` for pose targets. For a forward
command with yaw-rate control, the default PID path works as follows.

1. Teleop publishes a body-relative velocity on `/drone0/motion_reference/twist`.
2. AS2 uses TF to express it in `drone0/odom`, the PID plugin's configured
   working frame in this setup. The plugin outputs velocity and yaw rate on
   `/drone0/actuator_command/twist`.
3. `as2_platform_pixhawk` converts the local east-north-up velocity into
   north-east-down coordinates and publishes a PX4 `TrajectorySetpoint` on
   `/drone0/fmu/in/trajectory_setpoint`. The driver also publishes
   `OffboardControlMode` for [PX4 Offboard control](https://docs.px4.io/main/en/flight_modes/offboard.html).

For example, when the drone faces north, a 1 m/s forward command is
`(1, 0, 0)` in the body frame, `(0, 1, 0)` in local ENU and `(1, 0, 0)`
in PX4 NED.

With manager bypass enabled, the Pixhawk driver advertises `SPEED + YAW_SPEED`,
so AS2 can forward the body-frame twist. The platform then handles the
conversion to its command frame. TF can still be required. The driver's
current mode list omits position control, so a position request still needs
the plugin even with bypass enabled.

## ArduPilot through MAVROS

**The ArduPilot launch provides localization for RViz.** The
[`--autopilot ardupilot` branch](../tmuxinator/aerostack2.yaml) starts MAVROS,
one `topic_tools relay` for IMU data and two `topic_tools transform`
processes for odometry and GPS.
Only the PX4 branch starts `as2_platform_pixhawk`. The ArduPilot branch
has no AS2 driver that forwards velocity commands to MAVROS. A working
RViz pose therefore confirms the sensor path only.

With an ArduPilot-compatible AS2 driver, the manager flag would have the
same meaning. The driver would advertise its supported modes, provide
platform status, and forward velocity commands through a topic
such as `/drone0/mavros/setpoint_velocity/cmd_vel`. It would also need to
request and recognize [ArduCopter Guided mode](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)
and report external control to AS2. If that driver also publishes AS2
odometry, give the estimator a single source by disabling the duplicate feed.

The sibling `as2_platform_mavlink` package publishes MAVROS setpoints, but
this checkout requests and checks `OFFBOARD` explicitly. Switching the
package name alone would leave the ArduCopter mode handling unresolved.
Neither value of `use_bypass` fixes that integration.

## Check a running simulation

These commands are read-only. Replace `drone0` with your namespace.

```bash
ros2 param get /drone0/controller_manager plugin_name
ros2 param get /drone0/controller_manager use_bypass
ros2 param get /drone0/controller_manager pid_speed_controller.use_bypass
ros2 topic echo /drone0/controller/info --once
ros2 run tf2_ros tf2_echo earth drone0/base_link
```

Expect `pid_speed_controller`, `false` and `true` for the first three checks.
The controller can report speed for both input and output even when the
plugin runs. Look for `Bypassing controller` in the manager log to confirm
an actual bypass. Stop `tf2_echo` with Ctrl+C.

To check which driver is connected, inspect publisher and subscriber names.

```bash
ros2 topic info -v /drone0/actuator_command/twist
ros2 topic info -v /drone0/fmu/in/trajectory_setpoint
ros2 topic info -v /drone0/mavros/setpoint_velocity/cmd_vel
```

For PX4, look for the platform publisher and a DDS subscriber on the PX4
topic. For MAVROS, look for a setpoint publisher feeding the MAVROS
subscriber. A subscriber alone does not establish a command source.

### If RViz reports a missing `earth` frame

With ArduPilot, the AS2 `raw_odometry` plugin creates the TF chain on its
first odometry message. Check each step in a separate terminal.

```bash
ros2 topic echo /drone0/mavros/local_position/odom --once --qos-reliability best_effort
ros2 topic echo /drone0/sensor_measurements/odom --once --qos-reliability best_effort
ros2 topic echo /drone0/self_localization/pose --once --qos-reliability best_effort
```

The odometry transform uses the MAVROS local ENU origin as the AS2 odometry
origin. It preserves pose, twist and covariance, and labels the frames
`drone0/odom` and `drone0/base_link`. The GPS transform preserves the fix and
uses `drone0/base_link` on `/drone0/bridge/fmu/out/gps` for the RViz map.

With simulation time enabled, each transform reads its own node clock via
the single-node Jazzy `topic_tools transform` executor. Both outputs use
Isaac time at receipt. Messages received before the first `/clock` tick have
stamp zero. With simulation time disabled, both retain the MAVROS timestamp.
A plain relay would keep the original frame names and timestamps in either case.

`topic_tools transform` rewrites messages. The AS2 estimator publishes the
actual TF chain from odometry. Leave RViz fixed to `earth` and avoid adding
a second static publisher for the same frames. GPS alone cannot initialize
this odometry plugin.

Check that the estimator and controller started before changing bypass.
In the observed startup failure, inconsistent indentation caused the AS2
launch parser to place settings outside `ros__parameters`. Both nodes exited.
Correcting the nesting restored startup. The raw odometry estimator supplies
the [earth-to-base transform chain](EARTH_MAP_GLOBAL_FRAMES.md).
Changing the bypass flag alone cannot create that transform.
