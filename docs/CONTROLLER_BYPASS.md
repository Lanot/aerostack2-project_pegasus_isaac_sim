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

The [ArduPilot launch](../tmuxinator/aerostack2.yaml) uses MAVROS and the
stock `as2_platform_mavlink` driver for telemetry and odometry. It remaps
the driver's setpoint outputs to `platform/unused/*` within each namespace.
The driver continuously sends PX4 idle commands, which can interrupt
[ArduCopter Guided takeoff](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)
even when QGroundControl initiates the flight.

Use the workspace version of `as2_keyboard_teleoperation`. On **t**, the
keyboard queries each selected drone's `mavros/vehicle_info_get` service.
For ArduCopter it waits for local position and ground status, requests
`GUIDED`, confirms the mode, arms and requests a 2 m takeoff. Wait for
`Guided keyboard control ready` before moving. Keyboard velocity, position,
hover and landing commands go directly to MAVROS for this flight.
Landing uses ArduCopter's `LAND` mode. A mode change or disarm ends
keyboard setpoint forwarding.

This path bypasses the AS2 motion controller. The stock platform still
reports `offboard: false` in `GUIDED`, so check `/drone0/mavros/state`
for the actual mode and arm state. AS2 autonomous behaviors still depend
on platform support. For a QGroundControl flight, use its own Takeoff
action. Arming alone leaves the vehicle on the ground.

The Pegasus launcher copies
[`message-intervals-chan0.txt`](../config/ardupilot/message-intervals-chan0.txt)
unchanged. Use one numeric message ID and interval in milliseconds per
line. The entry `0 500` requests two heartbeats per simulated second.
ArduPilot 4.6 can read a comment as `0 0` and stop broadcasting heartbeats.
Restart SITL after editing the file.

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
ros2 topic echo /drone0/simulation/odom --once --qos-reliability best_effort
ros2 topic info /drone0/sensor_measurements/odom --verbose
ros2 topic echo /drone0/sensor_measurements/odom --once --qos-reliability best_effort
ros2 topic echo /drone0/self_localization/pose --once --qos-reliability best_effort
```

The first local position can take several minutes while ArduPilot initializes
its estimator in a slow simulation. Once it arrives, `ros2 run topic_tools transform`
stamps MAVROS odometry using Isaac Sim's `/clock` and sends it to the MAVLink
platform on `simulation/odom`. The platform sets `drone0/odom` and
`drone0/base_link`. It must be the only publisher on `sensor_measurements/odom`.
A second stream with wall-clock timestamps can cause `TF_OLD_DATA`.

RViz AerialMap uses Best Effort delivery on `/viz/drone0/gps`. A second
`topic_tools transform` copies `/drone0/sensor_measurements/gps` with the
simulation timestamp and frame `drone0/base_link`. Before the first clock
tick, the ROS simulation clock reads zero.
Both odometry and map fixes retain their source timestamps when simulation
time is disabled.

Keep the RViz fixed frame set to `earth`. The AS2 estimator publishes the TF
chain after receiving odometry. GPS alone cannot initialize this plugin.

Check that the estimator and controller started before changing bypass.
In the observed startup failure, inconsistent indentation caused the AS2
launch parser to place settings outside `ros__parameters`. Both nodes exited.
Correcting the nesting restored startup. The raw odometry estimator supplies
the [earth-to-base transform chain](EARTH_MAP_GLOBAL_FRAMES.md).
Changing the bypass flag alone cannot create that transform.
