# Pegasus world configuration

The Isaac Sim launchers now share the Gazebo project's world-file layout:

| Mode | File | Default drone names |
| --- | --- | --- |
| Single | config/world.yaml | drone0 |
| Swarm (`-m`) | config/world_swarm.yaml | drone0, drone1, drone2 |

The supplied files are copied from `project_gazebo`. Edit `xyz` in these files
instead of passing `--position`. `rpy` is optional and uses radians.

```yaml
world_name: empty
world_spawn_prim: /World/DroneSpawn
#or other
# world_spawn_prim: /World/MyCollection/DroneSpawn
# world_usd: /absolute/path/to/world.usda
origin:
  latitude: 40.4405287
  longitude: -3.6898277
  altitude: 100.0
scene_camera_view:               # optional; follow_camera takes precedence
  eye: [8.0, 8.0, 6.0]
  target: [0.0, 0.0, 0.0]
follow_camera: true
follow_drone: drone0              # optional; otherwise first drone
ros2: true
px4:
  enabled: true
  autolaunch: true                # false when PX4 is started externally
  model: gazebo-classic_iris

drones:
  - model_type: quadrotor_base
    model_name: drone0
    xyz: [3.0, 0.0, 0.3]
    rpy: [0.0, 0.0, 0.0]
    # instance: 0                # optional; defaults to index in drones list
    payload:
      - model_type: gps
        model_name: gps
      - model_type: hd_camera
        model_name: camera
        config: {frequency: 25, resolution: [1280, 720]}
      - model_type: lidar
        model_name: lidar
        config: {sensor_configuration: Example_Rotary}
```

`world_name: empty` creates a ground plane and light. Other values select a
Pegasus environment by catalogue name. `world_usd` opens a custom stage instead;
relative asset paths resolve against the YAML directory. Stages must be Z-up
and in meters. `quadrotor_base` maps to Pegasus's Iris asset/dynamics, not an
identical Gazebo model. Use `pegasus_model` for another Pegasus robot name or
`usd_path` for a compatible custom multirotor USD.

`world_spawn_prim` defaults to `DroneSpawn`, resolved as `/World/DroneSpawn`.
A custom name (for example `LaunchPad`) resolves under `/World`; an absolute
prim path (for example `/World/Site/LaunchPad`) is used directly. When that
prim exists, drones spawn beneath it as `<prim>/<model_name>`. Otherwise they
spawn at `/World/<model_name>`. The spawn prim is not created automatically.

Each drone has an independent PX4 process, USD prim and ROS/DDS namespace.
The launchers generate a per-drone platform configuration from the world file:

| Name | Instance | PX4 system ID | ROS / DDS namespace |
| --- | --- | --- | --- |
| drone0 | 0 | 1 | /drone0 |
| drone1 | 1 | 2 | /drone1 |
| drone2 | 2 | 3 | /drone2 |

The system ID is instance + 1, independent of the name suffix. Arbitrary names
such as `leader` work too. One DDS agent serves the whole swarm. Each PX4 process
gets an independent environment snapshot so another drone cannot overwrite its
DDS namespace. All processes inherit the same `ROS_DOMAIN_ID`.

## Launch the complete system, like Gazebo

From the project directory, with ROS and your workspace sourced:

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspaces/aerostack2_ws/install/setup.bash
export ROS_DOMAIN_ID=10

# Single drone: AS2 + Isaac Sim/PX4 + one DDS agent.
bash launch_as2.bash -x

# Alternatively, three drones from world_swarm.yaml.
bash launch_as2.bash -m -x
```

In a second terminal with the same ROS environment/domain:

```bash
bash launch_ground_station.bash -t       # reads world.yaml
# Or for swarm:
bash launch_ground_station.bash -m -t

# Only after odometry and TF are ready:
python3 mission.py -n drone0 -s
```

Do not run the single and swarm commands concurrently. `-n` selects the AS2
namespaces to launch; Isaac Sim still loads all drones in the selected file.
`-c pid|df`, `-r` and `-g` remain available. In the ground-station launcher `-m`
now means swarm, matching Gazebo; motion capture uses `--mocap`.

If a tmux server already exists, update its environment before relaunching nodes:
`tmux set-environment -g ROS_DOMAIN_ID 10`. Existing nodes must be restarted.

## Launch Isaac Sim separately

```bash
bash launch_isaacsim.bash
bash launch_isaacsim.bash -m
bash launch_isaacsim.bash --config config/world.yaml

# -s prevents AS2 from launching a second simulator.
bash launch_as2.bash -s -x
bash launch_as2.bash -m -s -x
```

`--config FILE` works on all three launchers. When AS2 starts Isaac Sim itself,
it passes the selected file through automatically. Keep only one DDS agent:
omit `-x` if an agent is already running manually.

World geometry, drones, sensors and backends are configured in YAML. Set `follow_camera: true`
to follow `follow_drone` (defaults to the first drone). Position/orientation and
instance belong to each drone; payload declarations select camera/LiDAR sensors.
Omit a camera or LiDAR payload to disable that sensor. LiDAR's profile belongs in
its `config.sensor_configuration`. `sensor_namespace` and `dds_namespace` are
optional per-drone overrides for external integration; normally keep both equal
to `model_name` so generated AS2 routing matches.

Use `px4.enabled: false` to omit the MAVLink backend, `px4.autolaunch: false`
to connect to external PX4, or `ros2: false` to disable publishers and `/clock`.
These values must be YAML booleans. Do not also run legacy `launch_sitl.bash`
with Pegasus autolaunch enabled. Camera controls remain available in both YAML
and CLI. `--follow-camera`, `--no-follow-camera` and `--follow-drone NAME` work
with both `launch_isaacsim.bash` and `launch_as2.bash`; an explicit CLI value
wins, while omitted options preserve YAML. Camera overrides also appear in
`--print-config` output. Use `scripts/isaac_sim_run.py` for both
static and following cameras; the redundant `_following.py` entrypoint is removed.

```bash
bash launch_isaacsim.bash --follow-camera --follow-drone drone0
bash launch_isaacsim.bash --no-follow-camera
bash launch_as2.bash -m -x --follow-camera --follow-drone drone2
```

Gazebo-style launcher controls (`-m`, `-n`, `-s`, `-g`), config-file selection
and simulator `--headless` remain available.

The remaining simulator CLI options are `--config` (`--simulation-config-file`),
`-m`/`--swarm`, `--print-config`, `--px4-dir` (alias `--px4_dir`),
`--pegasus-dir`, `--follow-camera`/`--no-follow-camera`, `--follow-drone`,
`--headless`, `--max-steps`, `--help`, plus the performance overrides below. Installation paths
remain machine-specific overrides; headless mode and the update limit are
execution controls. An explicit `--config` takes precedence over `-m`.

Default installation paths are `~/sim/IsaacSim-6.2.0`,
`~/sim/IsaacSim-Extensions/PegasusSimulator`, and `~/sim/PX4-Autopilot`.
Override using `ISAACSIM_PATH`/`ISAACSIM_PYTHON`, `PEGASUS_SIMULATOR_DIR`, and
`PX4_DIR`. Prerequisites remain the migrated Pegasus port, built PX4 and AS2,
`as2_platform_pixhawk`, matching `px4_msgs`, a compatible DDS agent, PyYAML,
tmux/tmuxinator and a working GPU driver.

## Rangefinder

Add this payload to each drone that needs a rangefinder. It is enabled in the
supplied single-drone `config/world.yaml` (and the local MyPlot custom world).
It does not enable the separate RTX scanning LiDAR or require a render product.

```yaml
payload:
  - model_type: rangefinder
    model_name: rangefinder
    config:
      frequency: 50                # simulation Hz, independent of rendering
      position: [0.0, 0.0, -0.1]   # meters in vehicle FLU: forward, left, up
      orientation: downward
      sensor_id: 0
      min_distance: 0.05
      max_distance: 40.0
      noise_stddev: 0.0             # optional Gaussian noise, meters
      field_of_view: 0.00872664626  # radians (0.5 degrees), metadata
```

This is a generic single center-ray distance sensor with 1 cm quantization,
a 50 Hz default simulation rate, and configurable distance limits up to 40 m.
The sample uses a 5 cm lower limit. Optional Gaussian noise is a simulation
setting. Reflectivity, weather, optical beam footprint, hardware signal
processing and electrical interfaces are not modeled.

The beam and mounting offset follow the live FLU body pose, including the
`direct_tensors` path. PhysX raycasts detect the closest collider while ignoring
the drone's own geometry. There must be collision meshes under the drone:
in MyPlot, use `/World/MyPlotCollection/Terrain` and the scanned plot collider.
Cesium's streamed visuals and Gaussian splats alone are not raycast targets.
Imported triangle meshes are queried from either side. A missing return is sent
as `max_distance + 1 cm` with invalid signal quality; a too-close return is sent
below the minimum. Neither is converted into a valid maximum-distance reading.

The frequency must not exceed physics Hz. Non-divisor rates retain their
fractional timing rather than silently slowing down. Supported mounting
orientations are `downward`, `upward`, `forward`, `backward`, `left`, and `right`.
Names and sensor IDs must be unique per drone; ArduPilot also requires distinct
orientations because older MAVLink rangefinder drivers match by orientation.

Both autopilots receive MAVLink 2 `DISTANCE_SENSOR` on their existing per-drone
simulation link, in centimeters, with laser type and downward orientation 25 by
default. No additional UDP port, hardware driver or Pegasus edit is needed.

```bash
bash launch_isaacsim.bash --autopilot=px4 --config config/world.yaml
bash launch_isaacsim.bash --autopilot=ardupilot --config config/world.yaml
# Substitute config/custom_world.yaml for the local MyPlot world.
```

Autopilot settings are maintained in the existing files selected by
`px4.env_file` and `ardupilot.param_file`. No parameter files or overrides are
generated from the payload. Keep the world payload's mounting pose and limits
consistent with these files; both autopilots use FRD (forward, right, down),
while the world payload uses FLU (forward, left, up).

`config/px4/quad.common.env` contains `PX4_PARAM_EKF2_RNG_CTRL=1` for conditional
range-height aiding and `PX4_PARAM_EKF2_RNG_POS_X/Y/Z` for the mounting position
(Z=0.1 m in the sample). PX4's simulator receiver supplies uORB `distance_sensor`
without a physical sensor driver. Verify with `listener distance_sensor` in its
shell or `DISTANCE_SENSOR` in QGC's MAVLink Inspector. Change fusion settings
directly in this environment file.

`config/ardupilot/quad.common.parm` contains `RNGFND1_TYPE=10` (MAVLink),
`RNGFND1_ORIENT=25`, `RNGFND1_MIN_CM=5`, `RNGFND1_MAX_CM=4000`, and mounting
position `RNGFND1_POS_X/Y/Z` (Z=0.1 m). This replaces the fake gazebo-iris sonar.
For ArduPilot 4.7+, replace the centimeter parameters with `RNGFND1_MIN=0.05`
and `RNGFND1_MAX=40` in the same file. Reboot after changing the driver type.
For a world without a rangefinder payload, set `RNGFND1_TYPE=0` in the selected
parameter file. `WPNAV_RFND_USE` remains 0; change it in that file if needed.
Externally launched SITL must load the same parameters. Verify readings in QGC
or MAVProxy (`RANGEFINDER`/`DISTANCE_SENSOR`).

With `ros2: true`, the same samples publish as `sensor_msgs/msg/Range` on
`/drone0/rangefinder/range` (or the configured sensor namespace and model name).
Timestamps use simulation time; out-of-range samples use positive/negative
infinity. The frame ID is `drone0/rangefinder`; add a static TF for that mounting
pose if another ROS consumer requires it. This adapter does not publish TF.

```bash
ros2 topic echo /drone0/rangefinder/range
```

## Validation and limits

```bash
# Validate/print the world without starting Kit or checking installation paths.
python3 scripts/isaac_sim_run.py --print-config
python3 scripts/isaac_sim_run.py -m --print-config
python3 -m unittest discover -s tests -v

# Bounded check on a machine with a working GPU.
bash launch_isaacsim.bash --config config/world.yaml --headless --max-steps 120
```

GPS remains a standard Pegasus flight sensor. Camera/LiDAR payload declarations
enable their graphical sensors. Nested Gazebo gimbals become fixed mounts with
an explicit warning; gimbal actuation is not simulated. `flight_time` is metadata,
not a battery/endurance model. Unknown payload types fail early. Camera/LiDAR
`config` accepts the corresponding Pegasus sensor settings.

Offline tests cover parsing, routing, per-PX4 environment isolation, spawning
with API doubles, ROS namespaces and shell launcher commands. End-to-end GPU
rendering and swarm flight are not verified in this session.

## Simulator logs without attaching to tmux

`bash launch_as2.bash -m -x --no-attach` starts the swarm in tmux and streams
combined Isaac Sim/Pegasus stdout and stderr into the original terminal. Python
output is unbuffered. The printed `/tmp/as2-pegasus-launch.*/isaacsim.log` path
retains output from startup and remains available after the viewer exits.
Press Ctrl+C to stop viewing; the tmux sessions and simulator keep running.
The viewer stays open until interrupted, including after the simulator exits.

For a launcher that returns immediately, add `--no-log-follow`. Logs are still
saved, and `tail -f /path/printed/by/launcher/isaacsim.log` follows them later.
With `-s`, no simulator is launched or followed. With `-g`, logs remain in the
simulator's separate terminal and the printed log file. AS2 node logs stay in
their respective tmux panes.

## Diagnose a PX4 swarm freeze

If three drones run with `px4.enabled: false`, re-enable PX4 and test the
Pegasus receive path separately by setting these top-level world options:

```yaml
px4:
  enabled: true
  autolaunch: true
  enable_lockstep: false
```

`enable_lockstep` defaults to `true`, retaining the existing behavior. Setting
it to `false` selects Pegasus's nonblocking MAVLink polling; the simulation
can advance without waiting for an actuator response on every physics step.
This changes synchronization and may change control timing. It does not change
the PX4 firmware's internal lockstep configuration or establish flight readiness.
Check live odometry for every drone and test one vehicle before swarm missions.
A responsive GUI alone does not prove PX4 is exchanging sensor/actuator data.

To start the complete swarm without the Isaac Sim GUI, use:

```bash
bash launch_as2.bash -m -x --headless --no-follow-camera --no-attach
```

`--headless` is forwarded through tmuxinator to `SimulationApp`. It also works
when launching the simulator directly: `bash launch_isaacsim.bash -m --headless`.
With `-s`, AS2 does not launch a simulator, so this option has no effect on an
already running simulator.

## Physics and application timing

The launcher explicitly configures physics and timeline/app timing before Play,
with defaults matching this optional world section:

```yaml
simulation:
  physics_device: cuda          # cpu or cuda
  physics_hz: 250
  render_hz: 50
  physics_threads: -1           # -1 keeps current; 0 serial dispatch; >0 workers
  profile: false
  render_quality: current      # current or fast
  direct_tensors: false        # opt-in Pegasus Warp adapter for Isaac Sim 6.2
```

Physics remains at 250 Hz in simulated time. Each app update advances a nominal
20 ms with a budget of five 4 ms physics substeps. The app loop is rate-limited
to 50 Hz; the PhysX minimum-frame-rate clamp is set to that same value. This
replaces the previously implicit timeline timing. Actual sensor render rates
still depend on payload configuration and scheduling. `--headless` also disables
viewport updates. Custom-world timeline timing is overridden intentionally.

With `profile: true`, every five wall-clock seconds `SIM_PERF` logs measured RTF, physics steps per
wall-clock second, app updates per wall-clock second and physics steps per update.
`SIM_TIMING` reports requested rates at startup. For the default configuration,
RTF near 1, physics_hz near 250 and app_hz near 50 indicate real-time progress.
A timing configuration does not guarantee the hardware achieves those rates;
compare measurements before missions. Pauses and startup affect the first sample.

## Cesium USD worlds

`world_usd` opens the stage, but a standalone app must also load Cesium's USD
schemas and streaming extension. The supplied custom-world configs now include:

```yaml
extension_paths:
  - /home/tolik/sim/IsaacSim-Extensions/CesiumGS-cesium-omniverse-linux-x86_64-v0.30.0
extensions:
  - cesium.omniverse
```

Paths must name extension search roots containing both `cesium.omniverse` and
`cesium.usd.plugins`; relative paths resolve against the world YAML. The launcher
registers Cesium schemas during Kit startup, enables Fabric, suppresses the Cesium
startup window and enables the streaming extension before opening the USD stage.
Missing directories or extensions fail explicitly. Cesium ion authorization and
tileset settings remain in your existing stage/application configuration.

```bash
bash launch_as2.bash --config config/custom_world_swarm.yaml -x --no-attach
```

Start with the GUI to verify tile streaming and camera location before testing
headless behavior. The stage-loading wait covers USD assets; Cesium streams tiles
asynchronously afterward. This does not establish a terrain-collision readiness
gate or align the stage georeference with Pegasus's GPS origin. Empty-world
configs load no Cesium extensions.

## Camera rate compatibility

The current Pegasus camera uses Isaac Sim's legacy `Camera` API, which requires
`payload.config.frequency` to divide `simulation.render_hz`. With 50 Hz rendering,
use 25, 10, 5 or 50 Hz. A requested 30 or 60 Hz is incompatible with 50 Hz rendering.
For a 30 Hz camera, use a compatible render rate such as 60 Hz instead.

When frequency is omitted, the launcher chooses the largest divisor of the render
rate up to 30 Hz (25 Hz at 50 Hz rendering). Explicit rates are validated before
starting Kit, including cameras nested inside gimbal payloads. This applies even
without ROS publishers because camera rendering still uses the same API.

## Stream a ROS camera to QGroundControl over UDP

The `video_relay` package is optional. When `--video-relay` is requested but the
package is unavailable in the sourced ROS environment, the launcher prints a
warning and continues without relays. Without `--video-relay`, no package check
is performed.

The standalone C++ `video_relay` ROS 2 package runs outside Isaac Sim
with ROS sourced. It subscribes with sensor-data QoS, encodes H.264 with x264,
and sends RTP payload type 96 over UDP. It uses wall-clock timestamps, drops
frames under load and limits the send rate; it cannot create new camera frames
when the simulator is slow. The software encoder adds CPU load, so defaults are
640x480 at up to 10 FPS and 1500 kbit/s. No cv_bridge or OpenCV is required.

Install dependencies if missing:

```bash
sudo apt install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-tools \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly
```

With a camera payload and ROS publishing enabled, source the same ROS workspace
and `ROS_DOMAIN_ID` as the simulator. Then run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspaces/aerostack2_ws/install/setup.bash
export ROS_DOMAIN_ID=10
ros2 run video_relay video_relay --ros-args \
  -p topic:=/drone0/camera/color/image_raw -p host:=127.0.0.1 -p port:=5600
```

In QGC Video settings choose `UDP h.264` and port 5600 (or UDP URL
`0.0.0.0:5600` on newer builds). Enable Low Latency Mode and disable
`Disable Video Stream When Disarmed` when testing. Replace the host with the
QGC computer's LAN IP if it is remote. Allow incoming UDP on that computer.
The relay reports when the first image is sent. Ctrl+C stops just the relay.

For another drone, select its image topic and a distinct port such as 5601.
Select the corresponding port manually in QGC; these independent UDP feeds do
not automatically follow the selected vehicle or advertise MAVLink cameras.
The depth topic is not suitable for this color-video relay.

## Configure video relays per drone

`launch_as2.bash --video-relay` enables camera relays; it is off by default.
The standalone `video_relay` package uses `ament_cmake` and a C++ relay node.
Pegasus resolves its own per-drone YAML settings and starts one C++ process per
stream using ROS parameters.
Build it once and source the workspace before enabling the flag:

```bash
cd ~/workspaces/aerostack2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select video_relay
source install/setup.bash
cd src/project_pegasus_isaac_sim
bash launch_as2.bash --config config/custom_world_swarm.yaml -x \
  --video-relay --no-attach
```

Add `--video-relay-host 192.168.1.20` for QGC on another computer; the default
is 127.0.0.1. With `-s`, relays still start for a simulator running separately.
Only the drones selected by `-n` get relay processes. Configure each drone with
`video_relays`:

```yaml
drones:
  - model_name: drone0
    video_relays:
      - name: vio_debug
        topic: vio/debug_image
        # port: 6000  # Optional; otherwise allocated from this drone's block.

  - model_name: drone1
    video_relays: []

  - model_name: drone2
    # Omit video_relays to discover this drone's camera payloads.
    payload:
      - model_type: camera
        model_name: front
```

An explicit list replaces camera discovery. An empty list disables relays for
that drone. Omission keeps the existing camera discovery behavior. The global
`--video-relay` flag is still required.

Topics must be relative ROS paths without a leading slash. The drone's
`model_name` is added automatically: `vio/debug_image` above becomes
`/drone0/vio/debug_image`. Explicit streams use the drone name even when
`sensor_namespace` is overridden. They can receive images from another ROS
package without camera payloads or Isaac's ROS image bridge enabled. Publishers
must provide `sensor_msgs/msg/Image`; compressed image topics are not supported.
Each stream requires a unique ROS-compatible `name` within its drone.

Optional `port` values must be integers from 1 to 65535 and unique across the
world. Explicit ports are reserved first; streams without a port take the next
free slot in their drone's ten-port block. Allocation fails if that block is full.

With discovery enabled, all camera payloads
(`camera`, `hd_camera`, `monocular_camera`), including nested gimbal cameras,
are discovered in YAML order; GPS and LiDAR do not consume video ports.

| Drone | Camera indices | UDP ports |
| --- | --- | --- |
| drone0 | 0–9 | 5600–5609 |
| drone1 | 0–9 | 5610–5619 |
| drone2 | 0–9 | 5620–5629 |

The formula is `5600 + 10 * drone_number + camera_index`. The number comes from
the `droneN` name, independently of its PX4 instance, YAML order or selected subset.
For arbitrary drone names, the explicit/default PX4 `instance` supplies the number.
More than ten cameras, duplicate camera names, overlapping ports and invalid port
blocks fail before tmux launches. `ros2: false` is incompatible with camera relays.
Drones without cameras print a warning and get no relay panes.

Each relay runs as, for example:

```bash
ros2 run video_relay video_relay --ros-args \
  -p topic:=/drone1/front/color/image_raw -p host:=127.0.0.1 -p port:=5610 \
  -r __node:=video_relay_front -r __ns:=/drone1
```

For discovered cameras, the image namespace follows `sensor_namespace` when overridden. Each process
has a unique ROS node name. A `video_relay` window in each drone's tmux session
holds one pane per camera and follows the session's stop/detach lifecycle.
The original launch console prints warning-level routing lines such as:

```text
[WARN] [video-relay] drone0/front: /drone0/front/color/image_raw -> udp://127.0.0.1:5600
[WARN] [video-relay] drone0/down: /drone0/down/color/image_raw -> udp://127.0.0.1:5601
[WARN] [video-relay] drone1/front: /drone1/front/color/image_raw -> udp://127.0.0.1:5610
```

The relay itself also emits a ROS warning with its topic and destination at startup.
These UDP feeds do not automatically switch when QGC's active drone changes;
select the desired port in QGC. Relays retain the lightweight 640x480/10 FPS
software-encoding defaults, so enabling many cameras increases CPU/network load.

The canonical Python ROS entry point is:

```bash
ros2 run video_relay video_relay --ros-args -p topic:=/drone0/camera/color/image_raw
```

The Pegasus launcher starts one `ros2 run video_relay video_relay` process per
stream and supplies its topic, destination and node namespace through ROS arguments.
The standalone package contains only the C++ relay runtime.

## Identify the simulation bottleneck

Enable optional Python callback profiling in the world file:

```yaml
simulation:
  physics_hz: 250
  render_hz: 50
  profile: true
```

`profile` defaults to false. Every five wall-clock seconds `SIM_PROFILE` reports
the twelve largest inclusive callback times, including `app.update`, vehicle
state reads, force/torque writes, propeller visuals, sensor updates and backend
updates. `total_ms` is cumulative time in the reporting window; `avg_ms` is per
call. Nested rows overlap and must not be added together. Times include native
calls and waits; they are not GPU kernel measurements or CPU-utilization values.
Callbacks are wrapped before Pegasus registers them, including callbacks that
Kit dispatches on another Python-capable thread. Profiling adds overhead.

If vehicle callbacks dominate, optimize the identified callback. If `app.update`
is much larger than the measured callbacks, use Tracy to investigate PhysX,
rendering, Cesium, driver synchronization and other native work. Keep the same
world, drone count and settings when comparing changes. Disable profiling again
for final RTF measurements. The profiler itself does not change physics rates or force equations.

## Isaac Sim 6 camera writer scheduling

Legacy Pegasus `Camera.set_frequency` does not author `omni:sensor:tickRate`.
The project now applies `OmniSensorAPI` to each payload camera and sets that
attribute from `config.frequency` (or the validated default) during camera
initialization. This schedules native render products/ROS helper writers, in
addition to the legacy Python acquisition rate. It prints the native rate for
each camera. ROS CameraInfo and depth helpers share that camera schedule.

For the custom-writer bottleneck described in IsaacSim discussion #442, make an
A/B comparison with the same world, camera payloads, rendering and physics rates:

```yaml
ros2: true
ros2_graphical_sensors: false
```

This keeps cameras and ordinary ROS sensor publishers, while preventing this
project's camera/LiDAR ROS helper writers from being attached. Start a fresh
simulator for each comparison, without `--video-relay` in the disabled-writer run.
RTF is still printed in the simulator console. Set the switch back to `true`
(the default) for image publication/QGC. This switch does not disable separate
ROS publishing graphs already authored in a custom USD stage, or the camera's
own internal annotators. A large speed difference implicates the graphical ROS
publishing path; little difference points to other rendering/native work.

After enabling publication, try a camera `config.frequency` of 10 Hz with the
existing 50 Hz rendering rate. This change does not promise real-time performance;
compare measured RTF and verify actual image reception.

## Performance overrides and direct tensors

All six settings can be overridden for an individual run without editing YAML:

```bash
bash launch_as2.bash --config config/world.yaml --no-attach \
  --physics_device cuda --physics_hz 300 --physics_threads 0 \
  --render_quality fast --direct_tensors --profile
```

Use the same arguments with `launch_isaacsim.bash` for a simulator-only run.
Both underscore and hyphen spellings work, with separate values or `--flag=value`
for device/rate/thread/render settings. Boolean flags are `--profile`,
`--no-profile`, `--direct-tensors` and `--no-direct-tensors` (the last two also
accept underscores). These are shell flags, rather than ROS launch `name:=value`
arguments. Unspecified flags retain YAML values.

| Setting | Default | Behavior |
| --- | --- | --- |
| physics_device | cuda | Passed to `SimulationManager.setup_simulation(device=...)`; actual device printed at startup |
| physics_hz | 250 | Sets `dt=1/physics_hz`; must be a positive integer at least render_hz |
| physics_threads | -1 | Keep current setting; 0 serial PhysX dispatch; positive values select worker count |
| profile | false | Enable SIM_PERF and inclusive SIM_PROFILE output |
| render_quality | current | Keep existing rendering; fast selects RaytracedLighting and disables reflections, indirect diffuse and AO |
| direct_tensors | false | Enable the project-local Pegasus four-rotor Warp IO adapter |

`physics_threads` changes `/persistent/physics/numThreads`, not Kit's general
Carb/TBB thread pool. CUDA physics still performs CPU dispatch work. The fast
render preset reduces visual effects and can change camera images.

Direct tensor IO uses the original Pegasus `Multirotor.update` force model.
Forces remain on their original rotor/body rigid bodies in local coordinates.
The adapter accumulates local forces and torques, preserving application-point
moments, then submits one native batched wrench operation. Body pose/velocities
are packed into one readback, and propeller visuals into one articulation write.
External force/torque calls outside the vehicle update retain the original API.
The adapter targets the installed Isaac Sim 6.2 experimental Warp RigidPrim's
internal native view, independently of the rs_isaac_uav_sim Torch adapter. It
rejects unsupported layouts rather than approximating the vehicle as one body.
It rebuilds views on start and releases them on stop.

Compare the same world, sensor settings, flight state and drone count with
`--no-direct-tensors` and `--direct-tensors`. Start at 250 Hz, then test 300 Hz;
leave render_hz unchanged. Check hover, attitude response, timestamps and sensors
as well as RTF. CUDA behavior and performance require validation on the target
machine; offline tests exercise configuration, callbacks, force/state semantics
and native Warp CPU buffer operations. Profiling adds overhead, so disable it
for final RTF comparisons.

## Physical sensor sampling rates

Optional `simulation.sensor_rates` entries change Pegasus's physical sensors
before initialization. Omitted entries keep their existing Pegasus defaults;
adding a `gps` payload does not itself set the physical GPS model's rate.

```yaml
simulation:
  physics_hz: 250
  render_hz: 50
  sensor_rates:
    imu: 250
    magnetometer: 50
    barometer: 50
    gps: 10
```

Allowed names are `imu`, `magnetometer`, `barometer` and `gps`. Values must be
finite, positive numbers no greater than `physics_hz`. They are simulated-time
rates, independent of camera sampling. Startup prints `SIM_SENSOR_RATES` for
every drone so overrides can be verified. Sensor updates remain on Pegasus's
native physics-step scheduler: a requested period is rounded up to a whole
number of physics steps, and the first sample is immediate. For predictable
cadence, select rates that divide physics_hz, as in the 250 Hz example above.

This changes sensor sampling and message frequency, not physics dt or the force
model. Check PX4 estimator and flight behavior before using changed sampling
rates for missions. The native Pegasus extension is not modified.

## ROS-only camera acquisition

For cameras consumed exclusively through the project's native ROS image helpers,
opt in per camera:

```yaml
payload:
  - model_type: camera
    model_name: camera
    config:
      frequency: 25
      resolution: [640, 480]
      depth: false
      ros_only: true
```

The default is false, preserving legacy Python frame acquisition. With true,
Pegasus still creates/configures the camera and render product, but the project
pauses the legacy Camera object's Python acquisition callback and detaches its
RGB/depth frame annotators after start. The callback normally evaluates the
postprocess graph synchronously and fetches frame data that this project's ROS
adapter never reads. Native ROS RGB, CameraInfo and optional depth helpers remain
on the same render product. Both `ros2` and `ros2_graphical_sensors` must be true.
Python `get_current_frame` image data is not populated in this mode. External
Python consumers requiring frame data should leave ros_only false.

This reduces acquisition overhead; it does not eliminate rendering or the ROS
publisher's image transfer cost. Keep physics, render rate, resolution, renderer
and profiling identical for an A/B test. For 25 Hz cameras, render_hz 25 gives
an integer 10 physics steps per app update at 250 Hz physics; render_hz 50 is
also supported. Wait until image topics are publishing before timing. Verify
image contents, calibration, timestamps, and topic rate after applying the
change. The topic rate measured in wall time is roughly configured camera rate
multiplied by RTF. GPU performance and native ROS delivery require validation in
Isaac Sim; offline tests only cover configuration and acquisition calls.

## PX4 tuning environment file

Pass a Bash environment file to the AS2 launcher:

```bash
./launch_as2.bash -x --no-attach --config config/custom_world.yaml \
  --px4-env-file config/px4/quad.common.env
```

Example `config/px4/quad.common.env`:

```bash
# PX4 SITL startup reads PX4_PARAM_<parameter name>.
PX4_PARAM_COM_OF_LOSS_T=15
```

The option accepts `--px4_env_file` as an alias, and both separate-value and
`--px4-env-file=FILE` forms. Relative paths resolve against the project directory,
matching `--config`. Files are checked for readability and Bash syntax before any
processes launch. The file is a trusted Bash script: comments and `export`
assignments work; ordinary assignments are exported automatically.

The file is sourced by a wrapper inside the simulator's tmux pane (or generated
GNOME terminal command), rather than relying on the tmux server's inherited
environment. Existing tmux servers therefore receive the selected values too.
The selected file overrides inherited variables of the same names. AS2 nodes
and the DDS agent are not sourced through this wrapper. The simulator's PX4
children inherit the values; all autolaunched drones share this tuning file,
while the backend still assigns individual DDS namespaces. Verify parameters in
QGC after startup because PX4's later startup commands can override some values.

Omitting the option preserves existing launch behavior. It cannot be combined
with `-s`/`--no-simulation`, and it does not configure externally launched PX4.
This loads PX4 environment assignments, not ArduPilot `.parm` or QGC `.params`
file formats. No firmware rebuild is required for tuning environment changes.


## Select the simulator autopilot

`--autopilot` accepts `px4` (default) or `ardupilot`. The simulator chooses the
corresponding Pegasus backend; it never starts PX4 when ArduPilot is selected.
Both separated and equals-style arguments work:

```bash
bash launch_isaacsim.bash --autopilot=px4 --px4_dir /path/to/PX4-Autopilot
bash launch_isaacsim.bash --autopilot=ardupilot --ardupilot_dir /path/to/ardupilot
```

`--px4-dir`/`--px4_dir` default to `PX4_DIR`, falling back to `~/PX4-Autopilot`.
`--ardupilot-dir`/`--ardupilot_dir` default to `ARDUPILOT_DIR`, falling back to
`~/ardupilot`. An explicit directory overrides its environment variable. These
options also work with `launch_as2.bash`, which forwards the resolved directories
to its simulator pane instead of relying on the tmux server's environment.

ArduPilot uses the installed Pegasus `ArduPilotMavlinkBackend`. World settings can coexist with the `px4` section:

```yaml
ardupilot:
  enabled: true
  autolaunch: true
  model: gazebo-iris
  enable_lockstep: false
```

Autolaunch checks for `Tools/autotest/sim_vehicle.py` and
`build/sitl/bin/arducopter` in the selected checkout before starting Kit. Set
`ardupilot.autolaunch: false` for externally started SITL, or
`ardupilot.enabled: false` for no autopilot backend. `--print-config` supports
both choices without requiring the SITL build or Isaac Sim.

The selector configures the simulator backend. The existing AS2 Pixhawk platform,
PX4 DDS routing and `-x` agent integration are unchanged; ArduPilot flight through
AS2 requires configuring the appropriate AS2 platform separately. PX4 tuning
files (`--px4-env-file`) are accepted only with `--autopilot=px4`.


## Autopilot-specific tuning files

PX4 consumes a trusted Bash `.env` file. ArduPilot consumes a `.parm` defaults
file passed to `sim_vehicle.py --add-param-file`; it is never sourced as shell.

```bash
bash launch_as2.bash --autopilot=px4 --px4-env-file config/px4/quad.common.env
bash launch_as2.bash --autopilot=ardupilot --config /path/to/ardupilot_world.yaml --ardupilot-param-file config/ardupilot/quad.common.parm
bash launch_isaacsim.bash --autopilot=ardupilot --config /path/to/ardupilot_world.yaml --ardupilot-param-file config/ardupilot/quad.common.parm
```

`--px4_env_file` and `--ardupilot_param_file` are aliases; separate-value and
`--option=FILE` forms work. Each option requires its matching autopilot. Files
must exist and be readable. PX4 files additionally undergo Bash syntax checking.
ArduPilot interprets its parameter file using its own SITL parser. The obsolete
`--ardupilot-env-file` option has been removed.

The AS2 launcher resolves relative paths against the project directory and passes
absolute paths into tmux. The direct simulator launcher resolves relative paths
against the caller's current directory. Files are optional and are applied only
when explicitly supplied. AS2 rejects both tuning options with `-s`/`--no-simulation`.
ArduPilot parameter files require `ardupilot.enabled: true` and
`ardupilot.autolaunch: true`; with external SITL, pass `--add-param-file` to your
own `sim_vehicle.py` command instead.

PX4 environment assignments are exported only in the simulator pane. Each
ArduPilot instance receives the same additional `.parm` defaults alongside the
standard defaults for its selected frame. The project-local adapter preserves
Pegasus's instance IDs, JSON model, temporary SITL state directory and resolved
home location; the installed Pegasus extension is unchanged.


## Select the active world autopilot

A world YAML can contain both `px4:` and `ardupilot:`. `--autopilot=px4`
(the default) uses only `px4:`; `--autopilot=ardupilot` uses only `ardupilot:`.
Only the selected section is validated, populated with defaults and used to
resolve tuning files. The inactive section is preserved without validation or
file access, and its backend is never started. A missing active section gets
that autopilot's defaults.

```yaml
px4:
  enabled: true
  autolaunch: true
  env_file: config/px4/quad.common.env
ardupilot:
  enabled: true
  autolaunch: true
  param_file: config/ardupilot/quad.common.parm
```

Use the same world with either `--autopilot=px4` or `--autopilot=ardupilot`.
Explicit tuning-file flags must still match the selected autopilot.


## Tuning files in the world YAML

Each autopilot section can name its tuning file directly. Both sections may
coexist; only the CLI-selected one is applied:

```yaml
px4:
  env_file: config/px4/quad.common.env
  enabled: true
  autolaunch: true
```

```yaml
ardupilot:
  param_file: config/ardupilot/quad.common.parm
  enabled: true
  autolaunch: true
```

Both fields are optional nonempty path strings. Relative YAML paths resolve
against this project's root directory; absolute paths and `~` are also supported.
Effective world YAML stores absolute paths so moving it to `/tmp` preserves
file references. A supplied `--px4-env-file` or `--ardupilot-param-file` overrides
the corresponding YAML value.

Both shell launchers read these settings automatically. Direct Python simulator
launches also apply the PX4 environment before Kit starts and pass ArduPilot
parameters to SITL. PX4 exports are applied once when launched through tmux.
With `launch_as2.bash -s`, YAML tuning files are ignored because the simulator
is already running; explicitly supplied tuning file flags still require launching
it. ArduPilot `param_file` requires enabled, automatically launched SITL.


## ArduPilot localhost MAVLink routing

SITL's MAVProxy sends two explicit UDP outputs:

- Pegasus: `udpout:127.0.0.1:<14600 + 10 * instance>`; the matching backend
  listens on `udpin:127.0.0.1:<same port>`.
- QGroundControl: `udpout:127.0.0.1:14550` for all vehicles.

`--no-extra-ports` disables sim_vehicle.py's automatic duplicate output.
Pegasus does not bind QGC's port 14550. This avoids competing localhost receivers
and applies with or without an additional `.parm` file. JSON physics traffic
remains on Pegasus's separate `9002 + 10 * instance` ports.
For externally launched SITL, add the corresponding Pegasus output yourself,
for example `--out udpout:127.0.0.1:14600` for instance 0, as well as the QGC
output. Restart the simulator/SITL after changing this routing.


## Stop ArduPilot windows

Run `./stop.bash` (or its `./stop.sh` alias). It closes project-owned ArduPilot,
MAVProxy console/map and xterm windows as well as the existing tmux sessions.
New SITL launches carry project/instance ownership tags and a temporary-directory
marker so detached GUI processes remain identifiable. Older launches using a
parameter file inside this project are recognized through their sim_vehicle
command and shared SITL working directory. Cleanup escalates from interrupt to
terminate and kill only for matching processes; unrelated ArduPilot sessions and
the shared GNOME terminal server are excluded. Normal Pegasus backend shutdown
uses the same per-instance cleanup.


## ArduPilot Guided takeoff rejected after arming

The `gazebo-iris` frame defaults enable a simulated sonar. It can report a height
unrelated to the Isaac USD ground. Guided takeoff rejects a target below that
reported range when rangefinder navigation is enabled. In the diagnosed log,
QGC requested 3.048 m while RFND reported 33.75 m.

The project parameter file sets `RNGFND1_TYPE 0` and `WPNAV_RFND_USE 0` because
this bridge does not supply a rangefinder matched to the Isaac terrain. Takeoff
then uses altitude above home. Restart SITL to apply the defaults. Revisit these
settings if integrating an actual simulated rangefinder. Arming and EKF checks
remain enabled.
