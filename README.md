# Project Pegasus Simulator in Isaac Sim

This project aims at installing and running a photorealistic simulation of a drone using [Pegasus Simulator Fork](https://github.com/Lanot/PegasusSimulator/tree/isaac-sim-6) , [Nvidia Isaac Sim](https://developer.nvidia.com/isaac/sim) and [Aerostack 2](https://github.com/aerostack2/aerostack2). 

Here a short video of the resulting simulation:

https://github.com/user-attachments/assets/a465b64a-a23c-4e7f-9d47-6908acafc153

https://github.com/user-attachments/assets/dde015c6-1d9d-4e26-9ad8-0b7a1ecae015

Credits to https://github.com/gdaudt, as the creator of the indoor ship environment shown in this video.

## World and swarm configuration

See [WORLD_CONFIG.md](WORLD_CONFIG.md) for the current config-based workflow.
It also documents the simulated rangefinder payload for PX4,
ArduPilot and ROS 2 range messages.
`config/world.yaml` and `config/world_swarm.yaml` now drive Isaac Sim, AS2 and
the ground station. `launch_as2.bash` starts the simulator by default (like the
Gazebo project); use `-s` when it is already running. The default single drone is
now **drone0**. The older single-drone instructions below are retained as history.

The optional `--video-relay` flag starts ROS video relays for per-drone streams or cameras declared in
the selected world. The separate `video_relay` package is optional: if it is not
available in the sourced ROS environment, the launcher prints a warning and
continues without video relays. See [WORLD_CONFIG.md](WORLD_CONFIG.md) for the one-time package
build, automatic per-drone UDP port allocation and console routing warnings.

## Performance options (Isaac Sim 6.2)

Both launchers accept `--physics_device`, `--physics_hz`, `--physics_threads`,
`--profile`, `--render_quality` and `--direct_tensors`. Hyphenated spellings also
work. CLI values override the corresponding `simulation` fields in the world YAML.

```bash
bash launch_isaacsim.bash --config config/world.yaml \
  --physics_device cuda --physics_hz 300 --physics_threads 0 \
  --render_quality fast --direct_tensors --profile
```

For the full AS2 stack, use the same flags with `bash launch_as2.bash`. The AS2
launcher writes an effective world file for the simulator and accompanying nodes.
Use `--no-profile` or `--no-direct-tensors` to override a YAML `true` value.

Defaults preserve the existing CUDA, 250 Hz physics and 50 Hz rendering, with
`physics_threads=-1`, `render_quality=current` and `direct_tensors=false`.
`physics_threads=0` selects serial PhysX CPU task dispatch while keeping CUDA
physics. `-1` leaves the existing worker setting unchanged.

The optional direct tensor adapter is local to this project. It batches the
four rotor forces and body wrench, reads body pose and velocity together, and
batches propeller visual updates. It preserves each force's local frame and
application moment; the original Pegasus extension is unchanged. This path uses
Isaac Sim 6.2's internal experimental Warp view and currently requires the
Pegasus four-rotor `/body`, `/rotor0` ... `/rotor3` layout. Native views are
released on stop and recreated on start. See [WORLD_CONFIG.md](WORLD_CONFIG.md)
for the complete settings and measurement guidance.

## CUSTOM Isaac Sim 6.x (Ubuntu 24.04 / ROS 2 Jazzy)

The standalone entrypoint now targets the `dev_6.0.1_custom` Pegasus port.
It uses `PegasusInterface.initialize_world()`, Kit updates and timeline callbacks;
there is no dependency on the removed `omni.isaac.core.World` API. Enablement of
Pegasus and the ROS bridge is explicit, so no saved Isaac Sim GUI settings are needed.
The entrypoint delegates to `scripts/isaacsim_app.py`, which loads
`scripts/isaacsim_scene.py` after Kit and extension startup; a following camera selected
through YAML or `--follow-camera` tracks live Pegasus physics state.

PX4-specific Python code is grouped under `scripts/autopilot/px4/`:
`cli.py` handles launch options and binary checks, `config.py` validates PX4
world settings and instances, `runtime.py` builds vehicle backends, and
`backend.py` isolates each process's DDS namespace/environment. The launcher,
world reader and scene delegate to those modules. The old `scripts/px4_backend.py`
is a compatibility import. Configuration modules stay usable before Kit starts;
Pegasus backend imports remain deferred until PX4 is enabled at runtime.

Prerequisites:

- Isaac Sim 6.x with a working NVIDIA driver.
- The migrated Pegasus checkout at `~/IsaacSim-Extensions/PegasusSimulator`.
  The project does not patch or modify that installation. 
  Suitable PegasusSimulator Fork: https://github.com/Lanot/PegasusSimulator/tree/isaac-sim-6
- Built PX4 SITL at `~/PX4-Autopilot` (the binary is checked before starting Kit).
- ROS 2 Jazzy, built Aerostack2, `as2_platform_pixhawk` and `px4_msgs` matching
  the PX4 firmware's DDS message definitions. These are separate installations;
  this example does not install them or change the PX4 checkout.
- Micro XRCE-DDS Agent compatible with that PX4 firmware, plus tmux/tmuxinator
  when using the AS2 launcher. The historical v1.14 instructions below are not a
  recommendation to use v1.14 message definitions with newer firmware.

Start the simulator (Pegasus autostarts PX4; do not also run `launch_sitl.bash`):

```bash
source /opt/ros/jazzy/setup.bash
cd ~/workspaces/aerostack2_ws/src/project_pegasus_isaac_sim
bash launch_isaacsim.bash
```

Set spawn positions, world assets, camera behavior and backends in the world YAML,
then select that file:

```bash
./launch_isaacsim.bash -m
./launch_isaacsim.bash --config ./config/world.yaml

# or better with selecting PX4 and custom world, other options:
./launch_as2.bash "${opts[@]}" --config ./config/custom_world.yaml --video-relay --headless --no-attach --autopilot=px4

# or better with selecting ArduPilot and custom world, other options:
./launch_as2.bash "${opts[@]}" --config ./config/custom_world.yaml --video-relay --headless --no-attach --autopilot=ardupilot
```

For example, `follow_camera: true` enables tracking; `follow_drone` selects the
drone. `world_usd` opens a custom Z-up stage in meters and each drone's `xyz`
sets its spawn position. The supplied worlds default to an empty ground plane.
See [WORLD_CONFIG.md](WORLD_CONFIG.md) for the complete schema.

Optional installation overrides:

```bash
export ISAACSIM_PATH="$HOME/sim/IsaacSim-6.2.0"
export PEGASUS_SIMULATOR_DIR="$HOME/sim/IsaacSim-Extensions/PegasusSimulator"
export PX4_DIR="$HOME/sim/PX4-Autopilot"
export ARDUPILOT_DIR="$HOME/sim/ardupilot"
```

All options: `python3 scripts/isaac_sim_run.py --help` (does not start Kit).
The script accepts `--autopilot=px4` (default) or `--autopilot=ardupilot`.
Use `--px4_dir` (default: env `PX4_DIR`) or `--ardupilot_dir` (default: env `ARDUPILOT_DIR`)
to select the corresponding checkout. Hyphenated directory options are also
supported. See [WORLD_CONFIG.md](WORLD_CONFIG.md#select-the-simulator-autopilot).

In a second terminal, source your built AS2 and Pixhawk platform workspaces, then:

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspaces/aerostack2_ws/install/setup.bash
# Source a separate as2_platform_pixhawk workspace here if applicable.
cd ~/workspaces/aerostack2_ws/src/project_pegasus_isaac_sim
bash launch_as2.bash -s -x
```

`-x` now runs `MicroXRCEAgent udp4 -p 8888`, rather than opening a physical
serial device. Alternatively run that command manually and omit `-x`.
The selected world config supplies drone names, PX4 instances and namespaces.
Use `px4.autolaunch: false` for external SITL or `px4.enabled: false` to omit
the MAVLink backend. Configure the external PX4 process's DDS namespace to match.

The ROS bridge publishes `/clock`. Configure `use_sim_time:=true` on AS2 nodes
that should follow simulation time. Camera frequency now uses the actual Pegasus
`frequency` option. LiDAR creation uses the Isaac Sim 6 experimental RTX API,
while Pegasus retains sensor scheduling. Project-local ROS helper graphs publish
RGB, depth, camera info, point clouds and laser scans using the current bridge
API, avoiding the legacy backend's CameraInfo list/reshape incompatibility.

Bounded runtime check (requires a working GPU):

```bash
bash launch_isaacsim.bash --config config/world.yaml --headless --max-steps 120
```

For a physics-only check, use a separate world file with `px4.enabled: false`,
`ros2: false`, `world_name: empty`, and no camera/LiDAR payloads. A
`PEGASUS_RUN_COMPLETE` marker confirms completion of the update loop, not flight
or telemetry. Kit closes in a `finally` block on failure.

Validation of this migration was limited to offline API checks, syntax checks and
mocked lifecycle regression checks against the installed 6.0.1 source. Rendering,
sensor contents, PX4 DDS telemetry and AS2 flight still need a working GPU session.

## Legacy installation reference (Isaac Sim 4.2 / Humble)

The remaining instructions below describe the original upstream setup. Use the
6.x instructions above with the migrated entrypoints.

## Installation

This project has been tested in Ubuntu 22.04, Isaac Sim 4.2.0 and ROS 2 (Humble). It is recommended to have an Nvidia GPU with CUDA enabled capabilities and enough VRAM (tested on Nvidia RTX4090).

Note: Check Troubleshooting section if you have installation problems and remember to deactivate conda for all the building steps performed in the following sections (how to deactivate is also in Troubleshooting section)

### Clone this repository
```
mkdir ~/workspace
cd ~/workspace
https://github.com/Lanot/aerostack2-project_pegasus_isaac_sim.git
git checkout dev/isaac-sim-6

# Or origin:
# git clone https://github.com/aerostack2/project_pegasus_isaac_sim
```

### Install dependencies and remove conda activation from .bashrc
```
sudo apt-get install tmux tmuxinator
```

If conda is installed already in your system, remove everything related to conda from .bashrc and run this command:
```
conda config --set auto_activate_base false
```


## Origin Isaac Sim 4.x (Ubuntu 22.04 / ROS 2 Humble)
### Install Pegasus Simulator and Isaac Sim 4.2.0

Follow this instructions to install Isaac Sim 4.2.0 (https://pegasussimulator.github.io/PegasusSimulator/source/setup/installation.html)

You should be able now to run:
```
# Run the bundled python interpreter and see if it prints on the terminal "Hello World."
$ISAACSIM_PYTHON -c "print('Hello World.')"

# Run the python interpreter and check if we can run a script that starts the simulator and adds cubes to the world
$ISAACSIM_PYTHON ${ISAACSIM_PATH}/standalone_examples/api/omni.isaac.core/add_cubes.py
```
Install Pegasus Simulator (https://pegasussimulator.github.io/PegasusSimulator/source/setup/installation.html#installing-the-pegasus-simulator)

### Build PX4
Important note about PX4: set parameter `COM_OF_LOSS_T` to a high value (e.g. 15 seconds) (more info [here](https://docs.px4.io/v1.14/en/flight_modes/offboard.html#offboard-parameters)). Sometimes simulation can be slowed down (not noticeable) but this small de-sync can trigger a failsafe of PX4. One way of doing it is modifying `<root_to_px4>/PX4-Autopilot/build/px4_sitl_default/rootfs/etc/init.d-posix/px4-rc.params` and include:

```
#!/bin/sh
# shellcheck disable=SC2154

param set-default COM_OF_LOSS_T 15
```

After, build and install PX4 (release 1.14.3) as explained in the Pegasus Docs (https://pegasussimulator.github.io/PegasusSimulator/source/setup/installation.html#installing-px4-autopilot)


### Install ROS 2 (Humble)

Install full version of ROS 2 (Humble) as in https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html

Note: remember to upgrade the libraries explained in the ROS 2 docs if you don't want ROS 2 to mess with your ubuntu basic libraries.

### [Optional] Installation check
Download QGroundControl (https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html#ubuntu)

To check the installation is successful until this point:
```
source /opt/ros/humble/setup.bash
cd ~/workspace/project_pegasus_isaac_sim
$ISAACSIM_PYTHON ./scripts/isaac_sim_run.py
```
Now the simulation with Pegasus Simulator and Isaac Sim will be running. Run now QGroundControl:
```
cd <qgroundcontrol_path>
./QGroundControl.AppImage
```
In QGroundControl you can now press "Take Off" and after, set navgation points for the drone to move. If this is working, you have everything until this point properly installed and working.

### Build Micro XRCE-DDS Agent & Client
Here it is being build from source but it can be installed in other ways (check: https://docs.px4.io/main/en/ros2/user_guide.html).

Note1: Remember to have conda deactivated properly.

Note2: If build error, fix CMakeList.txt as in https://github.com/PX4/PX4-Autopilot/issues/24477#issuecomment-2710838732
```
cd ~/workspace
git clone -b v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
mkdir build
cd build
cmake ..
make
sudo make install
sudo ldconfig /usr/local/lib/
```

### Install Aerostack2
Instal Aerostack2 base:
```
sudo apt install ros-humble-aerostack2
```

Clone and build `ros-humble-as2-platform-pixhawk` (if you have conda, remove libtiff `conda uninstall libtiff` and deactivate environment previous to build):
```
mkdir -p ~/workspace/as2_platform_pixhawk_ws/src
cd ~/workspace/as2_platform_pixhawk_ws/src
git clone https://github.com/aerostack2/as2_platform_pixhawk
git clone https://github.com/PX4/px4_msgs
cd px4_msgs
git checkout remotes/origin/release/1.14
cd ../..
rosdep init
rosdep install --from-paths src --ignore-src -r -y
colcon build
```

## Config [WIP]
Currently, the environment can be changed in `scripts/isaac_sim_run.py`, in the line:
```
# Launch one of the worlds provided by NVIDIA
self.pg.load_environment(SIMULATION_ENVIRONMENTS["Warehouse with Shelves"])
```

There are a few possible environments (https://pegasussimulator.github.io/PegasusSimulator/source/features/environments.html). We are working currently in enabling custom environments.

## Execution

### Launch Simulation with Teleoperation

Open a terminal and launch Isaac Sim simulation:
```
source /opt/ros/humble/setup.bash
cd ~/workspace/project_pegasus_isaac_sim

$ISAACSIM_PYTHON scripts/isaac_sim_run.py --autopilot=px4  --px4_dir <root_to_px4>/PX4-Autopilot
# or
$ISAACSIM_PYTHON scripts/isaac_sim_run.py --autopilot=ardupilot --ardupilot_dir <root_to_ardupilot>/ardupilot

```

Open another terminal and launch Micro XRCE-DDS Client:
```
source /opt/ros/humble/setup.bash
cd ~/workspace/Micro-XRCE-DDS-Agent/build
./MicroXRCEAgent udp4 -p 8888
```

Open another terminal and launch Aerostack 2 (to detach from tmux you can do CTRL-B + D, or to move in the different windows CTRL-B + 0,1,2..):

```
source /opt/ros/humble/setup.bash
source ~/workspace/as2_platform_pixhawk_ws/install/setup.bash
cd ~/workspace/project_pegasus_isaac_sim
./launch_as2.bash -n drone1
OR using swarm and custom world config, with auto started MicroXRCEAgent:
./launch_as2.bash -x -m --config ./config/custom_world_swarm.yaml
```

Now, you can teleoperate manually the drone in Isaac Sim, follow the instructions in the graphical interface that appeared. There are many topics being published, including RGB camera and LIDAR.

To finalize the execution, close Isaac Sim, exit Micro XRCE-DDS Client and close tmux sessions with the following command:

```bash
./stop_tmuxinator_as2.bash
```

### Launch a mission [WIP]
There are several missions that can be executed:

- **AS2 keyboard teleoperation control**: You can use the keyboard teleoperation launched with the ground station, using the flag `-t`:
  ```bash
  ./launch_ground_station.bash -n drone1 -t
  ```
- **AS2 Python API single drone mission**: You can execute a mission that used AS2 Python API, launching the mission with:
  ```bash
  python3 mission.py -n drone1
  ```
- **AS2 Python API multi-drone mission**: You can execute a mission that used AS2 Python API, launching the mission with:
  ```bash
  python3 mission_swarm.py
  ```
- **AS2 Python API single drone mission using GPS**: You can execute a mission that used AS2 Python API with GPS, launching the mission with:
  ```bash
  python3 mission_gps.py -n drone1
  ```
- **AS2 Mission Interpreter single drone mission**: You can execute a mission that used AS2 Mission Interpreter, launching the mission with:
  ```bash
  python3 mission_interpreter.py -n drone1
  ```
- **AS2 Behavior Trees single drone mission**: You can execute a mission that used AS2 Behavior Trees, launching the mission with:
  ```bash
  python3 mission_behavior_tree.py -n drone1
  ```

You can force the end of all tmux sessions with the command:
```bash
tmux kill-server
```

If you are using gnome-terminal, you can end the execution by closing the terminal.

## Developers guide

All projects in aerostack2 are structured in the same way. The project is divided into the following directories:

- **tmuxinator**: Contains the tmuxinator launch file, which is used to launch all aerostack2 nodes.
  - **aerostack2.yaml**: Tmuxinator launch file for each drone. The list of nodes to be launched is defined here.
  - **ground_station.yaml**: Tmuxinator launch file for the ground station. The list of nodes to be launched is defined here.
- **config**: Contains the configuration files for the launchers of the nodes in the drones.
- **config_ground_station**: Contains the configuration files for the launchers of the nodes in the ground station.
- **launch_as2.bash**: Script to launch nodes defined in *tmuxinator/aerostack2.yaml*.
- **launch_ground_station.bash**: Script to launch nodes defined in *tmuxinator/ground_station.yaml*.
- **mission_\*.py**: Differents python mission files that can be executed.
- **stop_tmuxinator_as2.bash**: Script to stop all nodes launched by *launch_as2.bash*.
- **stop_tmuxinator_ground_station.bash**: Script to stop all nodes launched by *launch_ground_station.bash*.
- **stop_tmuxinator.bash**: Script to stop all nodes launched by *launch_as2.bash* and *launch_ground_station.bash*.
- **rosbag/record_rosbag.bash**: Script to record a rosbag. Can be modified to record only the topics that are needed.
- **trees\***: Contains the behavior trees that can be executed. They can be selected in the *aerostack2.yaml* file.
- **utils**: Contains utils scripts for launchers.

Both python and bash scripts have a help message that can be displayed by running the script with the `-h` option. For example, `./launch_as2.bash -h` will display the help message for the `launch_as2.bash` script.

**Note**: For knowing all parameters for each launch, you can execute the following command:

```bash
ros2 launch my_package my_launch.py -s
```

Also, you can see them in the default config file of the package, in the *config* folder. If you want to modify the default parameters, you can add the parameter to the config file.

## Troubleshooting
### Conda installation and compilation issues
Remove from `.bashrc` the conda init for the base environment. Source again `.bashrc` and run `sudo ldconfig`.

### PX4 process still running after closing simulation
```
killall px4
```

### Adding PX4 IMU Topic into PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml
```
# dds_topics.yaml
+  - topic: /fmu/out/vehicle_imu
+    type: px4_msgs::msg::VehicleImu
+    rate_limit: 200.0

cd ~/sim/PX4-Autopilot/
#or
#cd ~/PX4-Autopilot/

git apply ~/workspaces/aerostack2_ws/src/project_pegasus_isaac_sim/patches/px4-vehicle-imu-200hz.patch
#or
#git apply PATH_TO_PATCHES/px4-vehicle-imu-200hz.patch

make px4_sitl_default

```


### Video Relay from ROS2 to QGC via UDP
```
ROS2 Package: https://github.com/Lanot/ros2_video_relay

ros2 run video_relay video_relay --ros-args \
  -p topic:=/drone0/camera/color/image_raw \
  -p host:=127.0.0.1 \
  -p port:=5600
```



## PX4 IMU adapter for OpenVINS

The adapter converts `px4_msgs/msg/VehicleImu` into `sensor_msgs/msg/Imu`.
It divides `delta_angle` and `delta_velocity` by their respective integration
intervals in seconds, retaining gravity. It uses best-effort sensor QoS on both
ends and publishes once per valid input, without a timer or resampling. Invalid
integration durations, missing timestamps, non-finite values, and clipped
measurements are skipped with a throttled warning.

Build and source the package:

```bash
cd ~/workspaces/aerostack2_ws
colcon build --packages-select project_pegasus_isaac_sim --symlink-install
source install/setup.bash
```

Check Bridged IMU output
```bash
ros2 topic hz /drone0/bridge/out/imu --use-sim-time

ros2 topic echo /drone0/bridge/out/imu \
  --qos-reliability best_effort --once
```

These commands read `/drone0/fmu/out/vehicle_imu` and publish
`/drone0/sensors/imu_px4`. Relative names resolve within `namespace`;
absolute names beginning with `/` remain absolute. Configure OpenVINS to use
the output topic. Avoid publishing multiple IMU sources on the same output topic.

The default output is PX4's FRD body frame, labelled `imu`.
`--frame-id` (`frame_id:=` in launch) sets the label; ROS namespaces do not prefix
TF frame IDs. To convert both vectors to FLU, select `--axes flu` (`axes:=flu`)
and a suitable frame label. OpenVINS camera-to-IMU extrinsics must describe the
selected axes; changing a frame label does not rotate the data or publish TF.
Orientation is unavailable (`orientation_covariance[0] = -1`); angular velocity
and acceleration covariances remain unknown (all zero).

`timestamp_sample` is converted exactly from microseconds into the ROS header.
Ensure this timestamp shares the Isaac Sim camera clock. `use_sim_time` does
not perform that alignment. A known constant clock offset can be supplied using
`--time-offset SECONDS` (`time_offset:=SECONDS` in launch); it is added to each
sample timestamp. This does not correct drifting clocks. Receipt time is never
substituted for acquisition time. Simulation clock rewinds are passed through;
restart/reset the estimator when restarting the simulation.

The adapter does not enforce 200 Hz. Configure the source and DDS publication
rate accordingly, and check sample timestamp spacing. A DDS rate limit caps
output without combining skipped PX4 integration windows.
# Stereo and RGB-D camera payloads

The Pegasus extension must include the camera-rig implementation. Supported
payload types are `stereo_camera` (left/right), `rgbd_camera` (co-located RGB and
depth), and `realsense_camera` (left/right, RGB, depth and optional rig IMU).
Existing mono camera payloads are unchanged.

An executable world example is provided in `config/camera_rig_world.yaml`:

```bash
./launch_as2.bash --config config/camera_rig_world.yaml --autopilot px4 -x
```

This empty-world example checks sensor wiring and depth. For VIO, put the new
payload in your textured custom world; a uniform empty plane cannot supply the
corners that visual tracking needs.

To add one to your custom world's `payload` list:

```yaml
- model_type: realsense_camera
  model_name: camera_nadir
  config:
    model: d455                  # d435, d435i, d455; generic is also supported
    position: [0.30, 0.05, -0.025]
    orientation: [0.0, 90.0, 0.0] # ZYX degrees in FLU; +90 pitch points down
    frequency: 25
    resolution: [640, 480]
    color_resolution: [640, 480]
    clipping_range: [0.01, 100.0]
    depth: true
    aligned_depth: true
    pointcloud: false
    ros_only: true
    imu: {enabled: true, frequency: 250}
```

Remove/rename a previous camera with the same model_name before adding a rig.
All camera names must be unique within a drone, including nested fixed gimbals.
The new rig convention correctly uses wxyz camera quaternions; use **positive
90-degree pitch** for nadir. The legacy monocular camera is not reinterpreted.

Use `model_type: stereo_camera` for a stereo-only payload (`color` and `depth`
default off, baseline defaults to 0.10 m). Use `rgbd_camera` for a single color
view plus metric depth. RealSense-style D435/D435i presets have 0.050 m baseline,
and D455 has 0.095 m. D435i/D455 enable a mounted FLU IMU by default; disable it
with `imu: {enabled: false}` if using your existing FCU IMU. The default optional
IMU rate is 250 Hz and must divide physics_hz. A 25 Hz camera requires rendering
at a multiple of 25 Hz; for 30 Hz use render_hz 30/60/etc.

These are ideal geometry/renderer-depth presets, not RealSense firmware or IR
noise emulation. Intrinsics, baseline, RGB offset and IMU noise are configurable.
The RGB view defaults to the rig centre rather than an undocumented factory
offset. Stereo images are rendered color images on `left/image_raw` and
`right/image_raw`; they are not synthetic infrared sensor measurements.

Topics under `/drone0/camera_nadir` include:

* `left/image_raw`, `right/image_raw` and their `camera_info` topics.
* `color/image_raw`, `color/camera_info`.
* `depth/image_rect_raw`, `depth/camera_info` (`32FC1` optical depth in metres).
* `aligned_depth_to_color/image_raw` and `camera_info`, rendered from the RGB view.
* Optional `depth/points` and `imu`.

Native paired CameraInfo provides stereo R/P. Use image_proc when a consumer
requires images explicitly remapped to that rectified projection. OpenVINS can
use the raw stereo topics with the calibration exporter in the Pegasus repo:

```bash
python3 /path/to/PegasusSimulator/tools/camera_rig_calibration.py \
  --world config/camera_rig_world.yaml --camera camera_nadir --imu-axes frd \
  > /tmp/kalibr_imucam_chain.yaml
```

Use `--imu-axes flu` for MAVROS or `--imu-axes rig` for the camera's own FLU IMU.
For stereo OpenVINS set `use_stereo: true` and `max_cameras: 2`. Rendered RGB-D
depth is intended for consumers supporting a depth image; standard OpenVINS
does not directly fuse it.

After building this ROS package, check a running D455 rig:

```bash
ros2 run project_pegasus_isaac_sim check_camera_rig.py \
  --namespace drone0 --camera camera_nadir --mode realsense --baseline 0.095 --imu
```

The read-only checker verifies common image timestamps, optical TF baseline,
CameraInfo frames/dimensions/projection, finite depth and optional IMU timing.
Static camera/IMU TF is independent of vehicle state publication; the FLU parent
frame `drone0_base_link` must still be connected by your normal vehicle TF source.

Offline world-validation tests: `python3 -m unittest discover -s tests -p test_camera_payloads.py -v`.
