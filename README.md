# QBOTIX Autonomous Navigation

ROS 2 **Jazzy / Ubuntu 24.04**, built natively on the AGX or inside the laptop's
Jazzy container. Do not source Lyrical into a Jazzy terminal. This repository contains the repaired autonomy workspace and simulation tools.
No firmware has been flashed or physical rover behavior certified.

## What changed

- A normal ROS 2 Livox package, installed configuration/RViz resources, declared
  dependencies, and nondestructive build scripts replace the old startup assumptions.
- The active final URDF now has +X forward and +Y left while preserving CAD geometry.
  Its front sensor chain supplies the IMU/chassis transform. There is no zero-offset
  scanner assumption. The other historical URDF variants are not deployment models.
- FAST-LIO can initialize a gravity-aligned world from a stationary IMU. This is
  essential for the tilted mount: the upstream initialization otherwise keeps a
  tilted initial sensor coordinate system. It does **not** determine geographic north.
- `/Odometry` contains IMU-origin body-axis velocity and corrected pose covariance.
  `/odom` converts pose, velocity, lever-arm effects and covariance to `base_link`.
- OctoMap inserts sensor-origin clouds. Terrain grids follow a moving, gravity-aligned
  frame with a bounded 1.5-second world-coordinate accumulation window. Nav2 consumes `/projected_map`; local control uses continuous `camera_init`.
- Terrain cost decoding uses GridMap's own conversion/indexing and timestamped TF.
  Unknown and lethal costs have distinct semantics; unobserved ground is not inferred
  safe. Sparse terrain can therefore prevent a route rather than silently allow it.
- Both manual and autonomous commands pass collision monitoring. The final gate is
  the only intended `/cmd_vel` publisher. It clamps/rate-limits calibrated commands,
  checks fresh sensors/odometry, requires an operator lease, and has a latched stop.
- GPS goals require an explicit geographic/map registration and covariance/freshness
  checks; goals are replaced asynchronously.

Defaults: autonomous **0.15 m/s, 0.30 rad/s**; manual **0.30 m/s, 0.50 rad/s**.
These are SI requests, not a measured speed guarantee for an uncalibrated motor system.
The initial normalized output ceiling is also halved in autonomous mode (0.075 vs
0.15 manual); calibrate the usable effort range before expecting these SI limits.

## 1. Build on the AGX

Place this complete updated checkout at `/home/rover2027/irc_rover_ws_QBOTIX`.
If copying from this laptop, run **on the laptop** and adjust only the AGX IP if needed:

```bash
cd /home/inian/Documents/ChatGPT/ROS2/qbotix-autonomous-navigation
rsync -av --exclude=.git --exclude=build --exclude=install --exclude=log --exclude=.deps \
  ./ rover2027@10.1.90.32:/home/rover2027/irc_rover_ws_QBOTIX/
```

Then on the AGX:

```bash
cd ~/irc_rover_ws_QBOTIX
./scripts/bootstrap_jazzy.sh
./scripts/verify.sh
```

The bootstrap installs dependencies and SDK2 at pinned commit
`c0796f04c143143899c87a773d9f6b7136453c0b`, then builds this workspace with two build
jobs. It does not delete build/install folders. External apt/rosdep package versions
remain the target's installed Jazzy versions; this is not a fully locked container.
Do not run the old Livox `build.sh` inside this multi-package workspace.

A full build has **not** been completed in the assistant environment: only Lyrical
is exposed and Docker's socket is inaccessible. Target Jazzy compilation and replay
are required before declaring this deployment validated.

## 2. Check LiDAR networking

Connect MID-360 Ethernet and power. The provided JSON uses sensor `192.168.1.108`
and host `192.168.1.50`. Use the **AGX Ethernet interface**, which may differ from
the laptop's `enp3s0`:

```bash
ip -br -4 addr
export QB_LIDAR_INTERFACE=enp3s0
./scripts/preflight.sh
```

If `.50/24` is missing, assign it to the correct interface before rerunning preflight,
for example `sudo ip addr add 192.168.1.50/24 dev "$QB_LIDAR_INTERFACE"`. This is a
transient address; persist it in the machine's network manager only after checking
its other network profiles. Never assign `.50` to both laptop and AGX on the same LAN.

Do not start two Livox drivers. A bind error needs an address/UDP-port investigation;
a physically stopping sensor needs power/temperature/network diagnostics as well.
Neither condition is repaired by restarting RViz.

## 3. Map first — one AGX terminal

Keep the rover stationary through IMU initialization:

```bash
cd ~/irc_rover_ws_QBOTIX
./scripts/run.sh mapping
```

This launches the driver, URDF/state publishers, IMU relay, FAST-LIO, SAM,
odometry/perception adapters, OctoMap and terrain pipeline. It does not start the
motor gate or Nav2. Start RViz on the laptop with a matching **Jazzy** environment:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
rviz2 -d /path/to/irc_rover_ws_QBOTIX/src/irc_rover_navigation/config/rover_navigation.rviz
```

Alternatively use `./scripts/run.sh mapping use_rviz:=true` when a local graphical
session is available. For the existing laptop container use host networking. Expose
its display using your existing working RViz setup; this repository does not grant
blanket X server or privileged container access.

The preset displays the accumulated map, live obstacle points, path, robot,
occupancy grid and navigation costmaps (the last two costmaps appear only with Nav2).

## 4. Start navigation — replace the mapping terminal

Stop mapping with Ctrl+C; **do not launch another sensor stack alongside it**:

```bash
./scripts/run.sh navigation
```

The final command gate starts disarmed. Before physical output can be enabled,
complete `docs/CALIBRATION.md` and set the verified fields in
`src/irc_rover_navigation/config/hardware.yaml`. False flags are intentional:
geometry from CAD is available, but actual mounting, parked arm state, terrain
thresholds, drive response and firmware watchdog are not hardware-verified.
Restart bringup after editing this profile. Do not change only the installed YAML.

Both costmaps and collision polygons are generated from the same final URDF collision
geometry plus 8 cm padding. At zero joints the padded bounds are approximately
X=[-0.738,0.916], Y=[-0.607,0.685] m. This includes the modeled arm in that pose;
it is **not** a swept envelope for a moving arm or unmodeled attachments.

## 5. micro-ROS agent — second AGX terminal

Use the already working Jazzy agent and the actual serial device/baud:

```bash
cd ~/irc_rover_ws_QBOTIX
export QB_AGENT_SETUP=$HOME/microros_ws/install/setup.bash
export QB_SERIAL_DEVICE=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
export QB_SERIAL_BAUD=115200
./scripts/run.sh agent
```

If the agent is not installed, `scripts/bootstrap_agent.sh` builds an optional agent
workspace and prints its overlay path. The agent must also use ROS domain **0**.
Use `QB_ROS_DOMAIN_ID` consistently everywhere if changing the domain. The micro-ROS
client requests its DDS domain: setting the agent environment alone cannot change
a domain compiled/configured into the ESP32. Domain 0 matches the earlier working
firmware; verify its source before using another domain.

The current ESP32 sketch is **not present in this repository**. This implementation
assumes its `/cmd_vel` is an unstamped Twist with normalized effort and a confirmed
local watchdog <=500 ms. Do not connect a firmware variant with different units,
directions, arming behavior or timeout until that contract has been checked.

## 6. Operate from the laptop over SSH — third terminal

After verification, start a foreground autonomous enable lease **on the laptop**:

```bash
while true; do printf 'enable\n'; sleep 0.1; done | \
  ssh -T -o ServerAliveInterval=1 -o ServerAliveCountMax=3 rover2027@10.1.90.32 \
  'cd ~/irc_rover_ws_QBOTIX && ./scripts/run.sh enable autonomous --stdin-lease'
```

Then use the RViz Nav2 Goal tool to select a short, clear goal. Ctrl+C stops the
lease. Loss of the SSH input stream expires the lease; the final gate requests zero.
A local firmware watchdog is still necessary if the AGX or serial link fails.

For manual mode substitute `manual` in that command. Remap the existing Jazzy
teleop output to **`/manual/cmd_vel`**, set `publish_stamped_twist:=false`, and scale
linear/angular axes in **m/s and rad/s**. Keep your tested PS5 axis/button mapping.
Do not publish manual commands directly to `/cmd_vel`.

Explicit latched stop, from another AGX terminal:

```bash
cd ~/irc_rover_ws_QBOTIX
./scripts/run.sh stop
```

Stop the operator lease before resetting the stop:

```bash
./scripts/run.sh reset-stop
```

A reset leaves the rover disarmed. Start a fresh enable lease to resume.
This software stop is not a physical emergency power disconnect.

## 7. Validate the graph and save results

In a sourced Jazzy terminal (`source /opt/ros/jazzy/setup.bash` and this workspace's
`install/setup.bash`), with domain 0 and Fast DDS:

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /odom --once
ros2 topic echo /control/status
ros2 topic info /cmd_vel --verbose --no-daemon
ros2 run tf2_ros tf2_echo camera_init base_link
```

Expect roughly 10 Hz LiDAR / 200 Hz IMU; `/odom` must have plausible nonzero velocity
when moving, and the motor topic should have one publisher (command_gate) and the
ESP32 subscription. `/control/status` explains inhibited output.

Disarm and stop moving before saving, since map export temporarily blocks SAM:

```bash
mkdir -p /home/rover2027/qbotix_maps
ros2 topic pub --once /save_dir std_msgs/msg/String '{data: "/home/rover2027/qbotix_maps/run_001"}'
ros2 run nav2_map_server map_saver_cli -f /home/rover2027/qbotix_maps/run_001_2d -t /projected_map
```

SAM saves under `run_001/sequence/` and refuses to overwrite it. Ensure the parent
for the 2D map exists. Raw recordings remain valuable for validation:

```bash
ros2 bag record -o /home/rover2027/qbotix_maps/test_001 \
  --topics /livox/lidar /livox/imu /Odometry /odom /tf /tf_static /control/status
```

Bag replay, in two sourced Jazzy terminals with domain 0:

```bash
./scripts/run.sh mapping start_driver:=false use_sim_time:=true
```

```bash
ros2 bag play /home/rover2027/qbotix_maps/test_001 --clock --topics /livox/lidar /livox/imu
```

Only replay raw inputs into the running estimators; do not replay the recorded
odometry/TF alongside them. Physical output is disabled when `use_sim_time` is true.

## Operational limits and remaining acceptance

- Online operational bringup explicitly disables SAM loop closure: incremental
  OctoMap history is not yet rebuilt from optimized historical scan poses. This
  avoids silently mixing corrected and uncorrected occupancy. Drift and geographic
  alignment remain measurable requirements. Loading a saved 2D map alone does not
  relocalize FAST-LIO in a previous session; saved-map localization is not provided.
- Gravity, covariance, frame and terrain changes need stationary/slow-motion bag
  replay on the target. Live ground filtering is conservative and does not certify
  rough-terrain or negative-obstacle detection. Unknown ground blocks autonomous
  planning; inspect false unknown cells before adjusting thresholds.
- SAM is serialized to remove existing callback data races. Export/global-map
  publication may delay transforms on a large map. It stops at 2000 keyframes
  instead of allowing unbounded growth; plan mapping segments and save before then.
- The modeled arm must remain parked. Real suspension motion and attachments need
  a measured envelope. CAD geometry is not a physical clearance certification.
- A scalar drive calibration cannot remove all skid-steer slip or unequal motor
  response. Without encoders, LIO improves feedback but cannot guarantee zero drift
  or exact centimetre-level stopping on every surface.
- Service templates in `deploy/` are examples, not installed services. They start
  disarmed and navigation does not restart automatically after a fault. Adjust all
  paths and serial settings before installing them.

See `AUDIT.md` for baseline defects and `docs/REPAIR_STATUS.md` for implementation
and verification status. Do not treat passing offline tests as physical acceptance.

## Stationary MID-360 / RViz rehearsal

For the table-mounted LiDAR capture and isolated virtual waypoint test, follow
[docs/SIMULATION.md](docs/SIMULATION.md). This uses a separate capture launch and
a kinematic URDF/Nav2 simulator in domain 84; it does not connect virtual odometry
to the stationary real LiDAR or publish physical motor commands.

## Clone this repository

```bash
git clone https://github.com/inianexe/qbotix-autonomous-navigation.git irc_rover_ws_QBOTIX
cd irc_rover_ws_QBOTIX
```

The repository is private. Authenticate with your own GitHub account when cloning.
Source attribution and preserved third-party notices are described in [UPSTREAM.md](UPSTREAM.md).
