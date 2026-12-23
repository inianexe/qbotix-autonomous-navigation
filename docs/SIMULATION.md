# Stationary table capture -> RViz waypoint rehearsal

The MID-360 stays on the table. First capture the visible room, save a snapshot,
then move a virtual URDF rover through that snapshot. Visible table surfaces are treated as obstacles; unobserved geometry is not invented.
A single stationary scan does not reveal space behind it, walls or other occluders.
Unknown cells stay blocked, and may prevent a large rover from finding a route.

This is a **2D kinematic Nav2 rehearsal**, with the actual 3D URDF and optionally
real 3D points shown in RViz. It tests map/costmap alignment, footprint clearance,
planner/controller integration and waypoint following. It does not test traction,
suspension, motor response, dynamic obstacles, LIO accuracy while driving, or
physics. Simulated odometry is ideal and the virtual scan comes from the saved map.

## Build once on the laptop

Run the backend inside **ROS Jazzy**, not the host's Lyrical shell. The workspace
must be copied or mounted into that container. With the existing `cyclone_base`:

```bash
docker start cyclone_base
docker exec cyclone_base mkdir -p /root/irc_rover_ws_QBOTIX
docker cp /home/inian/Documents/ChatGPT/ROS2/qbotix-autonomous-navigation/. cyclone_base:/root/irc_rover_ws_QBOTIX
docker exec -it cyclone_base bash
```

Inside it:

```bash
cd /root/irc_rover_ws_QBOTIX
./scripts/build_stationary_test.sh
```

This builds only Livox, patched FAST-LIO, the final description and navigation
Python code. It installs the pinned SDK and Jazzy Nav2/OctoMap packages. GTSAM and
the physical terrain plugin are not needed for this stationary rehearsal. This
lean workspace is not a replacement for the full physical-rover workspace build.
If a saved map is already available, `scripts/build_simulation.sh` builds only the
URDF/Python side and installs Nav2; it does not prepare sensor capture.

Each new backend terminal starts with:

```bash
docker exec -it cyclone_base bash
cd /root/irc_rover_ws_QBOTIX
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

Do not source both ROS distributions in the same terminal. Existing Docker
`--network=host` is needed for the real sensor's configured Ethernet address.
Check it with `docker inspect cyclone_base --format '{{.HostConfig.NetworkMode}}'`.

## Phase A — capture (two terminals)

Capture uses domain **83**, separate from the physical rover's domain 0. Simulation
uses domain **84**. Keep the exports below in their respective terminals.

Stop previous Livox/FAST-LIO/OctoMap processes so there is only one driver. Do not
start the physical rover agent, navigation launch, command gate or operator lease.
Confirm the laptop Ethernet has `192.168.1.50/24` and the sensor at
`192.168.1.108` responds. Existing antenna/AGX addresses must not duplicate this IP.

**Terminal 1 — Jazzy container, stationary capture:**

```bash
cd /root/irc_rover_ws_QBOTIX
mkdir -p /root/qbotix_maps
./scripts/capture_room.sh use_rviz:=false cloud_file:=/root/qbotix_maps/room_cloud.npz
```

Keep the sensor still. No table-height entry is required. Capture looks for a broad horizontal
floor below the sensor. When visible, `/capture/status` reports `floor_detected`
and the planning preview includes visible obstacles relative to that floor.
If the floor is not visible, it reports `sensor_height_slice` and still builds a
2D preview from a band around scanner height. That preview is for virtual Nav2
rehearsal: it cannot certify low obstacles, floor level or physical clearance.
The under-scanner blind region stays unknown. If a guessed platform is selected,
an optional manual floor override remains available in `camera_init`,
for example `ground_z:=-0.75` **only if that is the observed floor value**. There
is no assumed table height or rover-mount transform in this capture launch.
`table_height` is an optional override, not a requirement. Use `table_height:=0.75` only after measuring
75 cm from the floor to the device bottom. The launch accounts for the small
nominal IMU/housing origin offset from the included sensor model. A direct
`ground_z` override takes precedence. Neither method reconstructs unseen floor.

**RViz — use a working graphical ROS session:**

With a graphical Jazzy session, use `use_rviz:=true` in the preceding command.
If your existing RViz is on the laptop host, open a separate host terminal:

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=83
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
rviz2 -d /home/inian/Documents/ChatGPT/ROS2/qbotix-autonomous-navigation/src/irc_rover_navigation/config/stationary_capture.rviz
```

The host viewer uses standard PointCloud2/OccupancyGrid/TF messages; custom Livox
messages and Nav2 actions stay in Jazzy. Same-distro RViz remains preferable. No
new X server access or privileged container setting is required by these scripts.

Let the view accumulate for roughly 30–60 seconds. This is an observation interval,
not a claim that every visible/hidden area has become navigable.

**Terminal 2 — another Jazzy container shell, save both snapshots:**

```bash
cd /root/irc_rover_ws_QBOTIX
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=83
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /capture/status std_msgs/msg/String --no-daemon --once
ros2 service call /capture/save_cloud std_srvs/srv/Trigger '{}'
ros2 run nav2_map_server map_saver_cli -f /root/qbotix_maps/room -t /projected_map
ls -lh /root/qbotix_maps/room*
```

The service refuses to overwrite an existing NPZ. For another capture choose a
new cloud_file and map output basename, or deliberately archive the previous run.
The 3D NPZ is optional; the YAML and image are required for navigation. It records
whether the floor was observed. Without an observed floor, its vertical origin is
sensor-relative; the URDF's floor in RViz is a simulation reference and is not a
measured real floor. `/sim/status` keeps that uncertainty visible. OctoMap provides
a separate 3D surface map; its unfiltered 2D projection is not used by Nav2 here.

After successful save, stop Terminal 1 and close capture RViz. The MID-360 can
remain powered and stationary, but it is no longer the virtual rover's sensor.

## Phase B — virtual navigation (two terminals)

**Terminal 1 — Jazzy container, isolated backend:**

```bash
cd /root/irc_rover_ws_QBOTIX
./scripts/simulate.sh map:=/root/qbotix_maps/room.yaml cloud:=/root/qbotix_maps/room_cloud.npz use_rviz:=false
```

All processes run in domain **84**, namespace `/sim`, with TF on `/sim/tf` and
`/sim/tf_static`. Commands are `/sim/cmd_vel`, never physical `/cmd_vel`. There is
no hardware driver, micro-ROS agent, physical command gate or enable lease here.
This simulator runs at wall-clock speed (`use_sim_time=false`); it does not publish
Gazebo `/clock` or accept an accelerated playback clock.

**Terminal 2 — graphical RViz session:**

For graphical Jazzy, instead use `use_rviz:=true` above. For the existing host viewer:

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=84
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
rviz2 -d /home/inian/Documents/ChatGPT/ROS2/qbotix-autonomous-navigation/src/irc_rover_navigation/config/simulation.rviz \
  --ros-args -r __ns:=/sim -r /tf:=/sim/tf -r /tf_static:=/sim/tf_static
```

The preset uses standard pose-topic tools rather than cross-distro
Nav2 action messages; Nav2's actual action server remains on the Jazzy side.

In RViz:

1. Confirm the fixed frame is **sim/map** and the captured map appears.
2. Use **2D Pose Estimate** to place the rover in a large, known-free region. Drag
   the arrow for its starting heading. This intentionally resets simulated truth;
   it is not AMCL/localization. The full padded footprint must fit; invalid spawns
   are rejected. Default `(0,0)` may be inside the table and is not auto-cleared.
3. Use **2D Goal Pose** to choose a short goal in known free space. Drag the desired
   arrival heading. Watch the plan, local/global costmaps, scan, URDF and wheel motion.
4. Cancel an old goal before resetting the initial pose or choosing another test.
   In a domain-84 Jazzy terminal, cancel all navigation goals with
   `ros2 service call /sim/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'`.
   Wait for cancellation, then reset the pose and give the next goal.

Optional CLI goal, in a third **Jazzy container** terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /root/irc_rover_ws_QBOTIX/install/setup.bash
export ROS_DOMAIN_ID=84
ros2 action send_goal /sim/navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: "sim/map"}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}}' --feedback
```

Replace the example coordinates with an actual free location on your map.
For several waypoints, send NavigateThroughPoses using the **Jazzy** interface or
send goals one at a time after the preceding result; the first test should be one
short goal, then an obstacle detour, then a turn and return.

Diagnostics, in a sourced domain-84 Jazzy terminal:

```bash
ros2 topic echo /sim/status std_msgs/msg/String --no-daemon
ros2 topic hz /sim/odom
ros2 topic hz /sim/scan
ros2 topic info /sim/cmd_vel --verbose --no-daemon
ros2 topic info /cmd_vel --verbose --no-daemon
```

Expected: roughly 50 Hz odometry, 10 Hz virtual scans and no physical `/cmd_vel`
publisher in this launch. If there is no path, inspect unknown space, the full
~1.65 x 1.29 m padded rover envelope, the table and narrow gaps. Do not turn all
unknown cells into free space simply to obtain a successful path.

Ctrl+C in the backend stops the virtual test. No firmware or hardware readiness
flags need changing. A successful RViz rehearsal does not validate the physical
rover's stopping distance or skid-steer behavior.

## Local validation boundary

The description/Python packages build locally under the available Lyrical tools.
Simulation grid/configuration and launch-construction tests are included in
`scripts/verify.sh`. A full live capture and Jazzy Nav2 graphical session have not
been executed in the assistant environment. The actual room has not been captured
yet, so no particular waypoint or route is claimed to be valid.
