# QBOTIX rover integration audit

Baseline: `9edc80fd4a44f71b1b22663d118f98f733b2f947` (main).
Audit date: 2026-12-22. This is a source and configuration audit, not a rover acceptance test.

## Assessment

This repository contains useful mapping and navigation components, but the default
launches do not form a reproducible, calibrated rover autonomy system. A successful
mapping display does not establish valid obstacle clearing, velocity feedback,
collision geometry, GNSS alignment, or a physical motor interface.

The historical test failure cannot be attributed to one cause without its logs.
The defects below are independently visible in the checked-out code. Runtime
dependencies on the original AGX may have concealed some packaging defects.

## Startup and deployment blockers

1. **Livox is not a ROS package in a fresh checkout.**
   `src/livox_ros_driver2/package.xml` is absent; `colcon list --base-paths src`
   identifies it as generic `cmake`, whereas FAST-LIO requires a ROS package with
   generated interfaces. The supplied `build.sh` creates the manifest, but also
   deletes the entire workspace's build/install/devel directories and builds all
   packages. The SDK is another external dependency (`CMakeLists.txt:249`).
   Fix: explicit ROS 2 package preparation, SDK installation and a nondestructive
   documented bootstrap. Do not repeatedly use the upstream driver build script
   as the whole rover workspace build procedure.

2. **The sensor launch does not launch the driver it advertises.**
   `src/irc_rover_navigation/launch/sensors.launch.py` lists Livox in its docstring
   but returns only the IMU relay, FAST-LIO, SAM and OctoMap. Starting this alone
   leaves `/livox/lidar` and `/livox/imu` absent.

3. **The default estimator configuration is tied to another home directory.**
   In the same launch `_RUNTIME_CONFIG_DIR` is
   `/home/rover2027/irc_rover_ws/runtime_config`. A laptop/container/new AGX checkout
   elsewhere will not have that path. `runtime_config` is not installed by the
   navigation package. Install this YAML and resolve it through package share.

4. **Navigation dependencies are substantially undeclared.**
   `src/irc_rover_navigation/package.xml` declares only `rclpy` as a runtime
   dependency. Launches and scripts also require the description package,
   launch/launch_ros, TF, robot/joint state publishers, Nav2, OctoMap,
   pointcloud_to_laserscan, message packages, FAST-LIO/SAM and pyproj.
   FAST-LIO-SAM's manifest also omits its GTSAM dependency. A clean rosdep install
   cannot reproduce an already provisioned development machine.

5. **The default RViz configuration is not installed.**
   `src/irc_rover_navigation/setup.py` installs `config/*.yaml`, but the launch
   defaults to `config/rover_navigation.rviz`. `use_rviz:=true` refers to an absent
   installed file. URDF mesh absolute paths are separately rewritten in the main
   navigation launch, so those paths alone are not a blocker for that launch.

6. **Network addresses are hardcoded with no host validation.**
   `src/livox_ros_driver2/config/MID360_config.json` requires host
   `192.168.1.50` and sensor `192.168.1.108`. The host must actually own that address;
   Docker needs the intended network access. A missing address or another process
   owning the UDP ports can explain SDK bind failures. Source alone cannot tell
   which occurred during the failed test. Laptop and AGX must not both claim .50
   on the same segment.

## Localization and control defects

7. **The controller's odometry topic is not configured.**
   `nav2_params_rover.yaml:38` configures controller_server without `odom_topic`,
   although other consumers use `/Odometry`. The usual Nav2 default is `odom`;
   the repository supplies no matching publisher. MPPI consequently lacks the
   intended measured velocity input.

8. **FAST-LIO's odometry has no velocity estimate.**
   `src/fast_lio/src/laserMapping.cpp:628-645` fills pose and frame IDs but never
   fills `odomAftMapped.twist`. Merely pointing the controller at `/Odometry` does
   not solve feedback. It also publishes before updating pose covariance, making
   covariance one publication late. Publish validated velocity in the message's
   child frame, including the sensor-to-base lever arm, and covariance before
   publication. Do not feed world-frame velocity into body-frame twist fields.

9. **The sensor is incorrectly assumed to be at chassis center.**
   `navigation.launch.py:137-161` hardcodes identity `robot -> base_link` while SAM's
   `robot` is the estimated IMU body pose. A front-mounted MID-360 needs measured
   translation and orientation. Otherwise the footprint is centered on the sensor,
   and turning produces incorrect chassis position and collision checking.
   The internal IMU/LiDAR extrinsics are not this mounting transform.

10. **Global corrections are used as the local motion frame.**
    Local costmap, recovery behaviors and collision monitor all use `map` as their
    odometric frame. SAM publishes separate `map -> robot` and `map -> camera_init`
    branches; FAST-LIO publishes `camera_init -> body`. This is not inherently a
    TF cycle, but bypasses a canonical continuous base odometry chain. When loop
    closure is enabled, corrected map pose can jump during local control.
    Use one authoritative `map -> odom -> base_link -> sensor` chain (names may
    retain camera_init/body with explicit adapters); keep local control continuous.

11. **SAM stamps transforms with processing time, not measurement time.**
    `fast_lio_sam.cpp:103-122` uses `node_->now()` for both transforms; FAST-LIO
    clouds/odometry carry scan timestamps. Backlog introduces geometric/time
    inconsistency. Pose/path helper `utilities.hpp:59-72` leaves stamps at zero.

12. **No calibrated physical drive contract is provided.**
    The checkout has no ESP32 firmware, micro-ROS agent bringup, command arbiter,
    or SI-to-drive calibration layer. Nav2 commands are m/s and rad/s; the earlier
    rover firmware interprets Twist values as normalized motor effort. If that is
    still the installed firmware, numerical limits of 0.5 and 1.0 are NOT proof
    of 0.5 m/s and 1 rad/s. This needs the actual installed sketch and measured
    skid-steer response. Without encoders, LIO feedback can help but cannot make
    an uncalibrated open-loop drive precise under every load and surface.

13. **The claimed motor disconnection is only a comment.**
    `navigation.launch.py` and the Nav2 YAML say motor disconnected, but do not
    enforce disconnection. collision_monitor is configured to output `/cmd_vel`,
    which is the existing ESP32 subscription. Stock current Jazzy bringup includes
    the collision monitor, so it would be wrong to claim this monitor is absent.
    An explicit manual/autonomous selector, stale-state stop and final output gate
    are needed. Two independent `/cmd_vel` publishers must not compete.

## Mapping, collision geometry and obstacle defects

14. **The global costmap does not consume the generated occupancy map.**
    `nav2_params_rover.yaml:187-221` enables only obstacle and inflation layers.
    There is no static layer subscribing to `/projected_map`, despite the header's
    architecture claim. It maintains a fixed 50 x 50 m map centered at startup and
    the planner permits unknown space. Seeing the OctoMap in RViz does not mean
    Nav2 plans through it. Add a deliberately configured map layer and map QoS,
    with a chosen live-mapping or saved-map/localization workflow.

15. **OctoMap receives a world-coordinate cloud with the wrong ray origin.**
    `sensors.launch.py` feeds `/cloud_registered` (header `camera_init`) to OctoMap.
    Its frame origin is the odometry origin, not the current scanner origin.
    Standard OctoMap insertion derives the ray origin from the input frame, so
    clearing/max-range checks become wrong as the rover moves. Supply the cloud
    in the moving sensor/body frame with correct measurement-time TF and measured
    sensor offset. Simply relabeling a world cloud is not a fix. A corrected global
    map must also rebuild/reintegrate history when loop poses change.

16. **OctoMap ground filtering and clock integration are incomplete.**
    `filter_ground` is true without specifying `base_frame_id`, although this
    description uses `base_link`. Check the deployed OctoMap default and provide
    the explicit valid base frame. `use_sim_time` is hardcoded false, ignoring
    the launch argument and breaking consistent bag replay. Height cutoffs are
    fixed guesses rather than measured mounting/terrain values.

17. **The configured footprint demonstrably excludes wheel volume.**
    Both Nav2 costmaps use x=[-0.45,0.60], y=[-0.55,0.55]. Forward kinematics of
    the selected final URDF at zero joint positions, including wheel collision
    cylinders, gives wheel bounds approximately:
    x=[-0.64634,0.65800], y=[-0.60545,0.52715] metres.
    Thus the negative-x wheel edge is outside by about 19.6 cm, the positive-x
    edge by 5.8 cm and one side by 5.5 cm. This is only a lower bound: chassis,
    arm configuration, attachments and suspension travel still need inclusion.
    Inflation is not a substitute for a correct footprint and mounting transform.

18. **Obstacle filters hide relevant nearby/low obstacles.**
    `navigation.launch.py:180-191` projects into base_link, rejects all returns
    within 0.85 m and below +0.10 m relative to base. The costmap repeats the
    0.85 m cutoff. Base_link is near chassis height, not ground level, so this
    rejects many wheel-height hazards. A circular cutoff also discards free-side
    obstacles outside the actual body. Replace with measured body self-filtering,
    ground-relative segmentation and an explicit near-field coverage policy.

19. **The optional terrain pipeline is not integrated into default navigation.**
    Its nodes/plugin are absent from the main navigation launch and default
    costmap plugin lists. Separate test costmaps do not automatically influence
    MPPI or the global planner.

20. **Terrain processing regions are fixed at the starting world origin.**
    `irc_rover_terrain/config/terrain_preprocessor.yaml` uses `/cloud_registered`
    with x/y +/-10 m ROI. `terrain_preprocessor.cpp` filters raw x/y without
    transforming or centering on the moving rover. `obstacle_filter.cpp:82-91`
    likewise computes range from the world origin and applies absolute height.
    Outputs degrade/disappear after moving out of the startup region. Use a
    gravity-aligned local frame and timestamped robot-relative ROI.

21. **The terrain costmap plugin decodes GridMap incorrectly.**
    `terrain_costmap_layer.cpp:168-236` treats serialized data as row-major
    `gy*cols+gx` with a lower-left origin, ignoring GridMap's matrix layout,
    index direction, circular start indices and frame transform. It can place
    hazards in the wrong cells. Use GridMapRosConverter plus getIndex/at and a
    validated transform into the costmap's frame. It also indexes `data` from
    `layers` without checking those vector lengths match.

22. **Terrain costs cannot replace unknown cells.**
    `terrain_costmap_layer.cpp:283-293` writes only if `cost > old_cost`.
    NO_INFORMATION is 255, greater than lethal 254, so lethal terrain never
    replaces unknown space in its test configurations. The plugin does not
    implement the intended unknown policy; `unknown_cost` is read but unused.

23. **Terrain freshness/enable state is disconnected from Nav2.**
    Its header redeclares private `current_` and `enabled_`, shadowing the Nav2
    Layer members consulted by isCurrent/isEnabled. Setting these private flags
    does not inform Nav2. It has no message-age validation or historical bounds
    union to invalidate old cells when its region changes. Fix the base-class
    state, timeout policy, update bounds and merge behavior together.

## GNSS, tuning and operational deficiencies

24. **GNSS goals assume an unestablished geographic alignment.**
    `gnss_waypoint_navigator.py:156-193` subtracts the first fix's UTM coordinates
    and labels the result `map`, assuming map X east/Y north and coincident origins.
    FAST-LIO does not obtain absolute yaw from stationary six-axis IMU data.
    GNSS startup can also occur after the rover moved from the LIO origin.
    Establish a surveyed/estimated geographic-to-map transform, heading and antenna
    lever arm before enabling this path. Declared satellite/tolerance parameters
    are unused; fix age and covariance are not checked.

25. **GNSS goal replacement can block and does not mean free heading.**
    `_send_gnss_goal` synchronously calls `cancel_goal()` inside a callback, risking
    single-executor deadlock. Use asynchronous cancellation and sequence ownership
    so an old result cannot clear the new active handle. Orientation w=1 requests
    yaw zero with the configured SimpleGoalChecker; the comment claiming no
    heading constraint is false.

26. **Precision and speed settings do not meet the requested behavior.**
    Goal tolerances are 0.5 m and 0.5 rad (~29 degrees); progress timeout is
    300 seconds. Controller max forward 0.5 m/s, turn 1 rad/s, acceleration
    1.5 m/s^2 and 2 rad/s^2 are unvalidated. Smoother is OPEN_LOOP. There is no
    distinct autonomous speed profile or measured braking-distance policy.
    Start with restrained limits after calibrating units, then tune from logs;
    arbitrarily tightening tolerances can cause oscillation rather than precision.

27. **Long runs and deployments lack bounded resource/restart policies.**
    Runtime FAST-LIO config enables saving all frames to one PCD (`interval:-1`),
    with no stated memory bound. It uses 0.5 m map/surface filtering and point
    filter 3, which can erase navigation detail. SAM loop closure is explicitly
    disabled, so returning to a place does not currently correct drift by loops.
    No pinned dependency/container setup, AGX service units, SSH runbook, process
    supervision or end-to-end functional tests are supplied. ARM FAST-LIO uses a
    different compile-time parallelism path; actual AGX throughput must be tested.

## What was checked

- Cloned the real repository and inspected active launches/configuration, estimator
  publishing, URDF, GNSS client and terrain processing/plugin code.
- `colcon list --base-paths src`: 11 packages detected; Livox is generic cmake.
- Parsed 35 Python files, 22 YAML files, 13 XML files and 11 URDF files without
  syntax/parse failures. Passing these checks does not validate ROS semantics.
- Calculated the selected URDF's wheel envelope using full zero-state forward
  kinematics and collision-cylinder extents, rather than its comments.
- Checked upstream Jazzy Nav2 bringup and Layer API for monitor launch/state rules.
- Did not run a full Jazzy C++ build: this host exposes Lyrical, not the target
  Jazzy environment. No hardware, bag from the failed run, firmware or target
  installed dependency versions were available for end-to-end validation.
- Runtime source was left unchanged during this audit phase. No push, upload,
  motor command or change to the operating rover was made.

## Repair and acceptance order

1. Reproducible Jazzy bootstrap/package installation; explicit sensor driver and
   configuration paths, network/port checks and ROS clock/domain checks.
2. One measured frame chain and sensor extrinsics; valid base-frame odometry twist
   and measurement timestamps. Bag replay before motor connection.
3. Correct sensor-origin occupancy insertion, ground/near-field filtering, full
   measured footprint and map ingestion. Synthetic asymmetric terrain grids must
   test orientation, circular indices, unknown/lethal merges and stale data.
4. Calibrated low-speed drive adapter plus exclusive command selection and stale
   sensor/odometry/command stops. Verify agent domain, message type and QoS.
5. Wheels raised: neutral, directions, source selection and stop tests; then short
   measured straight/turn tests in a clear area, followed by obstacle tests.
6. Only then add geographic alignment, enable/tune loop closure, saved-map
   relocalization, AGX supervision and SSH operation. Verify disconnect/reconnect,
   reboot and estimator failure stop behavior before unattended goal execution.

This sequence can make the stack testable and substantially more reliable. Source
inspection cannot certify perfect autonomous behavior or zero skid-steer drift.
