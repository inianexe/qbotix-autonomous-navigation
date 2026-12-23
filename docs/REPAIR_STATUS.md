# Repair status

Baseline defects are recorded in AUDIT.md. That file describes the original commit,
not the corrected checkout. This implementation is local and has not been deployed
or flashed on the rover.

| Baseline finding | Implementation / remaining acceptance |
|---|---|
| 1 Livox not discovered as ROS package | Added ROS2 manifest and CMake defaults; normal colcon discovery checked. SDK2 bootstrap added. |
| 2 Sensor launch omitted driver | Complete sensor launch now starts the Livox driver. |
| 3 Hardcoded home path | Installed package-share configuration with explicit hardware/driver overrides. |
| 4 Missing dependencies | Runtime dependencies declared; GTSAM and direct TF dependency added. Target rosdep/build still required. |
| 5 Missing RViz installation | RViz/JSON/YAML installed; wheel contents checked separately. |
| 6 Address/port assumptions | Configurable driver JSON and network/UDP preflight. Physical network/power not tested. |
| 7 Controller missing odometry topic | Controller and consumers now use chassis-origin `/odom`. |
| 8 Zero velocity/covariance ordering | FAST-LIO publishes body velocity, angular rate and correctly ordered pose covariance before publication; chassis adapter handles lever arm. Target C++/bag validation pending. |
| 9 Missing sensor/chassis extrinsic | Derived from final URDF mount and internal IMU/LiDAR calibration; physical agreement still requires confirmation. |
| 10 Frame/control discontinuity | One chain: map -> camera_init -> body -> base_link -> modeled sensors. Local control uses camera_init. Operational loop closure remains disabled. |
| 11 Processing-time TF | SAM transform/current cloud/path stamps use measurement timestamps; duplicate/backward odometry rejected. |
| 12 Motor unit mismatch | Final SI-to-normalized gate with calibration profile; actual .ino and measured calibration are unavailable. Output inhibited by default. |
| 13 Comment-only safety | Exclusive intended output publisher, protected manual/auto paths, sensor/command/lease timeouts, duplicate-publisher detection and latched stop. Not a physical emergency stop. |
| 14 Map never consumed | Global static layer consumes dynamic `/projected_map`; unknown planning disabled. |
| 15 Incorrect ray origin | Full/self-filtered clouds transformed into actual `livox_frame` for insertion and live obstacle processing. No relabeling of world coordinates. |
| 16 Ground frame/clock | Correct ROS2 `filter_ground_plane` / `point_cloud_*` parameter names, explicit gravity-aligned terrain base frame, propagated simulation clock, height filters relative to terrain. Projection height is not clipped to initial sensor altitude. |
| 17 Undersized footprint | Complete zero-state URDF collision envelope + configurable padding drives costmaps and collision polygons. Arm must remain parked; physical envelope pending. |
| 18 Circular blind zone | Removed 0.85 m circular cutoff; per-collision-volume self-filter. Low obstacle/terrain thresholds still require data validation. |
| 19 Detached terrain stack | Default pipeline and Nav2 terrain plugin connected. |
| 20 World-origin terrain ROI | Moving gravity-aligned terrain frame; standalone obstacle-filter config also consumes this local cloud. |
| 21 Grid layout/TF decoding | Native GridMap conversion/indexing and timestamped transform; malformed layer vectors rejected. Full ROS plugin compilation pending. |
| 22 Unknown/lethal merge | Explicit unknown handling, lethal preservation and unknown-ground policy. Native C++ cost tests passed. |
| 23 Shadowed freshness state | Uses Layer's protected state, message-age checks and old/new update bounds. |
| 24 GNSS alignment/quality | Explicit geographic reference, covariance/age/distance checks. Survey/heading/antenna registration required. |
| 25 Goal replacement/heading | Async cancellation with sequence ownership; goal yaw is an explicit constraint. |
| 26 Unvalidated fast/loose settings | Autonomous 0.15 m/s / 0.30 rad/s, lower accelerations, 0.15 m/rad tolerances and 15 s progress timeout. Physical tracking/braking tests pending. |
| 27 Resources/operation | Bounded FAST-LIO display path, no unbounded PCD accumulation, SAM session keyframe cap, SSH input lease and disarmed service templates. Rebuilt historical occupancy after loop closure and saved-map relocalization are not implemented. |

Additional fixes found during implementation:

- Terrain uses a bounded 1.5-second scan window in world coordinates to improve
  sparse ground coverage without treating earlier moving-local-frame coordinates as current.

- Reframed the selected URDF's reversed CAD axes to ROS forward/left convention.
- Added optional gravity-aligned FAST-LIO initialization for the pitched sensor;
  native numerical tests cover the tilted stationary case and invalid acceleration.
- SAM callback serialization removes unprotected cross-callback accesses.
- SAM empty-map saving no longer dereferences keyframe zero; explicit exports refuse
  to overwrite a directory. Automatic save-on-destruction was removed.
- Angular displacement now creates SAM keyframes during turns in place.
- IMU covariance conversion scales variance by the square of the unit conversion;
  missing-value covariance sentinel is preserved.
- Missing slope gradient directions remain unknown rather than being assumed flat.

## Verification boundary

The local environment exposes ROS Lyrical, Python 3.14 and no usable Docker socket.
Message and launch-construction tests use that installed Python ROS API, without
starting DDS nodes. They are useful but do not replace Jazzy compatibility checks.
The attempted dependency-aware colcon Python-only build correctly required the
unbuilt sibling ROS packages. A packaging wheel check is used instead; a full
workspace build must be performed on the Jazzy target.

No motor command was sent to the actual rover. At validation time no SSH deployment, firmware upload,
service installation or GitHub push had been performed. Calibration flags remain false.

Local verification results (2026-12-22): functional Python tests, native C++ gravity
and terrain-merge tests, launch parameter construction, manifest/config parsing,
normal ROS package discovery and navigation wheel resource checks passed. Detailed
counts and scope are in `docs/VALIDATION.md`; a full Jazzy C++ build remains pending.
