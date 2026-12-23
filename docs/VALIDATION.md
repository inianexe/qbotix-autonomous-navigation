# Validation record — 2026-12-22

This record applies to the edited local checkout, not the operating rover.

- Functional Python tests: 32 cases cover geometry/URDF, mount closure, lever-arm
  velocity, geographic registration, command caps/timeouts/source transitions,
  stop/reset latching, competing publishers, covariance conversion, queued cloud
  TF handling, scan-history coordinates and launch parameter construction.
- ROS Python message/launch checks use the host's **Lyrical** APIs. No DDS nodes,
  physical motor publishers or SSH sessions are created by these tests.
- Two standalone C++ test programs are compiled with `g++ -std=c++17 -Wall -Wextra
  -Werror` and executed: terrain unknown/lethal cost semantics and stationary tilted
  IMU gravity alignment. This does not compile the complete ROS plugin/estimator.
- Navigation Python wheel builds successfully; RViz, hardware profile, estimator YAML
  and unified bringup resources are included.
- Python/XML/URDF/YAML parse checks, shell syntax checks and selected Ruff undefined
  name/import checks pass. The baseline template lint suite is not represented as
  fully passing or as an end-to-end navigation test.
- `colcon list` now identifies Livox as `ros.ament_cmake`, with 11 packages total.
- Upstream Jazzy Nav2/GridMap and ROS2 OctoMap APIs were inspected to check the
  parameter names, GridMap decoder, layer state access and frame transform interfaces.

Blocked: a complete Jazzy build cannot run here because only Lyrical is installed
and the Docker socket is inaccessible. The isolated colcon Python build also
correctly reported unbuilt sibling-package dependencies; it was not a successful
workspace build. The wheel is a packaging check, not a replacement for that build.

Required on target: bootstrap/build, functional verification, stationary and slow
motion bag replay, sensor/motor fault-stop tests, firmware contract verification,
measured drive calibration, then low-speed obstacle and goal tests.

Not performed: physical rover testing, firmware compile/upload, deployment to AGX,
systemd installation or GitHub push. Hardware readiness flags remain false. There
is no claim of perfect navigation, zero slip or saved-map relocalization support.


## Stationary RViz simulation extension — 2026-12-23

Added grid raycasting, swept footprint collision, ideal kinematic odometry, virtual
scans, namespaced Nav2 and table capture. The simulation-only description/Python
build passed locally with Lyrical. This does not validate the live Jazzy sensor
capture or a complete graphical Nav2 session. New tests cover the map geometry,
unknown-space handling, full footprint and turn sweep, namespace isolation, dynamic
floor/sensor-slice projection and height-unobserved snapshot metadata. The existing
physical profile and default readiness flags are not enabled by this extension.

The extended offline suite passes **50 Python cases**, including **18 simulation/
capture cases**, plus the two existing standalone native C++ checks. The installed
launch files and RViz presets were verified after the simulation-only package build.
