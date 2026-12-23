# Hardware acceptance and calibration

No physical motor output is enabled by default. Do these checks with an operator
present and a physical means of disconnecting motor power. The assistant has not
performed these checks on the rover.

## Geometry

The deployment model is
`src/ro4(final)/ro4/rover_final_assembly_urdf/rover_final_assembly_final.urdf`.
The original CAD chassis axes are preserved in `chassis_link`; a fixed 180-degree
root rotation makes `base_link` +X front / +Y left. The sensor-frame origin is
approximately [+0.391, +0.03815, -0.16209] m relative to base_link, with a 30-degree
pitch and the additional internal IMU/LiDAR offset from `hardware.yaml`.

1. Confirm that the physical LiDAR and its axes match this modeled mount. Confirm
   that its optical/sensor frame is actually at the modeled offset, rather than
   assuming the bracket surface is the optical origin.
2. Park the arm at the URDF zero joint configuration; measure the complete vehicle
   envelope. Include cables, antenna mounts, suspension travel and any attachments.
   Increase the footprint geometry/padding if any protrusion lies outside it.
3. Compare points against the model in RViz and verify +X physical forward, +Y left,
   +Z up. Check `camera_init -> base_link` while slowly moving the trolley by hand.
4. Keep the rover still during initialization. The first acceleration average defines
   gravity and gyro bias. Starting while rolling invalidates those assumptions.
5. Set `geometry_confirmed: true` only after the physical checks. The URDF is used
   automatically; this flag records physical agreement, not an instruction to enter
   another guessed transform.

## Firmware contract and drive calibration

The repository does not include the currently flashed ESP32 .ino. Confirm:

- Original ESP32 pin map/directions and arming sequence match the working rover.
- Input is `geometry_msgs/msg/Twist` on `/cmd_vel`, normalized effort, not SI speed.
- Client DDS domain is 0 (the provided run scripts default to 0). Changing only the
  agent environment does not reconfigure the domain requested by the ESP32 client.
- Every stale/disconnected command returns each motor to neutral within 500 ms.
- Zero and nonfinite/invalid input cannot retain a previous motor effort.
- The board accepts only the intended transport/session; agent restart cannot replay
  a previous nonzero effort. Keep DDS durability volatile at the motor input.

Use the already verified manual bench setup to measure low-speed drive response;
stop that publisher completely before starting the new command gate. Do not enable
this profile by declaring unmeasured values calibrated.

For a known normalized straight effort `u`, record stable chassis forward speed
`v` from `/odom` and a measured travel distance/time. Fit
`linear_mps_per_unit = v/u` near the intended low operating speed. For a known turn
input `u_turn`, record chassis yaw rate and a measured angle/time; fit
`angular_rps_per_unit = yaw_rate/u_turn`. Repeat left/right, forward/reverse and
several small efforts. The fitted scale must be positive and the motor/mixer signs
must make positive linear X go forward and positive angular Z turn left.

A scalar model is only an approximation. If left/right, reverse/forward or load
responses differ significantly, keep the profile inhibited and replace the drive
adapter/firmware with measured per-side curves or a feedback speed controller.
Do not expect changing the YAML scale to correct wrong wiring or turn signs.

Set `drive_calibrated` and `firmware_watchdog_confirmed` true only after these checks.
The final gate's normalized cap defaults to 0.15 for manual control and 0.075 for
autonomy (`autonomous_effort_fraction: 0.5`). This cap applies jointly to both
Twist channels; the ESP32 mixer's own saturation and neutral handling must also be
verified. A motor stall at a small command is not a reason to remove stop checks.

## Terrain and occupancy

Inspect `/projected_map`, `/terrain/traversability` and the Nav2 costmaps while
manually moving the trolley. Use an asymmetric obstacle arrangement so a mirrored
or rotated grid is visible. Test low obstacles, a wall, narrow posts and unknown
floor boundaries. Terrain unknown cells must not turn free merely because a beam
clears through them. Verify that real flat floor is classified sufficiently often
for a continuous route; adjust density/thresholds using recorded data, not by
allowing planning through all unknown cells.

The present filters assume nearby ground is approximately consistent with the
estimated base height; they do not certify cliff detection or all rough slopes.
Use controlled obstacles and clear flat terrain for initial autonomy. Set
`terrain_calibrated: true` after validating the thresholds for that test area.

## Acceptance sequence

1. Run the offline tests and complete the target Jazzy build.
2. Replay a stationary bag: finite position/velocity, small drift, stable gravity,
   chronological timestamps and one TF authority for each child.
3. Replay slow straight/turning motion and inspect base-origin velocity/lever arm.
4. Wheels raised: verify neutral, directions, output cap and source exclusivity.
5. Test disarm, stop/reset, dead command source, joystick loss, SSH lease loss,
   unplugged LiDAR, dead estimator and agent/serial restart. The last two require
   checking neutral at the actual motor controller, not only ROS topic values.
6. Ground test in a clear area at the default 0.15 m/s request. Measure actual speed,
   braking distance, straight-line behavior, 90/180/360-degree turns, and goal error.
7. Test one obstacle and a short goal before longer routes. Record bags and motor
   behavior. Never validate with people inside the stopping/turning envelope.

Restart bringup after any profile change; its readiness is deliberately fixed at
startup. `use_sim_time=true` always inhibits physical output.

GPS is a separate acceptance item: survey a geographic reference, establish map
heading/translation and account for antenna lever arm. Do not treat IMU yaw as a
compass, or the first standalone GNSS fix as an automatic map alignment.
