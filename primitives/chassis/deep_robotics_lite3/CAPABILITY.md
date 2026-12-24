# Lite3 motion and telemetry

Use navigation for goal-directed movement and obstacle avoidance. Verify the actual standing posture before requesting motion.

| Contract under `robonix/primitive/` | Transport | Behavior                                                         |
| ----------------------------------- | --------- | ---------------------------------------------------------------- |
| `chassis/move`                      | gRPC      | Execute one bounded movement. The response status contains JSON. |
| `chassis/twist_in`                  | ROS 2     | Accept continuous geometry_msgs/Twist commands.                  |
| `chassis/odom`                      | ROS 2     | Expose nav_msgs/Odometry feedback.                               |
| `quadruped/posture`                 | gRPC      | Request a named posture through SetPosture.                      |
| `health/state`                      | gRPC      | Return the current hardware snapshot.                            |
| `health/stream`                     | gRPC      | Stream a snapshot every 0.5 seconds.                             |

The framework registers `robonix/lifecycle/driver`. Motion requires an active provider.

## Movement

The first nonzero field in the following order selects the mode.

1. `forward_m` specifies signed distance in meters. Duration is absolute distance divided by speed. Completion means the timer elapsed. Use odometry to verify distance traveled. Small commands can produce negligible displacement in simulation.
2. `rotate_deg` specifies signed relative yaw in degrees. Rotation accumulates odometry across the ±180 degree boundary and stops at the configured tolerance or reports a timeout.
3. Otherwise `linear_x`, `linear_y` in m/s and `angular_z` in rad/s specify planar velocity for `duration_sec`. Zero duration selects the default. Negative durations and non-finite values are rejected.

Positive x is forward, positive y is left and positive yaw is counterclockwise. Only planar axes reach the motion host. Deployment defaults are `LITE3_QUADRUPED_SPEED_MPS=0.2`, `LITE3_QUADRUPED_ANG_SPEED_RPS=0.6`, `LITE3_QUADRUPED_CMD_DURATION_SEC=1.0` and `LITE3_ROTATE_TOLERANCE_DEG=3.0`. Enforce hardware limits separately in the controller.

A conflicting move returns JSON with `status: "error"`. A conflicting posture request returns `success: false`. Cancelling a move RPC interrupts that move. On hardware, a fresh continuous command takes precedence over a new bounded move. During a bounded move the driver discards incoming continuous commands. A zero velocity or the `cmd_timeout_s` expiry releases continuous control. The hardware watchdog checks every 50 ms. Bounded moves require odometry received within one second. On simulation, avoid competing publishers because the external bridge consumes the velocity topic directly.

## Posture

Hardware `stand` and `sit` share a toggle. The provider reads basic state, gait and motion from the motion host. It recognizes lying down at (1, 0, 0) and stationary standing at (6, gait, 0) for gaits 0, 2, 4, 5, 6 and 13. It requires two consecutive matching posture samples within 250 ms. Repeating an achieved request succeeds without sending the toggle. Busy, transitional or stale feedback prevents dispatch.

On initial (0, 0, 0) feedback, `stand` can wait up to one second for a stable posture. Unknown states block dispatch by default. If `initial_stand_basic_state` is explicitly set to 98 or 0, only `stand` can send a single toggle from two fresh reports matching that exact basic state with gait and motion both zero. The legacy zero-state flag does not authorize 98. State 98 is not treated as lying down. All reports since backend creation must match, with no feedback gap over 250 ms, no reported error, no completed zeroing flag and an absent or zero policy. This exception never authorizes velocity or `sit`. It expires on a different state, a feedback gap or dispatch.

The motion host handles any automatic zeroing. During confirmation, zeroing (17) and intermediate sitting (1) do not cause another toggle. Only stable standing completes `stand`.

For a change, the provider sends one toggle and waits up to eight seconds for the target posture. Loss of feedback or timeout returns failure. Further toggles and nonzero velocity remain blocked until the provider observes the target or starts a new activation. Check the robot before reactivation. Hardware `zero` (joint zeroing), `init` (navigation mode) and `remote` (manual mode) acknowledge dispatch only.

Nonzero velocity requires hardware feedback no older than 250 ms and a supported motion state. Normal force control permits the standing gaits above at rest or stepping. AI mode requires active motion and a reported basic or high-speed policy (0 or 20). The 212-byte layout cannot identify AI policies. Zero velocity remains available.

In simulation, `stand` calls `/lite3_sim/stand`, `sit` and `lie_down` call `/lite3_sim/lie_down`, and `init`, `zero` and `reset` call `/lite3_sim/reset`. Simulation `emergency_stop` interrupts a bounded move and calls `/lite3_sim/emergency_stop`.

## Health

Soma receives base availability, battery percentage and reported fault state. Feedback older than five seconds marks the base offline. Firmware may leave charging and error fields unset. Simulation does not fabricate battery measurements.
