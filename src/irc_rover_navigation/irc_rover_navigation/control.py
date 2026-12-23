"""Deterministic, ROS-independent final drive policy."""

import math


class DrivePolicy:
    def __init__(
        self,
        *,
        ready=False,
        linear_scale=1.0,
        angular_scale=1.0,
        effort_limit=0.15,
        auto_effort_fraction=0.5,
        auto_limits=(0.15, 0.30),
        manual_limits=(0.30, 0.50),
    ):
        values = (
            linear_scale,
            angular_scale,
            effort_limit,
            auto_effort_fraction,
            *auto_limits,
            *manual_limits,
        )
        if (
            not all(math.isfinite(v) and v > 0 for v in values)
            or effort_limit > 1
            or auto_effort_fraction > 1
        ):
            raise ValueError(
                "Drive scales/limits must be finite and positive; effort <= 1"
            )
        self.ready = ready
        self.linear_scale = linear_scale
        self.angular_scale = angular_scale
        self.effort_limit = effort_limit
        self.auto_effort_fraction = auto_effort_fraction
        self.limits = {"autonomous": auto_limits, "manual": manual_limits}
        self.mode = "disarmed"
        self.enabled_at = -math.inf
        self.fresh = {}
        self.commands = {}
        self.last = (0.0, 0.0)
        self.last_time = None

    def set_mode(self, mode):
        if mode not in ("disarmed", "manual", "autonomous"):
            mode = "disarmed"
        if self.mode != mode:
            self.mode = mode
            self.enabled_at = -math.inf
            self.commands.clear()
            self.last = (0.0, 0.0)

    def enable(self, value, now):
        self.enabled_at = now if value else -math.inf
        if not value:
            self.set_mode("disarmed")
            self.commands.clear()

    def command(self, source, v, w, now):
        if not all(math.isfinite(x) for x in (v, w)):
            self.commands.pop(source, None)
            return
        self.commands[source] = (v, w, now)

    def output(self, now):
        reason = "ready"
        if not self.ready:
            reason = "hardware profile unverified"
        elif self.mode == "disarmed":
            reason = "disarmed"
        elif now - self.enabled_at > 0.5:
            reason = "enable heartbeat expired"
        elif any(
            now - self.fresh.get(k, -math.inf) > timeout
            for k, timeout in [("odom", 0.4), ("cloud", 0.4), ("imu", 0.15)]
        ):
            reason = "sensor/odometry timeout"
        elif self.mode not in self.commands or now - self.commands[self.mode][2] > 0.25:
            reason = "command timeout"
        if reason != "ready":
            self.last = (0.0, 0.0)
            self.last_time = now
            return 0.0, 0.0, reason
        v, w, _ = self.commands[self.mode]
        vl, wl = self.limits[self.mode]
        # Joint scaling preserves curvature when either requested component saturates.
        factor = max(1.0, abs(v) / vl, abs(w) / wl)
        target = (v / factor, w / factor)
        dt = min(
            0.1, max(0.0, now - (self.last_time if self.last_time is not None else now))
        )
        limited = []
        for old, new, accel in zip(self.last, target, (0.15, 0.4)):
            # Collision monitoring is upstream: never slew above a newly reduced
            # safe velocity. A reversal passes through a complete neutral tick.
            if old * new < 0:
                limited.append(0.0)
            elif abs(new) <= abs(old):
                limited.append(new)
            else:
                limited.append(max(old - accel * dt, min(old + accel * dt, new)))
        self.last = tuple(limited)
        self.last_time = now
        v, w = limited[0] / self.linear_scale, limited[1] / self.angular_scale
        cap = self.effort_limit * (
            self.auto_effort_fraction if self.mode == "autonomous" else 1.0
        )
        factor = max(1.0, abs(v) / cap, abs(w) / cap)
        return v / factor, w / factor, reason
