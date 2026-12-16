"""Command-driven, accelerated 3-DOF motion for isolated ROS1 trial simulation.

The gains describe a visual demonstration, not a calibrated hull or propulsor.
ENU positions use metres; body velocities use m/s; yaw and yaw rate use SI.
"""

import math


def _limit(value, limit):
    return max(-limit, min(limit, value))


def _propulsor(throttle, angle):
    """Return surge, portward sway and turning components in throttle units."""
    # Keep ±90° transverse thrust exactly perpendicular for the braking test.
    radians = math.radians(angle)
    forward = 0.0 if abs(angle) == 90 else math.cos(radians)
    lateral = -throttle * math.sin(radians)
    # As in animation/model.js, pure lateral commands produce no steering moment.
    return throttle * forward, lateral, -lateral * abs(forward)


class VesselDynamics:
    """A pair of rate-limited azimuth drives and an inertial planar hull."""

    THROTTLE_RATE = 100.0  # percentage points/s
    AZIMUTH_RATE = 1000.0  # deg/s
    SURGE_TAU = 0.25
    BRAKING_TAU = 1.20
    SWAY_TAU = 0.60
    YAW_TAU = 0.35

    def __init__(self):
        self.x = self.y = self.yaw = self.u = self.v = self.r = 0.0
        self.feedback = [0.0] * 4

    def step(self, command, dt):
        """Advance by dt seconds with [port %, port deg, starboard %, starboard deg]."""
        if dt == 0:
            return
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("Invalid simulation time step")
        if len(command) != 4 or not all(0 <= command[i] <= 100 and abs(command[i + 1]) <= 180
                                        for i in (0, 2)):
            raise ValueError("Invalid azimuth drive command")
        feedback = []
        for i in (0, 2):
            throttle = self.feedback[i] + _limit(command[i] - self.feedback[i], self.THROTTLE_RATE * dt)
            old = self.feedback[i + 1]
            target = command[i + 1]
            delta = math.remainder(target - old, 360.0)
            # Track the shortest path but preserve the exact signed endpoint:
            # the trial controller compares +180 and -180 numerically.
            if abs(delta) <= self.AZIMUTH_RATE * dt:
                angle = target
            else:
                angle = math.remainder(old + math.copysign(self.AZIMUTH_RATE * dt, delta), 360.0)
            feedback.extend((throttle, angle))
        self.feedback = feedback

        px, py, pm = _propulsor(*self.feedback[:2])
        sx, sy, sm = _propulsor(*self.feedback[2:])
        target_u = 0.034 * (px + sx)
        target_v = 0.011 * (py + sy)
        target_r = math.radians(_limit(0.32 * (pm + sm) + 0.24 * (sx - px), 14.0))

        # Give opposing thrust a longer transient to cancel forward or astern
        # momentum. No stage or target speed is used to force a zero crossing.
        tau = self.BRAKING_TAU if target_u * self.u < 0 else self.SURGE_TAU
        self.u += (target_u - self.u) * -math.expm1(-dt / tau)
        self.v += (target_v - self.v) * -math.expm1(-dt / self.SWAY_TAU)
        self.r += (target_r - self.r) * -math.expm1(-dt / self.YAW_TAU)
        heading = self.yaw + self.r * dt / 2
        self.x += (self.u * math.cos(heading) - self.v * math.sin(heading)) * dt
        self.y += (self.u * math.sin(heading) + self.v * math.cos(heading)) * dt
        self.yaw += self.r * dt
