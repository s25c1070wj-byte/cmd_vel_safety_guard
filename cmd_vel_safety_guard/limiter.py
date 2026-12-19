# Copyright 2026 Dewa Hansana
# SPDX-FileCopyrightText: 2026 Dewa Hansana
# SPDX-License-Identifier: BSD-3-Clause
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SafetyLimits:
    """Safety thresholds for linear/angular velocity, acceleration, and timeout."""

    max_linear_vel: float = 0.5
    max_angular_vel: float = 1.5
    max_linear_accel: float = 1.0
    max_angular_accel: float = 3.0
    timeout_sec: float = 0.5

    def validate(self) -> None:
        """Raise ValueError if any limit parameter is non-positive or non-finite."""
        for field_name in (
            'max_linear_vel',
            'max_angular_vel',
            'max_linear_accel',
            'max_angular_accel',
            'timeout_sec',
        ):
            val = getattr(self, field_name)
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f'{field_name} must be finite and > 0, got {val}')


@dataclass(frozen=True)
class GuardOutput:
    """Computed safe velocity command and diagnostic state for one control tick."""

    linear_x: float
    angular_z: float
    state: str
    level: int  # 0=OK, 1=WARN, 2=ERROR
    clamped: bool
    clamp_count: int
    invalid_count: int
    timeout_count: int
    since_last_cmd: float


def _clamp(value: float, limit: float) -> tuple[float, bool]:
    if value > limit:
        return limit, True
    if value < -limit:
        return -limit, True
    return value, False


def _ramp(current: float, target: float, max_delta: float) -> float:
    diff = target - current
    if diff > max_delta:
        return current + max_delta
    if diff < -max_delta:
        return current - max_delta
    return target


class VelocitySafetyLimiter:
    """Stateful velocity clamp, trapezoidal ramp limiter, watchdog, and e-stop latch."""

    LEVEL_OK = 0
    LEVEL_WARN = 1
    LEVEL_ERROR = 2

    def __init__(self, limits: SafetyLimits) -> None:
        limits.validate()
        self.limits = limits
        self._target_lin = 0.0
        self._target_ang = 0.0
        self._current_lin = 0.0
        self._current_ang = 0.0
        self._last_cmd_time: float | None = None
        self._last_was_clamped = False
        self._last_was_invalid = False
        self._in_timeout = False
        self._estop_latched = False
        self._clamp_count = 0
        self._invalid_count = 0
        self._timeout_count = 0

    @property
    def estop_latched(self) -> bool:
        """Return True when emergency stop is currently latched."""
        return self._estop_latched

    def trigger_estop(self) -> None:
        """Latch emergency stop and immediately zero target and current velocities."""
        self._estop_latched = True
        self._target_lin = 0.0
        self._target_ang = 0.0
        self._current_lin = 0.0
        self._current_ang = 0.0

    def reset_estop(self) -> bool:
        """Clear emergency stop latch; return True if a latch was cleared."""
        if not self._estop_latched:
            return False
        self._estop_latched = False
        self._target_lin = 0.0
        self._target_ang = 0.0
        self._current_lin = 0.0
        self._current_ang = 0.0
        self._last_was_invalid = False
        return True

    def update_command(self, linear_x: float, angular_z: float, now_sec: float) -> bool:
        """Ingest a raw velocity command; return False if non-finite (NaN/Inf)."""
        self._last_cmd_time = now_sec
        self._in_timeout = False

        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            self._invalid_count += 1
            self._last_was_invalid = True
            self._last_was_clamped = False
            self._target_lin = 0.0
            self._target_ang = 0.0
            self._current_lin = 0.0
            self._current_ang = 0.0
            return False

        self._last_was_invalid = False
        clamped_lin, lin_hit = _clamp(linear_x, self.limits.max_linear_vel)
        clamped_ang, ang_hit = _clamp(angular_z, self.limits.max_angular_vel)
        self._last_was_clamped = lin_hit or ang_hit
        if self._last_was_clamped:
            self._clamp_count += 1

        if not self._estop_latched:
            self._target_lin = clamped_lin
            self._target_ang = clamped_ang
        return True

    def step(self, now_sec: float, dt_sec: float) -> GuardOutput:
        """Advance one control tick and compute safe output velocity and diagnostics."""
        if dt_sec < 0.0:
            dt_sec = 0.0

        if self._last_cmd_time is None:
            since_last = float('inf')
        else:
            since_last = max(0.0, now_sec - self._last_cmd_time)

        if self._estop_latched:
            self._current_lin = 0.0
            self._current_ang = 0.0
            return self._make_output('ESTOP_ACTIVE', self.LEVEL_ERROR, False, since_last)

        if self._last_was_invalid:
            self._current_lin = 0.0
            self._current_ang = 0.0
            return self._make_output('INVALID_CMD_NAN', self.LEVEL_ERROR, False, since_last)

        if self._last_cmd_time is None:
            self._current_lin = 0.0
            self._current_ang = 0.0
            return self._make_output('IDLE_NO_CMD', self.LEVEL_OK, False, since_last)

        if since_last > self.limits.timeout_sec:
            if not self._in_timeout:
                self._timeout_count += 1
                self._in_timeout = True
            self._target_lin = 0.0
            self._target_ang = 0.0
            self._current_lin = _ramp(
                self._current_lin, 0.0, self.limits.max_linear_accel * dt_sec
            )
            self._current_ang = _ramp(
                self._current_ang, 0.0, self.limits.max_angular_accel * dt_sec
            )
            return self._make_output('TIMEOUT_STOP', self.LEVEL_WARN, False, since_last)

        self._current_lin = _ramp(
            self._current_lin, self._target_lin, self.limits.max_linear_accel * dt_sec
        )
        self._current_ang = _ramp(
            self._current_ang, self._target_ang, self.limits.max_angular_accel * dt_sec
        )

        if self._last_was_clamped:
            return self._make_output('VELOCITY_CLAMPED', self.LEVEL_WARN, True, since_last)

        return self._make_output('OK', self.LEVEL_OK, False, since_last)

    def _make_output(
        self, state: str, level: int, clamped: bool, since_last: float
    ) -> GuardOutput:
        return GuardOutput(
            linear_x=self._current_lin,
            angular_z=self._current_ang,
            state=state,
            level=level,
            clamped=clamped,
            clamp_count=self._clamp_count,
            invalid_count=self._invalid_count,
            timeout_count=self._timeout_count,
            since_last_cmd=since_last,
        )
