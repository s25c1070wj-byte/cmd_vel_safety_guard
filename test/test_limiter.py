# Copyright 2026 Dewa Hansana
# SPDX-FileCopyrightText: 2026 Dewa Hansana
# SPDX-License-Identifier: BSD-3-Clause
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

import math

from cmd_vel_safety_guard.limiter import SafetyLimits, VelocitySafetyLimiter
import pytest


def make_limiter(**kwargs) -> VelocitySafetyLimiter:
    return VelocitySafetyLimiter(SafetyLimits(**kwargs))


def test_idle_before_first_command():
    lim = make_limiter()
    out = lim.step(now_sec=1.0, dt_sec=0.05)
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0
    assert out.state == 'IDLE_NO_CMD'
    assert out.level == VelocitySafetyLimiter.LEVEL_OK


def test_normal_command_passthrough_within_limits():
    lim = make_limiter(max_linear_vel=0.5, max_linear_accel=10.0, max_angular_accel=10.0)
    assert lim.update_command(0.3, -0.4, now_sec=1.0) is True
    out = lim.step(now_sec=1.05, dt_sec=0.05)
    assert math.isclose(out.linear_x, 0.3, abs_tol=1e-9)
    assert math.isclose(out.angular_z, -0.4, abs_tol=1e-9)
    assert out.state == 'OK'
    assert out.level == VelocitySafetyLimiter.LEVEL_OK
    assert out.clamp_count == 0


def test_positive_velocity_clamping():
    lim = make_limiter(
        max_linear_vel=0.5, max_angular_vel=1.2,
        max_linear_accel=100.0, max_angular_accel=100.0,
    )
    assert lim.update_command(2.5, 4.0, now_sec=1.0) is True
    out = lim.step(now_sec=1.05, dt_sec=0.05)
    assert math.isclose(out.linear_x, 0.5, abs_tol=1e-9)
    assert math.isclose(out.angular_z, 1.2, abs_tol=1e-9)
    assert out.state == 'VELOCITY_CLAMPED'
    assert out.level == VelocitySafetyLimiter.LEVEL_WARN
    assert out.clamp_count == 1


def test_negative_velocity_clamping():
    lim = make_limiter(
        max_linear_vel=0.5, max_angular_vel=1.2,
        max_linear_accel=100.0, max_angular_accel=100.0,
    )
    assert lim.update_command(-3.0, -5.0, now_sec=1.0) is True
    out = lim.step(now_sec=1.05, dt_sec=0.05)
    assert math.isclose(out.linear_x, -0.5, abs_tol=1e-9)
    assert math.isclose(out.angular_z, -1.2, abs_tol=1e-9)
    assert out.state == 'VELOCITY_CLAMPED'
    assert out.clamp_count == 1


def test_trapezoidal_acceleration_ramp():
    lim = make_limiter(max_linear_vel=1.0, max_linear_accel=2.0)
    lim.update_command(1.0, 0.0, now_sec=0.0)
    # dt=0.1s -> max delta = 2.0 * 0.1 = 0.2 m/s per tick
    out1 = lim.step(now_sec=0.1, dt_sec=0.1)
    out2 = lim.step(now_sec=0.2, dt_sec=0.1)
    assert math.isclose(out1.linear_x, 0.2, abs_tol=1e-9)
    assert math.isclose(out2.linear_x, 0.4, abs_tol=1e-9)


def test_trapezoidal_deceleration_ramp_on_reverse():
    lim = make_limiter(max_linear_vel=1.0, max_linear_accel=2.0)
    lim.update_command(0.6, 0.0, now_sec=0.0)
    lim.step(now_sec=0.3, dt_sec=0.3)
    lim.update_command(-0.6, 0.0, now_sec=0.35)
    out = lim.step(now_sec=0.45, dt_sec=0.1)
    assert math.isclose(out.linear_x, 0.4, abs_tol=1e-9)


def test_deadman_timeout_ramps_to_zero():
    lim = make_limiter(max_linear_vel=1.0, max_linear_accel=2.0, timeout_sec=0.5)
    lim.update_command(0.4, 0.0, now_sec=0.0)
    out_run = lim.step(now_sec=0.2, dt_sec=0.2)
    assert math.isclose(out_run.linear_x, 0.4, abs_tol=1e-9)

    # Past timeout (0.6 > 0.5): ramps down by 2.0 * 0.1 = 0.2
    out_t1 = lim.step(now_sec=0.6, dt_sec=0.1)
    assert out_t1.state == 'TIMEOUT_STOP'
    assert out_t1.level == VelocitySafetyLimiter.LEVEL_WARN
    assert out_t1.timeout_count == 1
    assert math.isclose(out_t1.linear_x, 0.2, abs_tol=1e-9)

    # Subsequent tick in same timeout does not double-increment timeout_count
    out_t2 = lim.step(now_sec=0.7, dt_sec=0.1)
    assert out_t2.timeout_count == 1
    assert math.isclose(out_t2.linear_x, 0.0, abs_tol=1e-9)


def test_recovery_after_timeout():
    lim = make_limiter(max_linear_vel=1.0, max_linear_accel=10.0, timeout_sec=0.5)
    lim.update_command(0.4, 0.0, now_sec=0.0)
    lim.step(now_sec=0.8, dt_sec=0.1)
    lim.update_command(0.3, 0.0, now_sec=0.9)
    out = lim.step(now_sec=0.95, dt_sec=0.05)
    assert out.state == 'OK'
    assert math.isclose(out.linear_x, 0.3, abs_tol=1e-9)


def test_nan_and_inf_rejected_immediately():
    lim = make_limiter(max_linear_accel=10.0)
    lim.update_command(0.4, 0.0, now_sec=0.0)
    lim.step(now_sec=0.1, dt_sec=0.1)

    assert lim.update_command(float('nan'), 0.0, now_sec=0.15) is False
    out = lim.step(now_sec=0.2, dt_sec=0.05)
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0
    assert out.state == 'INVALID_CMD_NAN'
    assert out.level == VelocitySafetyLimiter.LEVEL_ERROR
    assert out.invalid_count == 1

    assert lim.update_command(0.1, float('inf'), now_sec=0.25) is False
    out2 = lim.step(now_sec=0.3, dt_sec=0.05)
    assert out2.invalid_count == 2
    assert out2.linear_x == 0.0


def test_recovery_after_invalid_command():
    lim = make_limiter(max_linear_accel=10.0)
    lim.update_command(float('nan'), 0.0, now_sec=0.1)
    lim.step(now_sec=0.15, dt_sec=0.05)
    assert lim.update_command(0.2, 0.1, now_sec=0.2) is True
    out = lim.step(now_sec=0.25, dt_sec=0.05)
    assert out.state == 'OK'
    assert math.isclose(out.linear_x, 0.2, abs_tol=1e-9)


def test_estop_latch_blocks_commands_until_reset():
    lim = make_limiter(max_linear_accel=10.0)
    lim.update_command(0.4, 0.5, now_sec=0.0)
    lim.step(now_sec=0.1, dt_sec=0.1)

    lim.trigger_estop()
    assert lim.estop_latched is True

    # New valid command must be ignored while e-stop is latched
    lim.update_command(0.4, 0.5, now_sec=0.2)
    out = lim.step(now_sec=0.25, dt_sec=0.05)
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0
    assert out.state == 'ESTOP_ACTIVE'
    assert out.level == VelocitySafetyLimiter.LEVEL_ERROR

    # Reset clears latch and starts safely from zero
    assert lim.reset_estop() is True
    assert lim.reset_estop() is False
    out_after = lim.step(now_sec=0.3, dt_sec=0.05)
    assert out_after.linear_x == 0.0
    assert out_after.state != 'ESTOP_ACTIVE'


def test_negative_dt_clamped_safely():
    lim = make_limiter()
    lim.update_command(0.3, 0.0, now_sec=1.0)
    out = lim.step(now_sec=1.0, dt_sec=-0.5)
    assert out.linear_x == 0.0


@pytest.mark.parametrize(
    'field,bad_val',
    [
        ('max_linear_vel', 0.0),
        ('max_linear_vel', -1.0),
        ('max_angular_vel', float('nan')),
        ('max_linear_accel', float('inf')),
        ('timeout_sec', -0.1),
    ],
)
def test_invalid_limits_raise_value_error(field, bad_val):
    with pytest.raises(ValueError):
        SafetyLimits(**{field: bad_val}).validate()
