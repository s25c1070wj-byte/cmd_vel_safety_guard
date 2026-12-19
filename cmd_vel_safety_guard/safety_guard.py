# Copyright 2026 Dewa Hansana
# SPDX-FileCopyrightText: 2026 Dewa Hansana
# SPDX-License-Identifier: BSD-3-Clause
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

import math

from cmd_vel_safety_guard.limiter import SafetyLimits, VelocitySafetyLimiter
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


class SafetyGuardNode(Node):
    """Filter /cmd_vel_raw into safe /cmd_vel with diagnostics and e-stop service."""

    def __init__(self) -> None:
        super().__init__('safety_guard')

        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 1.5)
        self.declare_parameter('max_linear_accel', 1.0)
        self.declare_parameter('max_angular_accel', 3.0)
        self.declare_parameter('timeout_sec', 0.5)
        self.declare_parameter('publish_rate_hz', 20.0)

        limits = SafetyLimits(
            max_linear_vel=float(self.get_parameter('max_linear_vel').value),
            max_angular_vel=float(self.get_parameter('max_angular_vel').value),
            max_linear_accel=float(self.get_parameter('max_linear_accel').value),
            max_angular_accel=float(self.get_parameter('max_angular_accel').value),
            timeout_sec=float(self.get_parameter('timeout_sec').value),
        )
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        if not math.isfinite(rate_hz) or rate_hz <= 0.0:
            raise ValueError(f'publish_rate_hz must be finite and > 0, got {rate_hz}')

        self._limiter = VelocitySafetyLimiter(limits)
        self._dt = 1.0 / rate_hz
        self._last_tick_sec = self._now_sec()

        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._diag_pub = self.create_publisher(DiagnosticStatus, 'safety_status', 10)

        self._raw_sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self._on_raw_cmd, 10
        )
        self._estop_sub = self.create_subscription(
            Bool, 'estop', self._on_estop, 10
        )
        self._reset_srv = self.create_service(
            Trigger, 'reset_estop', self._on_reset_estop
        )
        self._timer = self.create_timer(self._dt, self._on_timer)

        self.get_logger().info(
            f'safety_guard started (max_lin={limits.max_linear_vel} m/s, '
            f'max_ang={limits.max_angular_vel} rad/s, timeout={limits.timeout_sec} s)'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_raw_cmd(self, msg: Twist) -> None:
        ok = self._limiter.update_command(
            msg.linear.x, msg.angular.z, self._now_sec()
        )
        if not ok:
            self.get_logger().error(
                'Rejected non-finite velocity command (NaN/Inf); forcing stop.'
            )

    def _on_estop(self, msg: Bool) -> None:
        if msg.data:
            was_latched = self._limiter.estop_latched
            self._limiter.trigger_estop()
            if not was_latched:
                self.get_logger().error('Emergency stop latched via /estop.')

    def _on_reset_estop(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        del request
        cleared = self._limiter.reset_estop()
        if cleared:
            response.success = True
            response.message = 'Emergency stop latch cleared.'
            self.get_logger().info('Emergency stop latch cleared via /reset_estop.')
        else:
            response.success = True
            response.message = 'Emergency stop was not active.'
        return response

    def _on_timer(self) -> None:
        now = self._now_sec()
        dt = max(0.0, now - self._last_tick_sec)
        self._last_tick_sec = now

        out = self._limiter.step(now, dt)

        twist = Twist()
        twist.linear.x = out.linear_x
        twist.angular.z = out.angular_z
        self._cmd_pub.publish(twist)

        diag = DiagnosticStatus()
        diag.name = 'cmd_vel_safety_guard'
        diag.hardware_id = 'mobile_base_velocity_guard'
        if out.level == VelocitySafetyLimiter.LEVEL_ERROR:
            diag.level = DiagnosticStatus.ERROR
        elif out.level == VelocitySafetyLimiter.LEVEL_WARN:
            diag.level = DiagnosticStatus.WARN
        else:
            diag.level = DiagnosticStatus.OK
        diag.message = out.state

        since_str = (
            'inf' if not math.isfinite(out.since_last_cmd) else f'{out.since_last_cmd:.3f}'
        )
        diag.values = [
            KeyValue(key='linear_x', value=f'{out.linear_x:.4f}'),
            KeyValue(key='angular_z', value=f'{out.angular_z:.4f}'),
            KeyValue(key='clamp_count', value=str(out.clamp_count)),
            KeyValue(key='invalid_count', value=str(out.invalid_count)),
            KeyValue(key='timeout_count', value=str(out.timeout_count)),
            KeyValue(key='since_last_cmd_sec', value=since_str),
        ]
        self._diag_pub.publish(diag)


def main(args=None) -> None:
    """Run the safety_guard ROS 2 node."""
    rclpy.init(args=args)
    node = SafetyGuardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
