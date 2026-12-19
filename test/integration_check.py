#!/usr/bin/env python3
# Copyright 2026 Dewa Hansana
# SPDX-FileCopyrightText: 2026 Dewa Hansana
# SPDX-License-Identifier: BSD-3-Clause
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

import math
import sys
import time

from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class IntegrationVerifier(Node):
    """Verify live safety_guard and safety_monitor ROS 2 topic/service behavior."""

    def __init__(self) -> None:
        super().__init__('safety_guard_integration_verifier')
        self.latest_cmd: Twist | None = None
        self.latest_diag: DiagnosticStatus | None = None
        self.alerts: list[str] = []

        self.raw_pub = self.create_publisher(Twist, 'cmd_vel_raw', 10)
        self.estop_pub = self.create_publisher(Bool, 'estop', 10)
        self.reset_cli = self.create_client(Trigger, 'reset_estop')

        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_subscription(DiagnosticStatus, 'safety_status', self._on_diag, 10)
        self.create_subscription(String, 'safety_alert', self._on_alert, 10)

    def _on_cmd(self, msg: Twist) -> None:
        self.latest_cmd = msg

    def _on_diag(self, msg: DiagnosticStatus) -> None:
        self.latest_diag = msg

    def _on_alert(self, msg: String) -> None:
        self.alerts.append(msg.data)

    def spin_until(self, predicate, timeout_s: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def publish_raw(self, lin: float, ang: float) -> None:
        msg = Twist()
        msg.linear.x = lin
        msg.angular.z = ang
        self.raw_pub.publish(msg)


def main() -> int:
    """Execute end-to-end ROS 2 node integration checks."""
    rclpy.init()
    node = IntegrationVerifier()
    try:
        # 1. Wait for nodes & service to come online and publish IDLE_NO_CMD
        assert node.reset_cli.wait_for_service(timeout_sec=10.0), 'reset_estop service missing'
        assert node.spin_until(
            lambda: node.latest_diag is not None and node.latest_cmd is not None, 5.0
        ), 'No initial messages from safety_guard'
        assert node.latest_diag.message == 'IDLE_NO_CMD', node.latest_diag.message
        assert node.latest_cmd.linear.x == 0.0

        # 2. Overspeed command gets clamped to (0.5, -1.5) and reports VELOCITY_CLAMPED
        for _ in range(8):
            node.publish_raw(2.5, -4.0)
            rclpy.spin_once(node, timeout_sec=0.05)
        assert node.spin_until(
            lambda: (
                node.latest_diag is not None
                and node.latest_diag.message == 'VELOCITY_CLAMPED'
                and node.latest_cmd is not None
                and math.isclose(node.latest_cmd.linear.x, 0.5, abs_tol=1e-3)
                and math.isclose(node.latest_cmd.angular.z, -1.5, abs_tol=1e-3)
            ),
            3.0,
        ), f'Clamping failed: diag={node.latest_diag}, cmd={node.latest_cmd}'

        # 3. Stop publishing -> deadman timeout triggers TIMEOUT_STOP and ramps velocity to 0
        assert node.spin_until(
            lambda: (
                node.latest_diag is not None
                and node.latest_diag.message == 'TIMEOUT_STOP'
                and node.latest_cmd is not None
                and math.isclose(node.latest_cmd.linear.x, 0.0, abs_tol=1e-3)
                and math.isclose(node.latest_cmd.angular.z, 0.0, abs_tol=1e-3)
            ),
            3.0,
        ), f'Timeout stop failed: diag={node.latest_diag}, cmd={node.latest_cmd}'

        # 4. NaN command rejected -> INVALID_CMD_NAN and velocity forced to 0
        node.publish_raw(float('nan'), 0.0)
        assert node.spin_until(
            lambda: (
                node.latest_diag is not None
                and node.latest_diag.message == 'INVALID_CMD_NAN'
                and node.latest_diag.level == DiagnosticStatus.ERROR
            ),
            3.0,
        ), f'NaN rejection failed: diag={node.latest_diag}'

        # 5. Emergency stop latches and ignores subsequent valid commands
        estop_msg = Bool()
        estop_msg.data = True
        node.estop_pub.publish(estop_msg)
        assert node.spin_until(
            lambda: node.latest_diag is not None and node.latest_diag.message == 'ESTOP_ACTIVE',
            3.0,
        ), f'E-stop latch failed: diag={node.latest_diag}'

        for _ in range(5):
            node.publish_raw(0.3, 0.2)
            rclpy.spin_once(node, timeout_sec=0.05)
        assert node.latest_cmd.linear.x == 0.0, 'Velocity moved while e-stop active'

        # 6. Call /reset_estop service and verify recovery to normal OK control
        future = node.reset_cli.call_async(Trigger.Request())
        assert node.spin_until(future.done, 5.0), 'reset_estop service timed out'
        assert future.result().success is True

        for _ in range(8):
            node.publish_raw(0.3, 0.2)
            rclpy.spin_once(node, timeout_sec=0.05)
        assert node.spin_until(
            lambda: (
                node.latest_diag is not None
                and node.latest_diag.message == 'OK'
                and node.latest_cmd is not None
                and math.isclose(node.latest_cmd.linear.x, 0.3, abs_tol=1e-3)
            ),
            3.0,
        ), f'Recovery after reset failed: diag={node.latest_diag}, cmd={node.latest_cmd}'

        # 7. Verify safety_monitor published transition alerts to /safety_alert
        assert any('VELOCITY_CLAMPED' in a for a in node.alerts), f'Alerts: {node.alerts}'
        assert any('TIMEOUT_STOP' in a for a in node.alerts), f'Alerts: {node.alerts}'
        assert any('ESTOP_ACTIVE' in a for a in node.alerts), f'Alerts: {node.alerts}'

        print('INTEGRATION_OK', node.alerts)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
