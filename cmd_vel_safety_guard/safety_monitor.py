# Copyright 2026 Dewa Hansana
# SPDX-FileCopyrightText: 2026 Dewa Hansana
# SPDX-License-Identifier: BSD-3-Clause
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

from diagnostic_msgs.msg import DiagnosticStatus
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SafetyMonitorNode(Node):
    """Subscribe to /safety_status and publish transition events to /safety_alert."""

    def __init__(self) -> None:
        super().__init__('safety_monitor')
        self._last_state: str | None = None
        self._alert_pub = self.create_publisher(String, 'safety_alert', 10)
        self._status_sub = self.create_subscription(
            DiagnosticStatus, 'safety_status', self._on_status, 10
        )
        self.get_logger().info('safety_monitor started.')

    def _on_status(self, msg: DiagnosticStatus) -> None:
        state = msg.message
        if state == self._last_state:
            return

        prev = 'INIT' if self._last_state is None else self._last_state
        self._last_state = state

        event_text = f'{prev}->{state}'
        alert = String()
        alert.data = event_text
        self._alert_pub.publish(alert)

        if msg.level == DiagnosticStatus.ERROR:
            self.get_logger().error(f'Safety transition: {event_text}')
        elif msg.level == DiagnosticStatus.WARN:
            self.get_logger().warn(f'Safety transition: {event_text}')
        else:
            self.get_logger().info(f'Safety transition: {event_text}')


def main(args=None) -> None:
    """Run the safety_monitor ROS 2 node."""
    rclpy.init(args=args)
    node = SafetyMonitorNode()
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
