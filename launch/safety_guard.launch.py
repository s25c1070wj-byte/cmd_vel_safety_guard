# Copyright 2026 Dewa Hansana
# SPDX-FileCopyrightText: 2026 Dewa Hansana
# SPDX-License-Identifier: BSD-3-Clause
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Launch safety_guard and safety_monitor nodes with configurable parameters."""
    return LaunchDescription([
        DeclareLaunchArgument('max_linear_vel', default_value='0.5'),
        DeclareLaunchArgument('max_angular_vel', default_value='1.5'),
        DeclareLaunchArgument('max_linear_accel', default_value='1.0'),
        DeclareLaunchArgument('max_angular_accel', default_value='3.0'),
        DeclareLaunchArgument('timeout_sec', default_value='0.5'),
        DeclareLaunchArgument('publish_rate_hz', default_value='20.0'),
        Node(
            package='cmd_vel_safety_guard',
            executable='safety_guard',
            name='safety_guard',
            output='screen',
            parameters=[{
                'max_linear_vel': LaunchConfiguration('max_linear_vel'),
                'max_angular_vel': LaunchConfiguration('max_angular_vel'),
                'max_linear_accel': LaunchConfiguration('max_linear_accel'),
                'max_angular_accel': LaunchConfiguration('max_angular_accel'),
                'timeout_sec': LaunchConfiguration('timeout_sec'),
                'publish_rate_hz': LaunchConfiguration('publish_rate_hz'),
            }],
        ),
        Node(
            package='cmd_vel_safety_guard',
            executable='safety_monitor',
            name='safety_monitor',
            output='screen',
        ),
    ])
