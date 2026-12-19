# Copyright 2026 Dewa Hansana
# SPDX-FileCopyrightText: 2026 Dewa Hansana
# SPDX-License-Identifier: BSD-3-Clause
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'cmd_vel_safety_guard'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Dewa Hansana',
    maintainer_email='s25c1070wj@chibatech.ac.jp',
    description=(
        'Safety velocity limiter, acceleration ramp smoother, '
        'and deadman watchdog for ROS 2 mobile robots.'
    ),
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'safety_guard = cmd_vel_safety_guard.safety_guard:main',
            'safety_monitor = cmd_vel_safety_guard.safety_monitor:main',
        ],
    },
)
