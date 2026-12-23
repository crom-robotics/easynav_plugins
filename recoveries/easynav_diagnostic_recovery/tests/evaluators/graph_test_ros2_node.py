# Copyright 2026 Intelligent Robotics Lab
#
# This file is part of the project Easy Navigation (EasyNav in short)
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
A node of ROS 2 for the tests of the graph.

graph_test_ros2_node.py <name> <namespace> [in|out <topic> <type>]...
"""

import sys

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy

TYPES = {'Twist': Twist, 'TwistStamped': TwistStamped, 'Odometry': Odometry}

name, namespace, *ports = sys.argv[1:]
rclpy.init()
node = rclpy.create_node(name, namespace=namespace)
kept = []
for way, topic, kind in zip(ports[0::3], ports[1::3], ports[2::3]):
    if way == 'in':
        kept.append(node.create_subscription(TYPES[kind], topic, lambda _: None, 10))
    else:
        publisher = node.create_publisher(TYPES[kind], topic, 10)
        kept.append(node.create_timer(0.1, lambda p=publisher, k=kind: p.publish(TYPES[k]())))
rclpy.spin(node)
