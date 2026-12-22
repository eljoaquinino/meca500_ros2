# Copyright 2026 Joaquín A. Gómez
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Joaquín A. Gómez nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""
Headless test of simulation.launch.py without a controller.

robot_ip:=127.0.0.1 has nothing listening on the control port, so the driver must end in
FAULT (connection failed) and publish no joint states. robot_state_publisher and move_group
still start; no mock backend, no second joint-state or TF publisher, and no trajectory action
yet (phase 5). Everything exits cleanly on shutdown.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('meca500_bringup')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'simulation.launch.py')),
        launch_arguments={'robot_ip': '127.0.0.1', 'use_rviz': 'false'}.items())
    return LaunchDescription([sim, launch_testing.actions.ReadyToTest()])


class TestSimulationLaunch(unittest.TestCase):

    def test_unreachable_controller_ends_in_fault_with_single_providers(self):
        rclpy.init()
        node = Node('test_simulation_launch')
        states, joints = [], []
        node.create_subscription(
            String, '/meca500/driver_state', lambda m: states.append(m.data),
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(JointState, '/joint_states', joints.append, 10)

        def publishers(topic):
            return sorted(i.node_name for i in node.get_publishers_info_by_topic(topic))

        def spin_until(condition, timeout):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and not condition():
                rclpy.spin_once(node, timeout_sec=0.1)
            return condition()

        try:
            self.assertTrue(spin_until(lambda: 'FAULT' in states, 30.0), states)
            self.assertTrue(spin_until(lambda: 'move_group' in node.get_node_names(), 60.0),
                            'move_group did not start')
            spin_until(lambda: False, 2.0)            # give any stray publisher time to show
            # The driver alone owns /joint_states, and publishes nothing without fresh data.
            self.assertEqual(publishers('/joint_states'), ['meca500_driver'])
            self.assertEqual(joints, [])
            # robot_state_publisher alone owns TF (no duplicate transforms).
            self.assertEqual(publishers('/tf'), ['robot_state_publisher'])
            self.assertEqual(publishers('/tf_static'), ['robot_state_publisher'])
            names = node.get_node_names()
            for absent in ('controller_manager', 'joint_state_broadcaster',
                           'meca_arm_controller', 'rviz2'):
                self.assertNotIn(absent, names)
            # No trajectory action provider until phase 5.
            self.assertEqual(
                publishers('/meca_arm_controller/follow_joint_trajectory/_action/status'), [])
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_all_processes_exit_cleanly(self, proc_info):
        # Nothing was changed on a controller, so the driver's shutdown is clean (exit 0).
        launch_testing.asserts.assertExitCodes(proc_info)
