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
Headless integration test of the mock baseline (also the future CI path).

Starts mock.launch.py without RViz, checks which node owns the trajectory action and
/joint_states, then asks move_group to plan and execute a motion and checks the arm arrived.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINTS = [f'meca_axis_{i}' for i in range(1, 7)]
TRAJ_ACTION = '/meca_arm_controller/follow_joint_trajectory'
# The SRDF 'ready' state, reached from the initial pose (0, 0, 0, 0, 0.5, 0).
TARGET = [0.0, -0.7576, 0.648, 0.0, 0.8156, 0.0]


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('meca500_bringup')
    mock = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mock.launch.py')),
        launch_arguments={'use_rviz': 'false'}.items())
    return LaunchDescription([mock, launch_testing.actions.ReadyToTest()])


class TestMockPipeline(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node('test_mock_pipeline')
        cls.latest = None
        cls.node.create_subscription(
            JointState, '/joint_states', lambda m: setattr(cls, 'latest', m), 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, condition, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if condition():
                return
        self.fail(f'timed out waiting for {what}')

    def publishers_of(self, topic):
        return sorted(i.node_name for i in self.node.get_publishers_info_by_topic(topic))

    def wait_ready(self):
        traj = ActionClient(self.node, FollowJointTrajectory, TRAJ_ACTION)
        self.assertTrue(traj.wait_for_server(timeout_sec=60.0), 'trajectory action server')
        self.spin_until(lambda: self.latest is not None, 30.0, '/joint_states')
        return traj

    def test_1_mock_backend_alone_owns_action_and_joint_states(self):
        self.wait_ready()
        # Exactly one publisher of joint states: the broadcaster (no GUI/fake publisher).
        self.assertEqual(self.publishers_of('/joint_states'), ['joint_state_broadcaster'])
        # Exactly one server of the trajectory action, and it is the mock controller.
        self.assertEqual(
            self.publishers_of(TRAJ_ACTION + '/_action/status'), ['meca_arm_controller'])
        self.assertEqual(list(self.latest.name), JOINTS)

    def test_2_joint_states_rate_is_100hz(self):
        self.wait_ready()
        stamps = []
        sub = self.node.create_subscription(
            JointState, '/joint_states',
            lambda m: stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9), 100)
        t0 = time.monotonic()
        self.spin_until(lambda: time.monotonic() - t0 > 3.0, 5.0, 'sampling window')
        self.node.destroy_subscription(sub)
        rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])
        self.assertAlmostEqual(rate, 100.0, delta=5.0)

    def test_3_plan_and_execute_through_move_group(self):
        self.wait_ready()
        move = ActionClient(self.node, MoveGroup, '/move_action')
        self.assertTrue(move.wait_for_server(timeout_sec=60.0), 'move_group /move_action')
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'meca_arm'
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 1.0
        req.max_acceleration_scaling_factor = 1.0
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=p, tolerance_above=1e-3,
                            tolerance_below=1e-3, weight=1.0)
            for n, p in zip(JOINTS, TARGET)])]
        goal.planning_options.plan_only = False

        # move_group may need a moment after its action server appears; allow a few tries.
        code = None
        for _ in range(3):
            send = move.send_goal_async(goal)
            self.spin_until(send.done, 20.0, 'goal acceptance')
            handle = send.result()
            self.assertTrue(handle.accepted)
            result = handle.get_result_async()
            self.spin_until(result.done, 60.0, 'plan and execute result')
            code = result.result().result.error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                break
            time.sleep(2.0)
        self.assertEqual(code, MoveItErrorCodes.SUCCESS)

        # Let the final samples arrive, then compare against the target by joint name.
        time.sleep(0.5)
        rclpy.spin_once(self.node, timeout_sec=0.2)
        pose = dict(zip(self.latest.name, self.latest.position))
        for name, target in zip(JOINTS, TARGET):
            self.assertAlmostEqual(pose[name], target, delta=0.01, msg=name)
