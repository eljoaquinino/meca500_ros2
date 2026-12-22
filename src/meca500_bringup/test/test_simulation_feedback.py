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
Offline integration of the controller-simulation feedback path with MoveIt (phase 4).

Launches the shared stack (robot_state_publisher + move_group, no RViz) and runs the real
driver node in this process against the test-only fake controller from meca500_driver/test.
Checks what RViz depends on: move_group's current robot state and the TF tree follow the
driver's /joint_states, in the right joint order and units, at the controller's rate.
"""

import importlib.util
import math
import os
from pathlib import Path
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from meca500_driver.node import Meca500Driver
from meca500_driver.state import DriverState
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

# Test-only fake controller, shared with the driver's own tests (same repository).
_FAKE = Path(__file__).resolve().parents[2] / 'meca500_driver' / 'test' / 'fake_robot.py'
_spec = importlib.util.spec_from_file_location('fake_robot', _FAKE)
fake_robot = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(fake_robot)
FakeRobot = fake_robot.FakeRobot

JOINTS = [f'meca_axis_{i}' for i in range(1, 7)]
POSE_DEG = [10.0, -20.0, 30.0, -40.0, 50.0, -60.0]   # within limits, every joint distinct


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('meca500_bringup')
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'moveit_common.launch.py')),
        launch_arguments={'use_rviz': 'false'}.items())
    return LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


def angle_about(q, axis):
    """Rotation angle of a single-axis quaternion about 'y' or 'z'."""
    return 2.0 * math.atan2(getattr(q, axis), q.w)


class TestFeedbackWithMoveIt(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.robot = FakeRobot()
        cls.robot.joints_deg = list(POSE_DEG)
        cls.driver = Meca500Driver(robot_factory=lambda: cls.robot)
        cls.probe = Node('feedback_probe')
        cls.tf = Buffer()
        cls.tf_listener = TransformListener(cls.tf, cls.probe)
        cls.stamps = []
        cls.probe.create_subscription(
            JointState, '/joint_states', lambda m: cls.stamps.append(time.monotonic()), 100)
        # Same executor type as the driver's main(); a multi-threaded one starves the feed.
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.driver)
        cls.executor.add_node(cls.probe)
        cls.spinning = True

        def spin():
            while cls.spinning:
                cls.executor.spin_once(timeout_sec=0.05)
        cls.spinner = threading.Thread(target=spin, daemon=True)
        cls.spinner.start()

    @classmethod
    def tearDownClass(cls):
        assert cls.driver.request_shutdown(timeout=5.0)
        cls.spinning = False
        cls.spinner.join(timeout=2.0)
        cls.executor.shutdown(timeout_sec=1.0)
        cls.driver.destroy_node()
        cls.probe.destroy_node()
        rclpy.shutdown()

    def wait_for(self, condition, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.05)
        self.fail(f'timed out waiting for {what}')

    def test_1_move_group_current_state_is_the_controller_pose(self):
        self.wait_for(lambda: self.driver.state is DriverState.READY, 10.0, 'READY')
        client = self.probe.create_client(GetPlanningScene, '/get_planning_scene')
        self.assertTrue(client.wait_for_service(timeout_sec=60.0), 'move_group scene service')
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ROBOT_STATE
        expected = [math.radians(d) for d in POSE_DEG]
        pose = {}
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            future = client.call_async(request)
            self.wait_for(future.done, 10.0, 'planning scene')
            state = future.result().scene.robot_state.joint_state
            pose = dict(zip(state.name, state.position))
            if all(abs(pose.get(n, 1e9) - e) < 1e-6 for n, e in zip(JOINTS, expected)):
                return
            time.sleep(0.2)
        self.fail(f'move_group state {pose} != {dict(zip(JOINTS, expected))}')

    def test_2_tf_places_links_by_joint_angle(self):
        self.wait_for(lambda: self.tf.can_transform('base_link', 'link_2', Time()), 30.0, 'TF')
        q1 = self.tf.lookup_transform('base_link', 'link_1', Time()).transform.rotation
        q2 = self.tf.lookup_transform('link_1', 'link_2', Time()).transform.rotation
        # meca_axis_1 turns about z, meca_axis_2 about y (URDF); signs as reported.
        self.assertAlmostEqual(angle_about(q1, 'z'), math.radians(POSE_DEG[0]), places=4)
        self.assertAlmostEqual(angle_about(q2, 'y'), math.radians(POSE_DEG[1]), places=4)

    def test_3_rate_seen_by_subscribers_matches_controller_cycle(self):
        self.wait_for(lambda: self.driver.state is DriverState.READY, 10.0, 'READY')
        time.sleep(0.5)
        start = len(self.stamps)
        time.sleep(3.0)
        window = self.stamps[start:]
        rate = (len(window) - 1) / (window[-1] - window[0])
        self.assertAlmostEqual(rate, 100.0, delta=10.0)
