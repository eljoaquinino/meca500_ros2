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
Offline mock stack: MoveIt, RViz, robot_state_publisher and ros2_control mock hardware.

No robot connection. ros2_control's mock hardware, joint_trajectory_controller and
joint_state_broadcaster are the only providers of the FollowJointTrajectory action and of
/joint_states in this mode.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg


def generate_launch_description():
    """Return the mock launch description."""
    share = Path(get_package_share_directory('meca500_moveit_config'))

    def include(name, condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / f'{name}.launch.py')),
            condition=condition)

    return LaunchDescription([
        DeclareBooleanLaunchArg('use_rviz', default_value=True,
                                description='Start RViz with the MotionPlanning panel'),
        # Publishes TF from /joint_states and serves /robot_description.
        include('rsp'),
        include('move_group'),
        include('moveit_rviz', condition=IfCondition(LaunchConfiguration('use_rviz'))),
        # Controller manager running the mock hardware at update_rate (100 Hz).
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[str(share / 'config' / 'ros2_controllers.yaml')],
            remappings=[('/controller_manager/robot_description', '/robot_description')],
        ),
        # Loads joint_state_broadcaster and meca_arm_controller.
        include('spawn_controllers'),
    ])
