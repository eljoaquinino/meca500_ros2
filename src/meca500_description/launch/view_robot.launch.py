# Copyright 2026 The mecademic-ros contributors
# Modifications Copyright 2026 Joaquín A. Gómez
#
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

"""Display the Meca500 R4 model in RViz with joint sliders (no MoveIt, no controllers)."""

from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start robot_state_publisher, joint_state_publisher_gui and RViz."""
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('meca500_description'), 'urdf', 'meca500.urdf.xacro'])

    # Run xacro at launch time to expand the model into plain URDF.
    robot_description = {
        'robot_description': Command(
            [PathJoinSubstitution([FindExecutable(name='xacro')]), ' ', xacro_file])
    }

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
    )

    rviz_config = PathJoinSubstitution(
        [FindPackageShare('meca500_description'), 'rviz', 'view_robot.rviz'])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_config],
    )

    return LaunchDescription([robot_state_publisher, joint_state_publisher_gui, rviz])
