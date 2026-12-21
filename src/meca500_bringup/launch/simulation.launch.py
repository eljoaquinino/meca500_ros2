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
Controller simulation: the Python driver connected to the Meca500's real-time simulation.

Phase 3: driver only (connection, simulation startup, shutdown). Robot State Publisher, MoveIt
and RViz join once the driver publishes /joint_states (phase 4). No ros2_control nodes: the
driver will be the only provider of the arm's action and joint states.

Open MecaPortal separately, in monitoring mode. Physical motion is not available: the driver
activates the arm only after verifying real-time simulation.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Bounded worst-case driver shutdown (meca500_driver.node.shutdown_budget_s with the default
# driver.yaml is 116 s) plus margin. Without this, launch sends SIGTERM after 5 s.
SHUTDOWN_GRACE_S = '125'


def driver(context):
    """Build the driver node; an explicit robot_ip overrides the YAML files (D28)."""
    driver_yaml = Path(get_package_share_directory('meca500_driver')) / 'config' / 'driver.yaml'
    sim_yaml = Path(get_package_share_directory('meca500_bringup')) / 'config' / 'simulation.yaml'
    parameters = [str(driver_yaml), str(sim_yaml)]   # later entries win
    robot_ip = LaunchConfiguration('robot_ip').perform(context)
    if robot_ip:
        parameters.append({'robot_ip': robot_ip})
    return [Node(
        package='meca500_driver',
        executable='driver_node',
        name='meca500_driver',
        output='screen',
        parameters=parameters,
        sigterm_timeout=SHUTDOWN_GRACE_S,
    )]


def generate_launch_description():
    """Return the controller-simulation launch description."""
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='',
                              description='Controller IPv4 address (empty: simulation.yaml)'),
        OpaqueFunction(function=driver),
    ])
