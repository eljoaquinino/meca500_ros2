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

Starts robot_state_publisher, move_group and (optionally) RViz through the shared
moveit_common.launch.py, plus the driver. No ros2_control nodes: the driver is the only
publisher of /joint_states, and robot_state_publisher the only TF publisher. The trajectory
action arrives in phase 5; until then move_group can plan but not execute.

Open MecaPortal separately, in monitoring mode. Physical motion is not available: the driver
activates the arm only after verifying real-time simulation.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

# Driver shutdown budget (meca500_driver.node.SHUTDOWN_BUDGET_S, 30 s) plus margin. Without
# this, launch sends SIGTERM after 5 s.
SHUTDOWN_GRACE_S = '35'

# Defaults of the `launch:` section of simulation.yaml.
LAUNCH_DEFAULTS = {'use_rviz': True}
BOOLEANS = {'true': True, 'false': False}


def resolve(sim_yaml, robot_ip='', use_rviz=''):
    """
    Apply D28 precedence; return (launch settings, driver parameter overrides).

    `sim_yaml` is the parsed simulation.yaml. Empty launch arguments mean "not given". Raises
    ValueError on unknown keys or wrong types, so a typo cannot silently change an experiment.
    """
    sections = set(sim_yaml or {}) - {'launch', 'meca500_driver'}
    if sections:
        raise ValueError(f'simulation.yaml: unknown section(s) {sorted(sections)}')
    settings = dict(LAUNCH_DEFAULTS)
    from_yaml = (sim_yaml or {}).get('launch') or {}
    unknown = set(from_yaml) - set(LAUNCH_DEFAULTS)
    if unknown:
        raise ValueError(f'simulation.yaml launch: unknown setting(s) {sorted(unknown)}')
    for name, value in from_yaml.items():
        if type(value) is not type(LAUNCH_DEFAULTS[name]):
            raise ValueError(f'simulation.yaml launch.{name}: expected '
                             f'{type(LAUNCH_DEFAULTS[name]).__name__}, got {value!r}')
        settings[name] = value
    if use_rviz:
        if use_rviz.lower() not in BOOLEANS:
            raise ValueError(f'use_rviz: expected true or false, got {use_rviz!r}')
        settings['use_rviz'] = BOOLEANS[use_rviz.lower()]

    driver = (sim_yaml or {}).get('meca500_driver') or {}
    if set(driver) != {'ros__parameters'}:
        raise ValueError('simulation.yaml meca500_driver: expected only ros__parameters')
    parameters = dict(driver['ros__parameters'] or {})
    if robot_ip:
        parameters['robot_ip'] = robot_ip
    return settings, parameters


def launch_setup(context):
    """Build the driver and the shared MoveIt/RViz stack from YAML and launch arguments."""
    driver_yaml = Path(get_package_share_directory('meca500_driver')) / 'config' / 'driver.yaml'
    bringup = Path(get_package_share_directory('meca500_bringup'))
    sim_yaml = yaml.safe_load((bringup / 'config' / 'simulation.yaml').read_text())
    settings, overrides = resolve(sim_yaml,
                                  robot_ip=LaunchConfiguration('robot_ip').perform(context),
                                  use_rviz=LaunchConfiguration('use_rviz').perform(context))
    return [
        Node(
            package='meca500_driver',
            executable='driver_node',
            name='meca500_driver',
            output='screen',
            parameters=[str(driver_yaml), overrides],   # later entries win
            sigterm_timeout=SHUTDOWN_GRACE_S,
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch' / 'moveit_common.launch.py')),
            launch_arguments={'use_rviz': str(settings['use_rviz']).lower()}.items()),
    ]


def generate_launch_description():
    """Return the controller-simulation launch description."""
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='',
                              description='Controller IPv4 address (empty: simulation.yaml)'),
        DeclareLaunchArgument('use_rviz', default_value='',
                              description='true/false (empty: simulation.yaml)'),
        OpaqueFunction(function=launch_setup),
    ])
