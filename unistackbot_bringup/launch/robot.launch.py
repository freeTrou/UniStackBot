"""Launch the same UnifiedController instances against the selected hardware."""
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from unistackbot_bringup.robot_config import load_robot

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


class ParameterDumper(yaml.SafeDumper):
    # Humble rcl_yaml_param_parser cannot read YAML aliases.
    def ignore_aliases(self, data):
        return True


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    selected = load_robot(share, **{key: arg(key) for key in (
        'config', 'robot', 'backend', 'mode', 'algorithm_mode', 'algorithm',
        'state_publish_rate_hz', 'real_description', 'use_supervisor', 'execution_mode')})
    backend = selected.backend
    tmp = tempfile.TemporaryDirectory(prefix='unistackbot_ctrl_')
    params_file = Path(tmp.name) / 'controllers.yaml'
    params_file.write_text(yaml.dump(selected.controllers, Dumper=ParameterDumper))
    document = ET.fromstring(xacro.process_file(str(selected.model), mappings={
        'use_ros2_control': 'true', 'headless': 'true',
        'use_gazebo': {'gz': 'ign', 'mujoco': 'mujoco'}.get(backend, 'false')}).toxml())
    hardware = document.find('ros2_control/hardware/plugin')
    if backend == 'real' and (hardware is None or hardware.text != 'unistackbot_robot_system/RobotSystem'):
        raise ValueError('real_description must select RobotSystem')
    if backend == 'gz':
        hardware.text = 'gz_ros2_control/GazeboSimSystem'
        plugin = document.find("gazebo/plugin[@filename='gz_ros2_control-system']")
        if plugin is None:
            plugin = ET.SubElement(ET.SubElement(document, 'gazebo'), 'plugin',
                                   filename='gz_ros2_control-system', name='gz_ros2_control::GazeboSimROS2ControlPlugin')
            ET.SubElement(plugin, 'parameters')
        plugin.find('parameters').text = str(params_file)
    description = ET.tostring(document, encoding='unicode')
    common = {'robot_description': ParameterValue(description, value_type=str), 'use_sim_time': backend in ('mujoco','gz')}
    nodes = [RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=lambda _: tmp.cleanup())])),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[common])]
    if backend == 'gz':
        world = Path(share('unistackbot_gazebo')) / 'worlds/empty_ign.world'
        model = Path(tmp.name) / 'model.urdf'
        model.write_text(description)
        nodes += [SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.pathsep.join(filter(None, [
            str(Path(share('unistackbot_description')).parent), os.getenv('IGN_GAZEBO_RESOURCE_PATH')]))),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(share('ros_gz_sim')) / 'launch/gz_sim.launch.py')),
                                     launch_arguments={'gz_args': f'-r -s {world}'}.items()),
            Node(package='ros_gz_sim', executable='create', arguments=['-file', str(model), '-name', selected.robot]),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'])]
    else:
        nodes.append(Node(package='mujoco_ros2_control' if backend == 'mujoco' else 'controller_manager',
                          executable='ros2_control_node', parameters=[common, str(params_file)], output='screen'))
    for group, flags in [(['joint_state_broadcaster'] + selected.active, []), (selected.inactive, ['--inactive'])]:
        if group:
            nodes.append(Node(package='controller_manager', executable='spawner',
                              arguments=group + flags + ['--controller-manager-timeout', '60'], output='screen'))
    if selected.use_supervisor:
        nodes.append(Node(package='unistackbot_bringup', executable='supervisor_node',
                          parameters=[{'use_sim_time': common['use_sim_time'],
                                       'hosts': selected.active + selected.inactive}]))
    if arg('use_rviz') == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', parameters=[{'use_sim_time': common['use_sim_time']}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value=''),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('backend', default_value='', choices=['','mock','mujoco','gz','real']),
        DeclareLaunchArgument('algorithm_mode', default_value='internal', choices=['internal','external']),
        DeclareLaunchArgument('algorithm', default_value=''),
        DeclareLaunchArgument('state_publish_rate_hz', default_value=''),
        DeclareLaunchArgument('mode', default_value='single', choices=['single','split']),
        DeclareLaunchArgument('real_description', default_value=''),
        DeclareLaunchArgument('execution_mode', default_value='', choices=['', 'async_worker', 'inline_rt']),
        DeclareLaunchArgument('use_supervisor', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true','false']),
        OpaqueFunction(function=setup)])
