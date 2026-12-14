"""Launch the same AlgorithmHost instances against the selected hardware."""
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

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


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    robot, backend, mode = (arg(key) for key in ('robot', 'backend', 'mode'))
    config_dir = Path(share('unistackbot_bringup')) / 'config'
    model_dir = Path(share('unistackbot_description')) / 'arms' / robot / 'urdf'
    config = yaml.safe_load((config_dir / f'{robot}_host_controllers.yaml').read_text())
    hosts = [name for name in config if name not in ('/**', 'controller_manager')]
    if mode == 'split' and 'dual_arm_host' not in hosts:
        raise ValueError(f'{robot} has no split host configuration')
    active = ([h for h in hosts if h != 'dual_arm_host'] if mode == 'split' else
              ['dual_arm_host'] if 'dual_arm_host' in hosts else hosts)
    external = arg('algorithm_mode') == 'external'
    if 'piper_external_host' in hosts:
        active = ['piper_external_host' if external else 'piper_host']
    for name in hosts:
        params = config[name]['ros__parameters']
        if external and robot == 'stationlite':
            params['algorithm'] = 'external_algorithm_adapter'
            params['private_config_path'] = 'stationlite_external_algorithm.yaml'
        if name in active and arg('algorithm'):
            params['algorithm'] = arg('algorithm')
        if arg('state_publish_rate_hz'):
            params['state_publish_rate_hz'] = float(arg('state_publish_rate_hz'))
        params['private_config_path'] = str(config_dir / params['private_config_path'])
        params['health_source_mode'] = 'strict' if backend in ('mock', 'real') else 'derived_from_host_clock'

    tmp = tempfile.TemporaryDirectory(prefix='unistackbot_host_')
    params_file = Path(tmp.name) / 'controllers.yaml'
    params_file.write_text(yaml.safe_dump(config))
    path = model_dir / f'{robot}.urdf.xacro'
    if backend == 'real':
        path = Path(arg('real_description') or model_dir / f'{robot}_real.urdf.xacro')
        if not path.is_file():
            raise ValueError('real_description must point to the commissioned RobotSystem URDF or xacro')
    document = ET.fromstring(xacro.process_file(str(path), mappings={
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
            Node(package='ros_gz_sim', executable='create', arguments=['-file', str(model), '-name', robot]),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'])]
    else:
        nodes.append(Node(package='mujoco_ros2_control' if backend == 'mujoco' else 'controller_manager',
                          executable='ros2_control_node', parameters=[common, str(params_file)], output='screen'))
    for group, flags in [(['joint_state_broadcaster'] + active, []), ([h for h in hosts if h not in active], ['--inactive'])]:
        if group:
            nodes.append(Node(package='controller_manager', executable='spawner',
                              arguments=group + flags + ['--controller-manager-timeout', '60'], output='screen'))
    if arg('use_rviz') == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', parameters=[{'use_sim_time': common['use_sim_time']}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot'),
        DeclareLaunchArgument('backend', default_value='mock', choices=['mock','mujoco','gz','real']),
        DeclareLaunchArgument('algorithm_mode', default_value='internal', choices=['internal','external']),
        DeclareLaunchArgument('algorithm', default_value=''),
        DeclareLaunchArgument('state_publish_rate_hz', default_value=''),
        DeclareLaunchArgument('mode', default_value='single', choices=['single','split']),
        DeclareLaunchArgument('real_description', default_value=''),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true','false']),
        OpaqueFunction(function=setup)])
