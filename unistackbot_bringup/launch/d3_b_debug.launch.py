"""D3-B 本批调试链 launch (终端 B; 2026-11-05)。

链路 = parts 装配派生 (recipe_assembly.assemble_parts_deployment 同源) →
RobotSystem UDP (FakeBoard 回环) → 15 轴 JSB 反馈 + 双宿主实例 (arms_host /
torso_host) + EEB。只加载本批宿主及 JSB/EEB; 旧 js_arms/js_torso/WBC/CM/JTC
不认领本批资源。只回环模拟, 不启动真机链 (实机 bus4 模式未知 = 拒开)。

用法:
  ros2 launch unistackbot_bringup d3_b_debug.launch.py robot:=mos_p20
  ros2 launch unistackbot_bringup d3_b_debug.launch.py robot:=mos_p20 hosts:=false   # 反馈链先行

参数:
  robot          机型 (必填; 部位目录/topology/板库存按机型资产取)
  parts          部位选择 (默认 arms,torso = 15 轴)
  parts_motion   运动授权部位 (默认 arms,torso)
  hosts          是否加载宿主实例 (默认 true; A 宿主产物未就绪时 false 可先行验证反馈链)
  fake_board     拉起 fake_board_daemon 虚拟板 (默认 true; 真机部署不拉)
  board_port / bind_port / board_ip  D3 并行 B 段端口 (板 12087 / 本地 12091; A=12086/12090)
  bus4_ctrl_word 回环模拟放开 bus4 (默认 0x04, 模拟升降经过允许运动模式);
                 实机必须 0x00 (本 launch 不提供实机配方)
  bus_hz         频率覆盖 (空 = yaml update_rate)
  supervisor     非RT诊断 (默认 true)
  backend        kinematic (默认; RViz 全链仿真——理想执行器直吃 rad, 无 UDP/FakeBoard)
                 | udp_board (FakeBoard 回环)

域: 本 launch 固定 ROS_DOMAIN_ID=42 (D3 并行 B 段; A=41), CLI 工具同域使用。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue

# D3 双终端并行约定 (执行单): B = domain 42 / 板 12087 / 本地 12091
D3_B_DOMAIN = '42'
D3_B_ASSEMBLY_DIR = '/tmp/unistackbot_d3/B/assembly'


def _launch_setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    parts = LaunchConfiguration('parts').perform(context)
    parts_motion = LaunchConfiguration('parts_motion').perform(context)
    hosts_enabled = LaunchConfiguration('hosts').perform(context) == 'true'
    fake_board = LaunchConfiguration('fake_board').perform(context) == 'true'
    backend = LaunchConfiguration('backend').perform(context)
    board_ip = LaunchConfiguration('board_ip').perform(context)
    board_port = LaunchConfiguration('board_port').perform(context)
    bind_port = LaunchConfiguration('bind_port').perform(context)
    bus4_ctrl_word = LaunchConfiguration('bus4_ctrl_word').perform(context)
    bus_hz = LaunchConfiguration('bus_hz').perform(context)
    supervisor = LaunchConfiguration('supervisor').perform(context) == 'true'

    bus4_open = bus4_ctrl_word.upper() in ('0X04', '4')
    if not bus4_open and bus4_ctrl_word.upper() not in ('0X00', '0'):
        raise RuntimeError(f"bus4_ctrl_word '{bus4_ctrl_word}' 非法 (只允许 0x04 模拟 / 0x00 拒开)")
    if backend == 'kinematic':
        fake_board = False   # kinematic 无板; fake_board 参数忽略
    if fake_board and not bus4_open:
        print('[d3_b_debug] WARN: 模拟链 bus4=拒开字, 模拟升降不会经过允许运动模式')

    bringup_share = get_package_share_directory('unistackbot_bringup')
    config_dir = os.path.join(bringup_share, 'config')

    # ── parts 装配派生 (deploy 配方单一权威; deploy_assemble 校验同源) ──
    from unistackbot_bringup.recipe_assembly import RecipeError, assemble_parts_deployment
    deploy_yaml = os.path.join(config_dir, f'{robot}_deploy.yaml')
    if not os.path.isfile(deploy_yaml):
        raise RuntimeError(f'缺部署配置: {deploy_yaml}')
    os.makedirs(D3_B_ASSEMBLY_DIR, exist_ok=True)
    try:
        a = assemble_parts_deployment(deploy_yaml, D3_B_ASSEMBLY_DIR)
    except RecipeError as e:
        raise RuntimeError(f'parts 装配失败: {e}')
    print(f"[d3_b_debug] 装配: {len(a['motion_joints'])} 命令 + {len(a['feedback_joints'])} "
          f"仅反馈 = {len(a['motion_joints']) + len(a['feedback_joints'])} 逻辑关节 "
          f"(物理板库存 {a['physical_count']} 槽); 派生 → {D3_B_ASSEMBLY_DIR}")

    # ── xacro (backend=udp_board; parts/profile_file/board_layout_file 由装配注入) ──
    desc_share = get_package_share_directory('unistackbot_description')
    xacro_path = os.path.join(desc_share, 'mobile_manipulators', robot, 'urdf', f'{robot}.urdf.xacro')
    if not os.path.isfile(xacro_path):
        raise RuntimeError(f'缺机型 xacro: {xacro_path}')
    from launch.substitutions import Command, FindExecutable
    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ', xacro_path,
        ' use_ros2_control:=true',
        ' use_world:=true',
        ' backend:=', backend,
        ' board_ip:=', board_ip,
        ' board_port:=', board_port,
        ' bind_port:=', bind_port,
        ' bus4_ctrl_word:=', bus4_ctrl_word,
        ' parts:=', parts,
        ' parts_motion:=', parts_motion,
        ' profile_file:=', a['derived']['profile'] or '',
        ' board_layout_file:=', a['paths']['board_layout'],
    ])

    # ── 宿主实例参数 (A 宿主参数映射清单的唯一消费映射点) ──
    # 字段 → AlgorithmConfig 对应: algorithm=pluginlib 标识 / command_resources=
    # command_resources / observation_bindings=observation_bindings / dt_s=dt_s /
    # model_path/private_config_path 同名。宿主键名如有出入, 只改本函数。
    def build_host_params():
        params = {}
        torso_joints = a['torso_joints'] or [j for j in a['motion_joints'] if j not in _ARM_JOINTS]
        arms_joints = [j for j in a['motion_joints'] if j in _ARM_JOINTS]
        # 双臂宿主: arm_controller_adapter (vendor 模型/配置资产 = MOS_ARM_PREFIX 安装位)
        mos_prefix = os.environ.get('MOS_ARM_PREFIX', '')
        if hosts_enabled and not mos_prefix:
            raise RuntimeError('hosts:=true 需 MOS_ARM_PREFIX 环境变量 (arm_controller_adapter '
                               'vendor 模型/配置安装前缀); A 宿主产物未就绪时用 hosts:=false 先行验证反馈链')
        params['arms_host'] = {
            'ros__parameters': {
                'algorithm': 'arm_controller_adapter',
                'command_resources': arms_joints,
                'dt_s': 0.002,
                'end_frames': ['left_end_link', 'right_end_link'],
                'model_path': os.path.join(mos_prefix, 'config', 'arm_controller', 'mos_p20.urdf') if mos_prefix else '',
                'private_config_path': os.path.join(mos_prefix, 'config', 'arm_controller', 'mos_p20.yaml') if mos_prefix else '',
                'observation_bindings': _bindings_yaml(a, arms_joints, include_all_motion_obs=True),
            },
        }
        # 腰宿主: joint_position_adapter (B 本批交付; 配置 = 装配派生)
        params['torso_host'] = {
            'ros__parameters': {
                'algorithm': 'joint_position_adapter',
                'command_resources': torso_joints,
                'dt_s': 0.002,
                'private_config_path': a['derived']['torso_algorithm'] or '',
                'observation_bindings': _bindings_yaml(a, torso_joints),
            },
        }
        return params

    cm_parameters = [
        {'robot_description': ParameterValue(robot_description_content, value_type=str)},
        os.path.join(config_dir, f'{robot}_d3_controllers.yaml'),
    ]
    # 健康伴生 = UDP 配方专属 (feedback_valid 接口仅 RobotSystem 导出; D2-R4 修2)
    if backend == 'udp_board':
        cm_parameters.append({'joint_state_broadcaster.ros__parameters.publish_feedback_health': True,
                              'ee_state_broadcaster.ros__parameters.publish_feedback_health': True})
    # 宿主参数走**独立 params 文件** (yaml.safe_dump): launch dict 直传会把列表序列化成
    # !!python/tuple, CM 的 rcl yaml 解析器在首个 tuple 行中断整个文件 (实测:
    # algorithm 之后全部丢失)——文件路径交 CM, 列表保持标准序列。
    import yaml as _yaml
    host_params_path = os.path.join(D3_B_ASSEMBLY_DIR, 'host_params.yaml')
    os.makedirs(D3_B_ASSEMBLY_DIR, exist_ok=True)
    with open(host_params_path, 'w') as f:
        _yaml.safe_dump(build_host_params(), f, default_flow_style=False, sort_keys=False)
    cm_parameters.append(host_params_path)
    if bus_hz:
        cm_parameters.append({'update_rate': int(bus_hz)})

    # M1 调试可视化: RSP (TF 树) + RViz2 (RobotModel; 用户要求仿真链带可视化)
    nodes_rsp_rviz = []
    if LaunchConfiguration('use_rviz').perform(context) == 'true':
        nodes_rsp_rviz.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(robot_description_content, value_type=str)},
                        {'use_sim_time': False}],
            output='screen',
        ))
        nodes_rsp_rviz.append(Node(
            package='unistackbot_bringup',
            executable='joint_states_gap_filler.py',
            parameters=[{'instrumented_joints': a['motion_joints']}],   # 装配派生真值表
            output='screen',
        ))
        nodes_rsp_rviz.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(get_package_share_directory('unistackbot_description'),
                                          'config', 'rviz.rviz')],
            output='screen',
        ))

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=cm_parameters,
        output='screen',
    )
    nodes = [ros2_control_node] + nodes_rsp_rviz
    if fake_board:
        nodes.append(ExecuteProcess(
            cmd=['ros2', 'run', 'unistackbot_udp_board', 'fake_board_daemon',
                 board_port, 'init_nonzero'],
            output='screen',
        ))
    if supervisor:
        nodes.append(Node(
            package='unistackbot_bringup',
            executable='supervisor_node',
            output='screen',
        ))

    # spawner: 激活组单进程 (官方 example_13 模式; 竞态防御见 control.launch 同款注记)。
    # hosts:=false = 反馈链先行 (装配/接口集合/腰插件离线调用不依赖宿主产物)。
    spawner_list = ['joint_state_broadcaster', 'ee_state_broadcaster']
    if hosts_enabled:
        spawner_list += ['arms_host', 'torso_host']
    spawners = [Node(
        package='controller_manager',
        executable='spawner',
        arguments=spawner_list + [
            '--controller-manager', '/controller_manager',
            '--service-call-timeout', '30'],
        output='screen',
    )]
    return nodes + [TimerAction(period=2.0, actions=spawners)]


# 机型资产: 臂关节名单 (torso = 其余运动轴; 目录权威仍是 parts/topology, 此表仅用于
# 把派生运动轴分成臂/躯干两组宿主认领——不新增解析器, 仅供本 launch 分组)
_ARM_JOINTS = frozenset([
    'left_shoulder_pitch_joint', 'left_shoulder_roll_joint', 'left_shoulder_yaw_joint',
    'left_elbow_pitch_joint', 'left_wrist_yaw_joint', 'left_wrist_roll_joint',
    'left_wrist_pitch_joint',
    'right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
    'right_elbow_pitch_joint', 'right_wrist_yaw_joint', 'right_wrist_roll_joint',
    'right_wrist_pitch_joint',
])


def _bindings_yaml(assembly, joints, include_all_motion_obs=False):
    """派生绑定表 → 宿主参数 (resource/kind/unit 平行数组; AlgorithmConfig.observation_bindings
    的宿主侧装配面)。A 映射清单如有出入只改本函数。
    include_all_motion_obs: 臂宿主参数——臂适配器必需腰实测 (observation dependency),
    绑定含全部运动轴观测 (腰只读, 腰命令唯一写者仍是 torso_host)。"""
    if include_all_motion_obs:
        rows = list(assembly['bindings'])
    else:
        rows = [b for b in assembly['bindings'] if b['resource'] in joints]
    return {
        'resource': [b['resource'] for b in rows],
        'kind': [b['kind'] for b in rows],
        'unit': [b['unit'] for b in rows],
    }


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', D3_B_DOMAIN),
        DeclareLaunchArgument('robot', description='机型名 (必填)'),
    DeclareLaunchArgument('backend', default_value='kinematic',
                          description='kinematic (RViz 全链仿真, 默认) | udp_board (FakeBoard)'),
        DeclareLaunchArgument('parts', default_value='arms,torso',
                              description='部位选择 (deploy/2 同语义; 逗号分隔)'),
        DeclareLaunchArgument('parts_motion', default_value='arms,torso',
                              description='运动授权部位 (逗号分隔)'),
        DeclareLaunchArgument('hosts', default_value='true',
                              description='加载宿主实例 (A 产物未就绪时 false = 反馈链先行)'),
        DeclareLaunchArgument('fake_board', default_value='true',
                              description='拉起 fake_board_daemon 虚拟板 (真机部署不拉)'),
        DeclareLaunchArgument('board_ip', default_value='127.0.0.1'),
        DeclareLaunchArgument('board_port', default_value='12087',
                              description='D3 并行 B 段板端口 (A=12086)'),
        DeclareLaunchArgument('bind_port', default_value='12091',
                              description='D3 并行 B 段本地端口 (A=12090)'),
        DeclareLaunchArgument('bus4_ctrl_word', default_value='0x04',
                              description='bus4 模式字: 仅回环模拟放开 (0x04); 实机必须 0x00'),
        DeclareLaunchArgument('bus_hz', default_value='',
                              description='总线/CM 频率覆盖 (Hz); 空 = yaml update_rate'),
        DeclareLaunchArgument('supervisor', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='启动 RViz2 + robot_state_publisher (M1 调试可视化)'),
        OpaqueFunction(function=_launch_setup),
    ])
