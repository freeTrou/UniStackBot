import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context):
    use_rviz = LaunchConfiguration('use_rviz').perform(context) == 'true'
    robot = LaunchConfiguration('robot').perform(context)
    bus_hz = LaunchConfiguration('bus_hz').perform(context)

    desc_share = get_package_share_directory('unistackbot_description')
    # 形态分类目录 (2026-10-14 资产分类: arms/mobile_manipulators/humanoids);
    # 机型发现 = 各类别下 glob, 无 robot→类别映射 (映射表 = 第二份要维护的硬编码)
    CATEGORIES = ('arms', 'mobile_manipulators', 'humanoids')
    def find_robot_dir(desc_share, robot):
        for cat in CATEGORIES:
            d = os.path.join(desc_share, cat, robot)
            if os.path.isdir(d):
                return d
        return None

    robot_dir = find_robot_dir(desc_share, robot)
    # 配置包: 框架机型住 bringup; 产品域机型 (2026-10-30 起) 按 <robot>_description 命名约定自带
    config_pkg = 'unistackbot_bringup'
    if robot_dir is None:
        # 产品域机型回退: 包名约定 <robot>_description, 自带 urdf/ 与 config/ (新机型=新包, 框架零改动)
        try:
            pshare = get_package_share_directory(f'{robot}_description')
        except Exception:
            pshare = None
        if pshare and os.path.isfile(os.path.join(pshare, 'urdf', f'{robot}.urdf.xacro')):
            robot_dir = pshare
            config_pkg = f'{robot}_description'
    if robot_dir is None:
        available = sorted(r for cat in CATEGORIES for r in os.listdir(os.path.join(desc_share, cat))
                           if os.path.isfile(os.path.join(desc_share, cat, r, 'urdf', f'{r}.urdf.xacro')))
        raise RuntimeError(f'未知机型 {robot!r}: 框架类别目录与 <robot>_description 包约定下均无。可用机型: {available}')
    config_pkg = LaunchConfiguration('config_package').perform(context) or config_pkg
    xacro_path = os.path.join(robot_dir, 'urdf', f'{robot}.urdf.xacro')

    # 显式错误流: 机型不存在时报错并列出可用项, 不让 launch 深处崩一个难懂的面板
    arms_root = os.path.join(desc_share, 'arms')
    if not os.path.isfile(xacro_path):
        available = sorted(d for d in os.listdir(arms_root)
                           if os.path.isfile(os.path.join(arms_root, d, 'urdf', f'{d}.urdf.xacro')))
        raise RuntimeError(f'未知机型 {robot!r}: 找不到 {xacro_path}. 可用机型: {available}')

    # backend 参数 (2026-11-01): kinematic (mock 默认) | udp_board (FakeBoard/真机)
    # board_ip/board_port/bind_port = udp_board 部署值 (非机型资产, 不进 URDF)
    backend = LaunchConfiguration('backend').perform(context)
    board_ip = LaunchConfiguration('board_ip').perform(context)
    board_port = LaunchConfiguration('board_port').perform(context)
    bind_port = LaunchConfiguration('bind_port').perform(context)
    motion_profile = LaunchConfiguration('motion_profile').perform(context)   # D2-R2: 运动配方选择

    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ', xacro_path,
        ' use_ros2_control:=true',
        ' use_world:=true',
        ' backend:=', backend,
        ' board_ip:=', board_ip,
        ' board_port:=', board_port,
        ' bind_port:=', bind_port,
        ' motion_profile:=', motion_profile,
    ])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        # ParameterValue(str) 必须: launch_ros 会把裸字符串当 YAML 解析,
        # 多行 URDF 会直接让 launch 报错
        parameters=[{'robot_description': ParameterValue(robot_description_content, value_type=str)}],
        output='screen',
    )

    # D2-R4 (修2): 健康伴生开关限定 UDP 配方 (mock 共用 yaml 默认关)
    controllers_yaml = os.path.join(
        get_package_share_directory(config_pkg),
        'config', f'{robot}_controllers.yaml',
    )
    if not os.path.isfile(controllers_yaml):
        available = sorted(f for f in os.listdir(os.path.dirname(controllers_yaml))
                           if f.endswith('_controllers.yaml'))
        raise RuntimeError(f'机型 {robot!r} 缺控制器配置: 找不到 {controllers_yaml}. 现有配置: {available}')
    # bus_hz (频率矩阵测试, 2026-09-23): 运行期覆盖 update_rate (yaml /** 通配节的
    # 单一事实源被 launch 的 -p 全局覆盖压过) —— CM RT 循环与全部控制器节点同拍切换。
    # 空 = 不覆盖, yaml 值生效。gz 链 CM 在 gz 插件进程内, 此机制不可达 (ign launch 会拒)。
    cm_parameters = [
        {'robot_description': ParameterValue(robot_description_content, value_type=str)},
        controllers_yaml,
    ]
    # D2-R4 (修2): 健康伴生开关限定 UDP 配方——独立 params 文件, backend=udp_board 才加载
    udp_health_yaml = os.path.join(get_package_share_directory('unistackbot_bringup'),
                                   'config', f'{robot}_udp_health.yaml')
    if backend == 'udp_board':
        if not os.path.isfile(udp_health_yaml):
            raise RuntimeError(f'udp_board 配方缺健康参数文件: {udp_health_yaml}')
        cm_parameters.append(udp_health_yaml)
    if bus_hz:
        cm_parameters.append({'update_rate': int(bus_hz)})

    # ── D2-P1 启动装配联动: 配方 → JS 启动列表 ──
    # 权限轴权威 = profile (udp_board: URDF 携带 motion_profile_file, RobotSystem 导出
    # 按 motion 裁剪) → JS 启动列表必须与导出一致 (认领 ⊆ 允许集)。
    # C1 解析复用 (单一解析权威 = recipe_assembly; deploy_assemble 同源)。
    # kinematic (mock 回归链) 无权限轴: auto = yaml type 发现 (verify/mujoco-gz 同款),
    # 显式列表直通 (行为不变)。js_head/js_gripper 等未授权实例不启动 (反馈仍全保留)。
    from unistackbot_bringup.recipe_assembly import (
        RecipeError, derive_js_controllers, js_instances_from_controllers_yaml,
        load_allow_set,
    )
    js_ctrls_raw = LaunchConfiguration('js_controllers').perform(context).strip()
    config_share = get_package_share_directory(config_pkg)
    topology_yaml = os.path.join(config_share, 'config', f'{robot}_topology.yaml')
    profile_yaml = os.path.join(config_share, 'config', f'{robot}_{motion_profile}_profile.yaml')
    allow_set = None
    if backend == 'udp_board':
        for asset in (topology_yaml, profile_yaml):
            if not os.path.isfile(asset):
                raise RuntimeError(f'udp_board 配方链缺配方资产: {asset}')
        try:
            allow_set, _, profile_name = load_allow_set(topology_yaml, profile_yaml)
        except RecipeError as e:
            raise RuntimeError(f'配方解析失败 ({motion_profile}): {e}')
    else:
        profile_name = motion_profile

    if js_ctrls_raw == 'auto':
        instances = js_instances_from_controllers_yaml(controllers_yaml)
        if not instances:
            raise RuntimeError(f'controllers yaml 无 JointStreamController 实例 (auto 无从推导): {controllers_yaml}')
        if allow_set is not None:
            js_ctrls, skipped = derive_js_controllers(instances, allow_set)
            print(f"[control.launch] 配方推导 (profile={profile_name}, 允许 {len(allow_set)} 轴): "
                  f"启动 {js_ctrls}" + (f"; 跳过 {skipped}" if skipped else ""))
        else:
            js_ctrls = sorted(instances)
            print(f"[control.launch] yaml type 发现: 启动 {js_ctrls}")
    else:
        js_ctrls = [s.strip() for s in js_ctrls_raw.strip('[]').split(',') if s.strip()]
        if allow_set is not None:
            # 显式覆盖过权限校验: 每个显式实例须满足 认领 ⊆ 允许集 (fail-fast, 不静默放行)
            instances = js_instances_from_controllers_yaml(controllers_yaml)
            for name in js_ctrls:
                if name not in instances:
                    continue   # 未知实例名交 spawner 报错 (非权限问题, 行为不变)
                outside = [j for j in instances[name] if j not in allow_set]
                if outside:
                    raise RuntimeError(
                        f"显式 JS 实例 '{name}' 认领超出配方 '{profile_name}' 允许集: {outside}——拒启")
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        # 同上: 裸字符串会被 launch_ros 当 YAML 解析, 必须 ParameterValue(str)
        parameters=cm_parameters,
        output='screen',
    )

    nodes = [robot_state_publisher, ros2_control_node]

    if use_rviz:
        rviz_config = PathJoinSubstitution([
            FindPackageShare('unistackbot_description'),
            'config', 'rviz.rviz',
        ])
        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ))

    # spawner 竞态防御 (2026-09-23, 官方依据 ros2_control issue #2071):
    #   根因不是"没重试"(spawner 内建 3 次, controller_manager_services.py max_attempts=3),
    #   而是 10s service-call 窗口内 CM 忙(硬件 on_init 占 executor)响应未归 → 盲目重试
    #   撞进首个请求已执行的半途状态 ("already loaded"+"no controller with this name")。
    #   官方维护者两方向: ①delay the spawners(TimerAction 2s) ②launch_utils/example_13
    #   模式 = 一个 spawner 进程传控制器列表, 收拢并发服务调用风暴。--service-call-timeout
    #   30s 让 3 次内建重试变耐心(实测疲劳机硬件 init >4s)。--controller-manager-timeout
    #   默认 0.0 已是永远等服务, 不调。RMW 层 wait 卡死无解, 由流水线 ⓪ 残留检查兜底。
    # JS 实例名 (2026-10-14 参数化; D2-P1: js_controllers='auto' = 配方/资源表推导, 见上)
    controller_spawners = [
        # 激活组: 一个 spawner 进程按序 load/configure/activate (官方 example_13 模式)
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster'] + js_ctrls +
                       ['ee_state_broadcaster',
                       '--controller-manager', '/controller_manager',
                       '--service-call-timeout', '30'],
            output='screen',
        ),
        # inactive 组: CM (switch 切换) + MoveIt 执行用 JTC (M1, 常驻 inactive 零开销)。
        # 拆两进程: Humble CM 的 type 须由 spawner -t 传入 (yaml 内 type 是更新版本行为),
        # 而 -t 对多控制器名是全局的, 会污染 CM —— 各自独立 spawner。
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['cartesian_motion_controller',
                       '--controller-manager', '/controller_manager',
                       '--service-call-timeout', '30', '--inactive'],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_trajectory_controller',
                       '--controller-manager', '/controller_manager',
                       '--service-call-timeout', '30', '--inactive',
                       '-t', 'joint_trajectory_controller/JointTrajectoryController'],
            output='screen',
        ),
    ]

    return nodes + [
        Node(
        	package='unistackbot_bringup',
        	executable='supervisor_node',
        	output='screen',
        ),
        TimerAction(period=2.0, actions=controller_spawners),
    ]


def generate_launch_description():
    return LaunchDescription([
        # DDS 跟随机器默认配置 (~/cyclonedds.xml), launch 不再覆盖
        DeclareLaunchArgument('js_controllers', default_value='auto',
                              description="JS 实例列表: 'auto' = 推导 (udp_board 按配方允许集; kinematic 按 yaml type 发现); 或显式列表 (udp_board 下过权限校验)"),
        DeclareLaunchArgument('config_package', default_value='', description='提供机型控制配置的 ROS 包'),
        DeclareLaunchArgument('robot',
                              description='机型名(必填), 对应 unistackbot_description/arms/<robot>/ 与 bringup config/<robot>_controllers.yaml'),
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='是否启动 RViz2'),
        DeclareLaunchArgument('backend', default_value='kinematic',
            description='硬件后端: kinematic (mock) | udp_board (FakeBoard/真机)'),
        DeclareLaunchArgument('board_ip', default_value='127.0.0.1',
            description='udp_board 板地址 (部署值)'),
        DeclareLaunchArgument('board_port', default_value='10086',
            description='udp_board 板端口'),
        DeclareLaunchArgument('motion_profile', default_value='arm_lift',
                              description='运动配方 (arms | arm_lift); 解析为 bringup config 文件选择'),
        DeclareLaunchArgument('bind_port', default_value='9090',
            description='udp_board 绑定接收端口'),
        DeclareLaunchArgument('bus_hz', default_value='',
                              description='总线/CM 频率覆盖 (Hz, 如 500/1000); 空=yaml update_rate 生效'),
        OpaqueFunction(function=_launch_setup),
    ])
