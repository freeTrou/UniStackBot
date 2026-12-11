"""D2-P1 配方→资源解析 (C1 解析的共享模块)。

topology(组定义) + profile(组名引用) 的展开逻辑只有这一份——消费方 =
deploy_assemble.py (离线装配校验, D2-C1) 与 control.launch.py (启动期 JS 推导,
D2-P1)。schema: topology/1 + profile/1。

D3-B 增量: parts 部位选择 (deploy/2) → 有效资源表派生 (部位目录 parts/1 +
topology 组引用)。旧 profile 路径不变; parts 派生与 profile 展开共用 topology
权威, 消费方同上 + d3_b_debug.launch.py。
"""
import os

import yaml


class RecipeError(Exception):
    """配方解析失败 (调用方 fail-fast, 列原因)。"""


def load_topology_groups(topo_path):
    """topology yaml → {组名: [关节名]}; 缺文件/缺 groups = RecipeError。"""
    if not os.path.isfile(topo_path):
        raise RecipeError(f'topology 文件不存在: {topo_path}')
    with open(topo_path) as f:
        topo = yaml.safe_load(f)
    if not topo or not topo.get('groups'):
        raise RecipeError(f'topology 缺 groups: {topo_path}')
    groups = {}
    for gname, gdata in topo['groups'].items():
        groups[gname] = list(gdata.get('joints', []))
    return groups


def load_allow_set(topo_path, prof_path):
    """展开 profile 引用的组 → (allow_set, obs_only, profile_name)。

    校验同 deploy_assemble (反向校验 ①): profile 引用未知组 = RecipeError;
    允许集空 = RecipeError。obs_only = topology 全集 − 允许集 (反馈不随权限关闭)。
    """
    if not os.path.isfile(prof_path):
        raise RecipeError(f'profile 文件不存在: {prof_path}')
    with open(prof_path) as f:
        prof = yaml.safe_load(f)
    prof_name = (prof or {}).get('profile', '')
    groups = prof.get('motion_allow', {}).get('groups') if prof else None
    if not groups:
        raise RecipeError(f"profile '{prof_path}' 缺 motion_allow.groups")
    topo_groups = load_topology_groups(topo_path)
    allow = []
    for gname in groups:
        if gname not in topo_groups:
            raise RecipeError(f"profile 引用未知组 '{gname}' (topology 未定义)")
        allow.extend(topo_groups[gname])
    allow = list(dict.fromkeys(allow))   # 去重保序
    if not allow:
        raise RecipeError(f"profile '{prof_name}' 允许集为空")
    all_joints = [j for js in topo_groups.values() for j in js]
    obs_only = [j for j in all_joints if j not in allow]
    return allow, obs_only, prof_name


def load_parts_catalog(catalog_path):
    """parts 目录 yaml → {部位名: {groups: [...], physical_only: bool}}。

    缺文件/缺 parts = RecipeError; 条目缺 groups 键 = RecipeError (机型资产残缺
    明确报错, 不猜)。physical_only 部位 (如底盘) 无逻辑运动通道。
    """
    if not os.path.isfile(catalog_path):
        raise RecipeError(f'parts 目录文件不存在: {catalog_path}')
    with open(catalog_path) as f:
        catalog = yaml.safe_load(f)
    parts = (catalog or {}).get('parts')
    if not parts:
        raise RecipeError(f"parts 目录 '{catalog_path}' 缺 parts")
    out = {}
    for pname, pdata in parts.items():
        if not isinstance(pdata, dict) or 'groups' not in pdata:
            raise RecipeError(f"parts 目录条目 '{pname}' 缺 groups: {catalog_path}")
        out[pname] = {
            'groups': list(pdata.get('groups', [])),
            'physical_only': bool(pdata.get('physical_only', False)),
        }
    return out


def load_board_layout(layout_path):
    """板库存 yaml → {关节名: 槽位字段 dict} (物理整板库存; 校验文件级唯一性)。

    缺文件/缺 joints = RecipeError; 关节重名 = RecipeError。槽位字段 kind/bus/motor
    必填, direction/rx_extra_sign/pcl_kp/pcl_kd 缺省与 parseJointSlot 同默认
    (1/1/0/0), 供与 URDF slot param 对账。
    """
    if not os.path.isfile(layout_path):
        raise RecipeError(f'板库存文件不存在: {layout_path}')
    with open(layout_path) as f:
        layout = yaml.safe_load(f)
    joints = (layout or {}).get('joints')
    if not joints:
        raise RecipeError(f"板库存 '{layout_path}' 缺 joints")
    table = {}
    for j in joints:
        name = (j or {}).get('name', '')
        if not name:
            raise RecipeError(f"板库存 '{layout_path}' 存在缺 name 条目")
        if name in table:
            raise RecipeError(f"板库存 '{layout_path}' 关节重名: {name}")
        for key in ('kind', 'bus', 'motor'):
            if key not in j:
                raise RecipeError(f"板库存条目 '{name}' 缺 {key}: {layout_path}")
        table[name] = {
            'kind': str(j['kind']),
            'bus': int(j['bus']),
            'motor': int(j['motor']),
            'direction': float(j.get('direction', 1)),
            'rx_extra_sign': float(j.get('rx_extra_sign', 1)),
            'pcl_kp': float(j.get('pcl_kp', 0)),
            'pcl_kd': float(j.get('pcl_kd', 0)),
        }
    return table


def derive_parts_resources(catalog, parts_select, topo_groups):
    """deploy/2 parts 选择 + 部位目录 + topology 组定义 → 有效资源表。

    返回 dict:
      motion_joints   普通命令资源 (有序: 目录声明部位序 → 组序 → topology 组内序)
      feedback_joints 已选 motion=false 部位的反馈专用关节 (同序规则)
      groups          已选部位引用的组名 (有序; 派生 profile 的 motion_allow.groups)
      excluded        未选部位名
    校验 (全部 RecipeError):
      未知部位 / physical_only 部位 motion=true / 组不在 topology / 组跨部位重复。
    """
    if not parts_select:
        raise RecipeError('deploy/2 缺 parts 选择 (至少一个部位)')
    topo_group_index = {g: js for g, js in topo_groups.items()}
    motion, feedback, groups, excluded = [], [], [], []
    used_groups = set()
    for pname, sel in parts_select.items():
        if pname not in catalog:
            raise RecipeError(f"parts 未知部位 '{pname}' (部位目录未定义: {sorted(catalog)})")
        info = catalog[pname]
        motion_flag = bool((sel or {}).get('motion', False))
        if motion_flag and info['physical_only']:
            raise RecipeError(f"部位 '{pname}' 为 physical_only (无逻辑运动通道资产), motion=true 拒")
        for gname in info['groups']:
            if gname not in topo_group_index:
                raise RecipeError(f"部位 '{pname}' 引用未知组 '{gname}' (topology 未定义)")
            if gname in used_groups:
                raise RecipeError(f"组 '{gname}' 被多个已选部位引用 (拥有权不明): {pname}")
            used_groups.add(gname)
            groups.append(gname)
            bucket = motion if motion_flag else feedback
            for jname in topo_group_index[gname]:
                if jname in motion or jname in feedback:
                    raise RecipeError(f"关节 '{jname}' 被重复装配 (组 '{gname}')")
                bucket.append(jname)
        if not info['groups'] and not info['physical_only']:
            raise RecipeError(f"部位 '{pname}' 无组引用且非 physical_only (装配结果为空)")
    for pname in catalog:
        if pname not in parts_select:
            excluded.append(pname)
    return {
        'motion_joints': motion,
        'feedback_joints': feedback,
        'groups': groups,
        'excluded': excluded,
    }


def js_instances_from_controllers_yaml(controllers_yaml_path):
    """controllers yaml → {实例名: [认领关节]} (type 含 JointStreamController 的实例)。"""
    with open(controllers_yaml_path) as f:
        cfg = yaml.safe_load(f)
    cm = (cfg or {}).get('controller_manager', {}).get('ros__parameters', {})
    instances = {}
    for name, block in cm.items():
        if isinstance(block, dict) and 'JointStreamController' in str(block.get('type', '')):
            params = (cfg or {}).get(name, {}).get('ros__parameters', {})
            instances[name] = list(params.get('joints', []))
    return instances


# ══════════════ D3-B: parts 部署装配核心 (deploy_assemble 与 d3_b_debug.launch 同源) ══════════════

def expand_model_xacro(model_path, xacro_args):
    """xacro CLI 展开 → URDF 字符串 (接口集合校验 + 限位派生的事实来源)。"""
    import subprocess
    cmd = ['xacro', model_path]
    for k, v in (xacro_args or {}).items():
        cmd += [f'{k}:={v}']
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    if proc.returncode != 0:
        raise RecipeError(f'xacro 展开失败 ({" ".join(cmd)}):\n{proc.stderr.strip()}')
    return proc.stdout


def parse_ros2_control_joints(urdf_xml):
    """展开 URDF → {关节名: {command/state/params}} (ros2_control 块; 校验/派生共用)。"""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(urdf_xml)
    block = root.find('ros2_control')
    if block is None:
        raise RecipeError('展开 URDF 缺 ros2_control 块')
    joints = {}
    for j in block.findall('joint'):
        name = j.get('name', '')
        entry = {'command': [], 'state': [], 'params': {}}
        for ci in j.findall('command_interface'):
            entry['command'].append(ci.get('name', ''))
        for si in j.findall('state_interface'):
            entry['state'].append(si.get('name', ''))
        for p in j.findall('param'):
            entry['params'][p.get('name', '')] = (p.text or '').strip()
        joints[name] = entry
    return joints


def _resolve_asset(ref, deploy_dir):
    """资产引用 → 绝对路径; $(find pkg)/... 经 ament_index 解析, 其余相对 deploy 目录。"""
    import re
    ref = ref.strip()
    m = re.match(r'^\$\(\s*find\s+([^)\s]+)\s*\)(.*)$', ref)
    if m:
        pkg, rest = m.group(1), m.group(2).lstrip('/')
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory(pkg)
        except Exception:
            raise RecipeError(f'$(find {pkg}) 无法解析 (需 ROS 环境): {ref}')
        return os.path.join(share, rest) if rest else share
    if not os.path.isabs(ref):
        ref = os.path.join(deploy_dir, ref)
    return os.path.normpath(ref)


def assemble_parts_deployment(deploy_path, out_dir=None):
    """deploy/2 → 有效资源表 + 派生产物 (装配唯一权威; deploy_assemble 校验与
    d3_b_debug.launch 启动消费同一函数)。

    返回 dict: robot/parts/motion_joints/feedback_joints/groups/excluded/limits/
    bindings (position+velocity 逐资源)/urdf (展开字符串)/paths {profile, torso_algorithm,
    board_layout, model, controllers}/xacro_args (已注入 parts/profile_file/board_layout_file)。
    out_dir 给定时落盘: derived_profile.yaml + derived_torso_algorithm.yaml。
    """
    with open(deploy_path) as f:
        deploy = yaml.safe_load(f)
    if (deploy or {}).get('schema') != 'deploy/2':
        raise RecipeError(f"deploy schema 非 deploy/2: {deploy_path}")
    deploy_dir = os.path.dirname(os.path.abspath(deploy_path))
    robot = deploy.get('robot', '')
    parts_select = deploy.get('parts', {}) or {}
    assets = deploy.get('assets', {})
    xacro_args = dict(deploy.get('xacro_args', {}) or {})
    if not robot:
        raise RecipeError('deploy 缺 robot')
    for required in ('parts_catalog', 'topology', 'board_layout', 'model'):
        if required not in assets:
            raise RecipeError(f"deploy/2 缺必需资产 '{required}'")

    paths = {key: _resolve_asset(ref, deploy_dir) for key, ref in assets.items()}
    for key, p in paths.items():
        if not os.path.isfile(p):
            raise RecipeError(f"资产 '{key}' 文件不存在: {p}")

    topo_groups = load_topology_groups(paths['topology'])
    catalog = load_parts_catalog(paths['parts_catalog'])
    assembly = derive_parts_resources(catalog, parts_select, topo_groups)
    motion = assembly['motion_joints']
    feedback = assembly['feedback_joints']
    logical = motion + feedback

    phys = load_board_layout(paths['board_layout'])
    missing = [j for j in logical if j not in phys]
    if missing:
        raise RecipeError(f'逻辑关节不在物理板库存中: {missing}')

    profile_path = None
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        profile_path = os.path.join(out_dir, 'derived_profile.yaml')
        with open(profile_path, 'w') as f:
            yaml.safe_dump({
                'schema': 'profile/1',
                'profile': 'derived_' + '_'.join(parts_select),
                'motion_allow': {'groups': assembly['groups']},
                'observation_allow': 'all_installed',
                'derived_from': {'deploy': os.path.abspath(deploy_path), 'parts': parts_select},
            }, f, sort_keys=False, allow_unicode=True)

    xacro_args.setdefault('parts', ','.join(parts_select))
    xacro_args.setdefault('parts_motion', ','.join(
        p for p, s in parts_select.items() if (s or {}).get('motion', False)))
    if profile_path:
        xacro_args.setdefault('profile_file', profile_path)
    xacro_args.setdefault('board_layout_file', paths['board_layout'])

    urdf_xml = expand_model_xacro(paths['model'], xacro_args)
    urdf_joints = parse_ros2_control_joints(urdf_xml)
    declared = set(urdf_joints)
    expect = set(logical)
    if declared != expect:
        raise RecipeError(
            f"展开 URDF ros2_control 关节集合 != 逻辑资源表: 多声明={sorted(declared - expect)} "
            f"缺声明={sorted(expect - declared)}")
    bad_cmd = [j for j in motion if 'position' not in urdf_joints[j]['command']]
    if bad_cmd:
        raise RecipeError(f'motion=true 关节缺 position command_interface: {bad_cmd}')
    extra_cmd = [j for j in feedback if urdf_joints[j]['command']]
    if extra_cmd:
        raise RecipeError(f'motion=false 关节不应有 command_interface: {extra_cmd}')

    # 关节单位 + 限位派生 (单位随关节类型, 不写死)
    import xml.etree.ElementTree as ET
    root = ET.fromstring(urdf_xml)
    # URDF 关节类型 = <joint type="..."> 属性 (无 <type> 子元素; 实测踩坑)
    jtypes = {j.get('name'): (j.get('type') or '') for j in root.findall('joint')}
    limits = {}
    for name in logical:
        p = urdf_joints[name]['params']
        jtype = jtypes.get(name, '')
        if jtype == 'prismatic':
            unit = 'metre'
        elif jtype in ('revolute', 'continuous'):
            unit = 'rad'
        else:
            raise RecipeError(f"关节 '{name}' 类型 '{jtype}' 不在单位词表 (prismatic/revolute/continuous)")
        vals = {
            'unit': unit,
            'min': float(p.get('min', 'nan')),
            'max': float(p.get('max', 'nan')),
            'max_velocity': float(p.get('max_velocity', 'nan')),
        }
        if any(v != v for v in vals.values()):
            raise RecipeError(f"关节 '{name}' URDF 漏 min/max/max_velocity param: {vals}")
        limits[name] = vals

    # 派生 torso 算法配置 (URDF 限位 + 机型 OTG 资产; 位置/速度不复制)
    torso_algorithm_path = None
    torso_joints = []
    if 'torso' in parts_select and catalog.get('torso', {}).get('groups'):
        torso_joints = [j for j in motion
                        if j in {x for g in catalog['torso']['groups'] for x in topo_groups[g]}]
        otg = {}
        if 'torso_algorithm' in paths:
            with open(paths['torso_algorithm']) as f:
                otg = (yaml.safe_load(f) or {}).get('otg', {}) or {}
        for key in ('max_acceleration', 'max_jerk'):
            if key not in otg:
                raise RecipeError(f"torso 算法资产缺 otg.{key} (机型资产必填, 无默认): {paths.get('torso_algorithm')}")
        if out_dir:
            torso_algorithm_path = os.path.join(out_dir, 'derived_torso_algorithm.yaml')
            with open(torso_algorithm_path, 'w') as f:
                yaml.safe_dump({
                    'schema': 'joint_position_algorithm/1',
                    'joints': {j: limits[j] for j in torso_joints},
                    'otg': otg,
                }, f, sort_keys=False, allow_unicode=True)

    bindings = []
    for j in logical:
        bindings.append({'resource': j, 'kind': 'position', 'unit': limits[j]['unit']})
        bindings.append({'resource': j, 'kind': 'velocity',
                         'unit': 'metre_per_s' if limits[j]['unit'] == 'metre' else 'rad_per_s'})

    return {
        'robot': robot,
        'parts': parts_select,
        'motion_joints': motion,
        'feedback_joints': feedback,
        'groups': assembly['groups'],
        'excluded': assembly['excluded'],
        'physical_only_excluded': [j for j in phys if j not in logical],
        'physical_count': len(phys),
        'limits': limits,
        'torso_joints': torso_joints,
        'bindings': bindings,
        'urdf': urdf_xml,
        'paths': paths,
        'xacro_args': xacro_args,
        'derived': {'profile': profile_path, 'torso_algorithm': torso_algorithm_path},
    }


def derive_js_controllers(instances, allow_set):
    """权限推导: 实例认领关节全部 ⊆ 允许集才启动 (claims 与权限一致)。

    返回 (启动列表, 跳过原因 {实例名: 原因})。joints 为空的实例 = 认领全集,
    无法用允许集校验 → 不推导 (跳过, conservative: 不因漏配而多授权)。
    """
    allow = set(allow_set)
    started, skipped = [], {}
    for name in instances:
        joints = instances[name]
        if not joints:
            skipped[name] = 'joints 空 (认领全集), 允许集无法校验'
        elif set(joints) <= allow:
            started.append(name)
        else:
            outside = [j for j in joints if j not in allow]
            skipped[name] = f'认领超出允许集: {outside}'
    return started, skipped
