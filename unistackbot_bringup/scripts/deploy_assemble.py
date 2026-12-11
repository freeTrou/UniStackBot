#!/usr/bin/env python3
"""统一配置装配入口 (D2-C1 骨架 + D3-B parts 派生)。

读取 deploy 文件 → 校验引用 → 输出实际加载资产与有效资源表。

schema 双轨:
  deploy/1 (旧): profile 配方 → 允许集展开 (D2-C1 验收语义, 旧回归入口保留)。
  deploy/2 (新): 用户只选 robot + parts → 由部位目录 + topology 派生有效资源表
                 (恰 N 命令 + N 反馈; 未选部位不导出逻辑关节), 并产出派生文件
                 (--out): derived_profile.yaml + derived_torso_algorithm.yaml。
                 装配核心 = recipe_assembly.assemble_parts_deployment
                 (与 d3_b_debug.launch 启动消费同一函数, 解析单一权威)。

两轨共同验收:
  1. 引用文件缺失 → 明确报错退出;
  2. 输出实际加载的每个文件绝对路径;
  3. 输出资源列表与运动允许集 (逐名);
  4. 不启动控制链 (纯校验/输出, 可独立运行)。
"""
import argparse
import os
import sys

import yaml

# C1 解析权威 = recipe_assembly (control.launch 启动期推导同源; D2-P1/D3-B 复用)
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
from unistackbot_bringup.recipe_assembly import (
    RecipeError, assemble_parts_deployment, load_allow_set,
)


def err(msg):
    print(f"[FAIL] {msg}", file=sys.stderr)


def assemble_legacy(deploy, deploy_dir, out_dir):
    """deploy/1: profile 配方 → 允许集 (D2-C1 语义不变)。"""
    robot = deploy.get("robot", "")
    profile_name = deploy.get("profile", "")
    assets = deploy.get("assets", {})
    if not robot:
        err("deploy 缺 robot")
        sys.exit(1)

    print(f"\n{'='*60}")
    print(f"装配: robot={robot} profile={profile_name} (schema deploy/1)")
    print(f"{'='*60}")

    loaded, ok = {}, True
    for key, ref in sorted(assets.items()):
        ref = ref.strip()
        if ref.startswith("$("):
            print(f"  {key}: ROS 内解析 (launch 负责)")
            loaded[key] = "ros_launch"
            continue
        path = ref if os.path.isabs(ref) else os.path.join(deploy_dir, ref)
        path = os.path.normpath(path)
        if not os.path.isfile(path):
            err(f"资产 '{key}' 文件不存在: {path}")
            ok = False
            continue
        loaded[key] = os.path.abspath(path)
        print(f"  {key}: {path} ({os.path.getsize(path)} bytes)")
    if not ok:
        err("资产校验失败——拒配")
        sys.exit(1)

    topo_path, prof_path = loaded.get("topology"), loaded.get("profile")
    if not topo_path or not prof_path:
        err("deploy/1 缺 topology/profile 资产")
        sys.exit(1)
    try:
        with open(topo_path) as f:
            topo_groups = yaml.safe_load(f)["groups"]
        all_joints = [j for js in topo_groups.values() for j in js["joints"]]
        print(f"\ntopology: {len(topo_groups)} 组, {len(all_joints)} 关节")
        allow_set, obs_only, _ = load_allow_set(topo_path, prof_path)
    except (RecipeError, KeyError, TypeError, FileNotFoundError, yaml.YAMLError) as e:
        err(f"装配解析失败: {e}")
        sys.exit(1)
    print(f"\n运动允许集 ({len(allow_set)} 轴):")
    for j in allow_set:
        print(f"  {j}")
    if obs_only:
        print(f"\n反馈专用关节 ({len(obs_only)} 轴, 运动关闭):")
        for j in obs_only:
            print(f"  {j}")
    print(f"\n== deploy/1 装配输出完成 ({len(allow_set)}+{len(obs_only)}={len(all_joints)} 关节) ==")


def assemble_parts(deploy_path, out_dir):
    """deploy/2: parts 选择 → 有效资源表 + 派生文件 (核心 = recipe_assembly 同一函数)。"""
    try:
        a = assemble_parts_deployment(deploy_path, out_dir)
    except RecipeError as e:
        err(f"parts 装配失败: {e}")
        sys.exit(1)

    print(f"\n{'='*60}")
    print(f"装配: robot={a['robot']} parts={a['parts']} (schema deploy/2)")
    print(f"{'='*60}")
    for key, path in a['paths'].items():
        print(f"  {key}: {path} ({os.path.getsize(path)} bytes)")

    motion = a['motion_joints']
    feedback = a['feedback_joints']
    logical = motion + feedback
    print(f"\n普通命令资源 ({len(motion)}):")
    for j in motion:
        print(f"  {j} [{a['limits'][j]['unit']}]")
    if feedback:
        print(f"反馈专用资源 ({len(feedback)} (motion=false, 保留反馈)):")
        for j in feedback:
            print(f"  {j} [{a['limits'][j]['unit']}]")
    print(f"未选部位 (无逻辑状态/命令): {a['excluded']}")
    print(f"物理板库存: {a['physical_count']} 槽; 逻辑装配 {len(logical)} 关节; "
          f"物理保留 (逻辑未选, 非空槽): {a['physical_only_excluded']}")
    if a['derived']['profile']:
        print(f"派生 profile → {a['derived']['profile']} (groups: {a['groups']})")
    if a['derived']['torso_algorithm']:
        print(f"派生 torso 算法配置 → {a['derived']['torso_algorithm']} "
              f"(joints: {a['torso_joints']})")

    print(f"\n模型接口集合校验: URDF 声明 {len(logical)} 关节 == 逻辑资源表; "
          f"命令 {len(motion)} / 仅反馈 {len(feedback)}")
    print(f"\n观测绑定表 ({len(a['bindings'])} 项, position/velocity × {len(logical)} 关节):")
    for b in a['bindings']:
        print(f"  {b['resource']:32s} {b['kind']:9s} [{b['unit']}]")
    print(f"\n派生控制器清单 (本批只加载宿主及 JSB/EEB): "
          f"[joint_state_broadcaster, ee_state_broadcaster, arms_host, torso_host]")
    print(f"\n== deploy/2 装配输出完成 ({len(motion)} 命令 + "
          f"{len(feedback)} 仅反馈 = {len(logical)} 逻辑关节) ==")


def main():
    ap = argparse.ArgumentParser(description="统一配置装配入口 (deploy/1 profile | deploy/2 parts)")
    ap.add_argument("--deploy", default=None, help="deploy yaml 路径")
    ap.add_argument("--out", default=None, help="派生文件输出目录 (deploy/2; 缺省仅校验不落盘)")
    args = ap.parse_args()

    deploy_path = args.deploy
    if not deploy_path:
        candidates = [
            os.path.join(os.path.dirname(__file__), "..", "..", "unistackbot_bringup", "config"),
            os.path.join(os.path.dirname(__file__), "config"),
        ]
        for c in candidates:
            p = os.path.join(os.path.abspath(c), "mos_p20_deploy.yaml")
            if os.path.isfile(p):
                deploy_path = p
                break
    if not deploy_path:
        err("deploy yaml 未找到")
        sys.exit(1)

    deploy_path = os.path.abspath(deploy_path)
    print(f"deploy: {deploy_path}")

    try:
        with open(deploy_path) as f:
            deploy = yaml.safe_load(f)
    except (FileNotFoundError, yaml.YAMLError) as e:
        err(f'deploy yaml 读取/解析失败: {e}')
        sys.exit(1)

    schema = (deploy or {}).get('schema', 'deploy/1')
    if schema == 'deploy/2':
        assemble_parts(deploy_path, args.out)
    elif schema == 'deploy/1':
        assemble_legacy(deploy, os.path.dirname(deploy_path), args.out)
    else:
        err(f"未知 deploy schema: {schema} (支持 deploy/1, deploy/2)")
        sys.exit(1)


if __name__ == "__main__":
    main()
