from pathlib import Path
import shutil
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

BRINGUP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BRINGUP))
from unistackbot_bringup.robot_config import load_robot


class RobotConfigTest(unittest.TestCase):
    def share(self, package):
        return BRINGUP.parent / package

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        shutil.copytree(BRINGUP / 'config/robots/piper', self.root, dirs_exist_ok=True)
        self.path = self.root / 'robot.yaml'
        self.spec = yaml.safe_load(self.path.read_text())

    def external(self, **kwargs):
        self.path.write_text(yaml.safe_dump(self.spec))
        return load_robot(self.share, config=str(self.path), **kwargs)

    def test_builtin_modes(self):
        for name in ('piper', 'stationlite', 'arm7_test', 'r1_pro'):
            for mode in (('single', 'split') if name in ('stationlite', 'r1_pro') else ('single',)):
                for algorithm_mode in ('internal', 'external'):
                    with self.subTest(name=name, mode=mode, algorithm_mode=algorithm_mode):
                        cfg = load_robot(self.share, robot=name, mode=mode, algorithm_mode=algorithm_mode)
                        split_count = 4 if name == 'r1_pro' else 2
                        self.assertEqual(len(cfg.active), split_count if mode == 'split' else 1)
                        for host in cfg.active:
                            params = cfg.controllers[host]['ros__parameters']
                            self.assertTrue(Path(params['private_config_path']).is_file())
                            external = algorithm_mode == 'external' or host in ('chassis_controller', 'whole_body_controller')
                            self.assertEqual(params['algorithm'], 'external_algorithm_adapter'
                                             if external else 'joint_position_adapter')

    def test_external_paths_and_precedence(self):
        self.spec['robot'] = 'custom'
        self.spec['runtime'].update(default_backend='gz', state_publish_rate_hz=87)
        self.spec['description']['real'] = str(self.root / 'hardware.xml')
        (self.root / 'hardware.xml').touch()
        self.spec['modes']['single']['internal']['overrides'] = {
            'piper_controller': {'algorithm': 'custom_plugin', 'state_publish_rate_hz': 125}}
        cfg = self.external(robot='nonexistent')
        self.assertEqual((cfg.robot, cfg.backend), ('custom', 'gz'))
        self.assertEqual(cfg.controllers['piper_controller']['ros__parameters']['state_publish_rate_hz'], 125)
        cfg = self.external(backend='real', algorithm='cli_plugin', state_publish_rate_hz='300')
        self.assertEqual(cfg.model, self.root / 'hardware.xml')
        params = cfg.controllers['piper_controller']['ros__parameters']
        self.assertEqual((params['algorithm'], params['state_publish_rate_hz']), ('cli_plugin', 300.))
        self.assertEqual(params['private_config_path'], str(self.root / 'joint_algorithm.yaml'))

    def test_package_model_in_arbitrary_morphology(self):
        model = self.root / 'humanoids' / 'lab' / 'model.urdf'
        model.parent.mkdir(parents=True)
        model.touch()
        self.spec['description']['sim'] = 'package://lab_description/humanoids/lab/model.urdf'
        self.spec['controllers_file'] = str(self.root / 'controllers.yaml')
        self.path.write_text(yaml.safe_dump(self.spec))
        def share(name):
            return self.root if name == 'lab_description' else self.share(name)
        cfg = load_robot(share, config='package://lab_description/robot.yaml')
        self.assertEqual(cfg.model, model)
        self.assertEqual(cfg.backend, 'mock')

    def test_execution(self):
        runtime = self.spec['runtime']
        runtime.update(execution_mode='inline_rt', inline_rt_budget_us=400,
                       inline_rt_overrun_policy='warn_only', inline_rt_max_consecutive_overruns=5)
        overrides = self.spec['modes']['single']['internal'].setdefault('overrides', {})
        overrides['piper_controller'] = dict(inline_rt_budget_us=500)
        params = self.external().controllers['piper_controller']['ros__parameters']
        self.assertEqual(params['execution_mode'], 'inline_rt')
        self.assertEqual(params['inline_rt_budget_us'], 500)
        self.assertEqual(params['inline_rt_overrun_policy'], 'warn_only')
        self.assertEqual(params['inline_rt_max_consecutive_overruns'], 5)
        cfg = self.external(execution_mode='async_worker')
        self.assertEqual(cfg.controllers['piper_controller']['ros__parameters']['execution_mode'], 'async_worker')
        for key, bad in [('execution_mode', 'inline'), ('inline_rt_overrun_policy', 'ignore'),
                         ('inline_rt_budget_us', -1), ('inline_rt_budget_us', True),
                         ('inline_rt_max_consecutive_overruns', 0)]:
            overrides['piper_controller'] = {key: bad}
            with self.assertRaisesRegex(ValueError, key):
                self.external()

    def test_inline_budget(self):
        self.external(execution_mode='inline_rt')  # inactive sibling excluded
        runtime = self.spec['runtime']
        runtime.update(execution_mode='inline_rt', inline_rt_budget_us=2001)
        with self.assertRaisesRegex(ValueError, 'cycle period'):
            self.external()
        runtime.update(inline_rt_budget_us=0)
        self.external()
        runtime.update(inline_rt_budget_us=1001)
        with self.assertRaisesRegex(ValueError, '50%'):
            self.external()

    def test_shared_inline_budget(self):
        for robot in ('stationlite', 'r1_pro'):
            with self.assertRaisesRegex(ValueError, '50%'):
                load_robot(self.share, robot=robot, mode='split', execution_mode='inline_rt')
        shutil.copytree(BRINGUP / 'config/robots/stationlite', self.root, dirs_exist_ok=True)
        self.spec = yaml.safe_load(self.path.read_text())
        self.spec['runtime'].update(execution_mode='inline_rt', inline_rt_budget_us=500)
        cfg = self.external(mode='split')
        self.assertEqual(len(cfg.active), 2)
        self.spec['modes']['split']['internal']['overrides'] = {
            cfg.active[0]: {'inline_rt_budget_us': 501}}
        with self.assertRaisesRegex(ValueError, '50%'):
            self.external(mode='split')

    def test_supervisor(self):
        self.assertFalse(self.external().use_supervisor)
        self.assertTrue(self.external(use_supervisor='true').use_supervisor)
        self.spec['runtime']['supervisor'] = True
        self.assertTrue(self.external().use_supervisor)
        self.assertFalse(self.external(use_supervisor='false').use_supervisor)
        with self.assertRaisesRegex(ValueError, 'use_supervisor'):
            self.external(use_supervisor='yes')
        for invalid in ('false', 1, None, {}):
            self.spec['runtime']['supervisor'] = invalid
            with self.assertRaisesRegex(ValueError, 'runtime.supervisor'):
                self.external()

    def test_flight_recorder(self):
        self.spec['runtime']['flight_recorder'] = dict(enabled=True, capacity=2048, post_trigger_frames=150)
        self.spec['modes']['single']['internal']['overrides'] = {
            'piper_controller': {'flight_recorder': {'capacity': 1024}}}
        cfg = self.external()
        for host, size in [('piper_controller', 1024), ('piper_external_controller', 2048)]:
            flight = cfg.controllers[host]['ros__parameters']['flight_recorder']
            self.assertEqual(flight, dict(enabled=True, capacity=size, post_trigger_frames=150))
        for key, value in [('enabled', 1), ('capacity', 0), ('post_trigger_frames', -1),
                           ('output_dir', ''), ('lock_memory', 'false'), ('typo', True)]:
            self.spec['runtime']['flight_recorder'] = {key: value}
            with self.assertRaisesRegex(ValueError, 'flight_recorder'):
                self.external()

    def test_invalid(self):
        for mode in ('other', 'split'):
            with self.assertRaisesRegex(ValueError, 'undefined mode'):
                self.external(mode=mode)
        plan = self.spec['modes']['single']['internal']
        for patch in ({'active': ['missing']}, {'inactive': ['piper_controller']}, {'overrides': {'ghost': {}}}):
            saved = dict(plan)
            plan.update(patch)
            with self.assertRaises(ValueError):
                self.external()
            plan.clear()
            plan.update(saved)
        self.spec['schema'] = 'invalid'
        with self.assertRaisesRegex(ValueError, 'schema'):
            self.external()
        for kwargs in ({}, {'config': '/missing'}, {'robot': 'not_here'}):
            with self.assertRaisesRegex(ValueError, 'available robots:.*arm7_test.*piper.*r1_pro.*stationlite'):
                load_robot(self.share, **kwargs)

    def test_arm7_limits_match_both_models(self):
        cfg = load_robot(self.share, robot='arm7_test')
        d = BRINGUP / 'config/robots/arm7_test'
        internal = yaml.safe_load((d / 'joint_algorithm.yaml').read_text())['joints']
        external = yaml.safe_load((d / 'external_algorithm.yaml').read_text())['joints']
        macro = ET.parse(cfg.model.with_name('arm7_test_macro.xacro'))
        control = ET.parse(cfg.model.with_name('arm7_test_ros2_control.xacro'))
        mj = ET.parse(cfg.model.parents[1] / 'mujoco/arm7_test.xml')
        self.assertEqual(len(internal), 7)
        self.assertEqual(len(mj.findall('worldbody//joint')), 7)
        self.assertEqual(len(mj.findall('actuator/position')), 7)
        for name, spec in internal.items():
            bounds = spec['min'], spec['max']
            xml = macro.find(f'.//joint[@name="{name}"]/limit')
            joint = control.find(f'.//joint[@name="{name}"]')
            self.assertEqual(bounds, (float(xml.get('lower')), float(xml.get('upper'))))
            self.assertEqual(bounds, tuple(float(joint.findtext(f'param[@name="{key}"]')) for key in ('min', 'max')))
            self.assertEqual(bounds, (external[name]['min_pos'], external[name]['max_pos']))

            hinge = mj.find(f'worldbody//joint[@name="{name}"]')
            actuator = mj.find(f'actuator/position[@name="{name}"]')
            self.assertEqual(actuator.get('joint'), name)
            self.assertEqual(bounds, tuple(map(float, hinge.get('range').split())))
            self.assertEqual(bounds, tuple(map(float, actuator.get('ctrlrange').split())))
            source = macro.find(f'.//joint[@name="{name}"]')
            parent, child = (source.find(tag).get('link') for tag in ('parent', 'child'))
            body = mj.find(f'.//body[@name="{parent}"]/body[@name="{child}"]')
            self.assertIs(body.find('joint'), hinge)
            self.assertEqual(body.get('pos'), source.find('origin').get('xyz'))
            self.assertEqual(body.get('euler'), source.find('origin').get('rpy'))
            self.assertEqual(hinge.get('axis'), source.find('axis').get('xyz'))

    def test_r1_pro_limits_and_bindings(self):
        cfg = load_robot(self.share, robot='r1_pro', mode='split')
        self.assertEqual(cfg.active, ['left_arm_controller', 'right_arm_controller', 'torso_controller', 'chassis_controller'])
        self.assertEqual(cfg.inactive, ['whole_body_controller'])
        control = ET.parse(cfg.model.with_name('r1_pro.ros2_control.xacro'))
        # Read the macro calls directly so this test also runs without ROS or xacro.
        macro = control.find(".//{*}macro[@name='r1_joint']")
        default = float(macro.get('params').split('vmax:=')[1])
        limits = {j.get('name'): (float(j.get('lo')), float(j.get('hi')), float(j.get('vmax', default)))
                  for j in control.findall('.//{*}r1_joint')}
        self.assertEqual(len(limits), 18)
        for call in control.findall('.//{*}r1_wheel_joint'):
            for j in control.findall(".//{*}macro[@name='r1_wheel_joint']/joint"):
                name = j.get('name').replace('${idx}', call.get('idx'))
                limits[name] = tuple(float(j.findtext(f"param[@name='{key}']"))
                                     for key in ('min', 'max', 'max_velocity'))
        self.assertEqual(len(limits), 24)
        model = ET.parse(cfg.model.parents[1] / 'mujoco/r1_pro.xml')
        actuators = {a.get('name'): a for a in model.find('actuator')}
        self.assertEqual(set(actuators), set(limits))
        split = []
        for host in cfg.active + cfg.inactive:
            params = cfg.controllers[host]['ros__parameters']
            bindings = params['command_bindings']
            names = bindings['resource']
            if host in cfg.active:
                split.extend(names)
            else:
                self.assertCountEqual(names, limits.keys())
            private = yaml.safe_load(Path(params['private_config_path']).read_text())
            self.assertCountEqual(names, private['joints'].keys())
            keys = (('min', 'max', 'max_velocity') if params['algorithm'] == 'joint_position_adapter'
                    else ('min_pos', 'max_pos', 'max_vel'))
            for name, channel, policy in zip(names, bindings['channel'], params['estop_policies'], strict=True):
                drive = name.startswith('wheel_motor')
                self.assertEqual(channel, 'velocity' if drive else 'position')
                self.assertEqual(policy, 'zero_velocity' if drive else 'hold_position')
                self.assertEqual(tuple(private['joints'][name][k] for k in keys), limits[name])
                actuator = actuators[name]
                self.assertEqual((actuator.tag, actuator.get('joint')), (channel, name))
                lo, hi, vel = limits[name]
                self.assertEqual(tuple(map(float, actuator.get('ctrlrange').split())),
                                 (-vel, vel) if drive else (lo, hi))
        self.assertCountEqual(split, limits.keys())
