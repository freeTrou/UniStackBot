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
        for name in ('piper', 'stationlite', 'arm7_test'):
            for mode in (('single', 'split') if name == 'stationlite' else ('single',)):
                for algorithm_mode in ('internal', 'external'):
                    with self.subTest(name=name, mode=mode, algorithm_mode=algorithm_mode):
                        cfg = load_robot(self.share, robot=name, mode=mode, algorithm_mode=algorithm_mode)
                        self.assertEqual(len(cfg.active), 2 if mode == 'split' else 1)
                        for host in cfg.active:
                            params = cfg.controllers[host]['ros__parameters']
                            self.assertTrue(Path(params['private_config_path']).is_file())
                            self.assertEqual(params['algorithm'], 'external_algorithm_adapter'
                                             if algorithm_mode == 'external' else 'joint_position_adapter')

    def test_external_paths_and_precedence(self):
        self.spec['robot'] = 'custom'
        self.spec['runtime'].update(default_backend='gz', state_publish_rate_hz=87)
        self.spec['description']['real'] = str(self.root / 'hardware.xml')
        (self.root / 'hardware.xml').touch()
        self.spec['modes']['single']['internal']['overrides'] = {
            'piper_host': {'algorithm': 'custom_plugin', 'state_publish_rate_hz': 125}}
        cfg = self.external(robot='nonexistent')
        self.assertEqual((cfg.robot, cfg.backend), ('custom', 'gz'))
        self.assertEqual(cfg.controllers['piper_host']['ros__parameters']['state_publish_rate_hz'], 125)
        cfg = self.external(backend='real', algorithm='cli_plugin', state_publish_rate_hz='300')
        self.assertEqual(cfg.model, self.root / 'hardware.xml')
        params = cfg.controllers['piper_host']['ros__parameters']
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

    def test_flight_recorder(self):
        self.spec['runtime']['flight_recorder'] = dict(enabled=True, capacity=2048, post_trigger_frames=150)
        self.spec['modes']['single']['internal']['overrides'] = {
            'piper_host': {'flight_recorder': {'capacity': 1024}}}
        cfg = self.external()
        for host, size in [('piper_host', 1024), ('piper_external_host', 2048)]:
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
        for patch in ({'active': ['missing']}, {'inactive': ['piper_host']}, {'overrides': {'ghost': {}}}):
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
            with self.assertRaisesRegex(ValueError, 'available robots:.*arm7_test.*piper.*stationlite'):
                load_robot(self.share, **kwargs)

    def test_arm7_limits_match_both_models(self):
        cfg = load_robot(self.share, robot='arm7_test')
        d = BRINGUP / 'config/robots/arm7_test'
        internal = yaml.safe_load((d / 'joint_algorithm.yaml').read_text())['joints']
        external = yaml.safe_load((d / 'external_algorithm.yaml').read_text())['joints']
        macro = ET.parse(cfg.model.with_name('arm7_test_macro.xacro'))
        control = ET.parse(cfg.model.with_name('arm7_test_ros2_control.xacro'))
        self.assertEqual(len(internal), 7)
        for name, spec in internal.items():
            bounds = spec['min'], spec['max']
            xml = macro.find(f'.//joint[@name="{name}"]/limit')
            joint = control.find(f'.//joint[@name="{name}"]')
            self.assertEqual(bounds, (float(xml.get('lower')), float(xml.get('upper'))))
            self.assertEqual(bounds, tuple(float(joint.findtext(f'param[@name="{key}"]')) for key in ('min', 'max')))
            self.assertEqual(bounds, (external[name]['min_pos'], external[name]['max_pos']))
