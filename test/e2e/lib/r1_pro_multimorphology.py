"""Exercise the R1 Pro command contract through public ROS interfaces."""
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_prefix
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
from std_msgs.msg import Bool
from unistackbot_interface.msg import InterfaceReference
from unistackbot_interface.srv import EmergencyStop, SubmitCommand

from host_closed_loop import Checks


def axes(part, count):
    return [f'{part}_joint{i+1}' for i in range(count)]


STEER = axes('steer_motor', 3)
DRIVE = axes('wheel_motor', 3)
UPPER = {'left_arm_controller': axes('left_arm', 7), 'right_arm_controller': axes('right_arm', 7),
         'torso_controller': axes('torso', 4)}
POSITION = sum(UPPER.values(), []) + STEER
ALL = POSITION + DRIVE
SPLIT = [*UPPER, 'chassis_controller']
SINGLE = ['whole_body_controller']
GROUPS = {**UPPER, 'chassis_controller': STEER + DRIVE, 'whole_body_controller': ALL}


def interface(name):
    return name + ('/velocity' if name in DRIVE else '/position')


def references(target, speed):
    return [InterfaceReference(resource=n, channel=int(n in DRIVE),
                               value=speed if n in DRIVE else target[n])
            for n in ALL if n in DRIVE or n in target]


def latched(client):
    s = client.state
    return (s.protection_latched and s.protection_reason == 'emergency_stop_active'
            and s.stop_phase_state == 2)


def release(client):
    assert client.call(client.estop, EmergencyStop.Request(enable=False)).success
    response = client.recover()
    assert response.accepted, response


class Robot(Checks):
    window = None

    def sample(self, msg):
        super().sample(msg)
        self.velocity = dict(zip(msg.name, msg.velocity))
        if self.window is not None:
            self.window.append((self.positions, self.velocity))

    def ready(self, mock):
        self.stop = self.node.create_publisher(Bool, '/robot/emergency_stop', 1)
        active = SPLIT if mock else SINGLE
        self.clients = {h: self.host(h, h in active) for h in GROUPS}
        self.client = self.clients[active[0]]
        self.wait(lambda: self.stop.get_subscription_count() >= 5, 'broadcast including standby')
        hw = self.node.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
        expected = ('unistackbot_sim_control/SimControlHardware' if mock
                    else 'mujoco_ros2_control/MujocoSystemInterface')
        components = self.client.call(hw, ListHardwareComponents.Request()).component
        assert any(c.class_type == expected and c.state.label == 'active' for c in components)
        print('PASS active', expected)
        self.ownership(active)

    def ownership(self, active):
        response = self.client.call(self.manager, ListControllers.Request())
        controllers = {c.name: c for c in response.controller}
        claims = []
        for h, names in GROUPS.items():
            c = controllers[h]
            assert c.state == ('active' if h in active else 'inactive'), (h, c.state)
            expected = {interface(n) for n in names} if h in active else set()
            assert set(c.claimed_interfaces) == expected, c
            claims.extend(c.claimed_interfaces)
        assert len(claims) == len(set(claims)) == 24
        print('PASS 24 unique claims', active, flush=True)

    def exchange(self, old, new):
        service = self.node.create_client(SwitchController, '/controller_manager/switch_controller')
        request = SwitchController.Request(activate_controllers=new, deactivate_controllers=old,
                                           strictness=SwitchController.Request.STRICT)
        before = self.positions.copy()
        self.max_jump = 0.
        assert self.client.call(service, request).ok
        self.wait(lambda: all(c.state.anchored == (h in new) for h, c in self.clients.items()),
                  'strict handover')
        self.ownership(new)
        if new == SINGLE:
            whole = self.clients[new[0]]
            self.wait(lambda: latched(whole), 'standby inherited emergency stop')
            release(whole)
        self.observe(50)
        assert self.max_jump < .01 and self.matches(ALL, [before[n] for n in ALL], .01)
        print('PASS maximum sample jump', self.max_jump)

    def observe(self, count):
        start = self.samples
        self.wait(lambda: self.samples >= start + count, f'{count} joint samples')

    def speed(self, value, tol=.05):
        return all(abs(self.velocity[n] - value) < tol for n in DRIVE)

    def track_all(self, split, physical=False):
        upper = .04 if split else -.035
        target = {n: upper for names in UPPER.values() for n in names}
        target.update(dict.fromkeys(STEER, .30 if split else .15))
        if split:
            for h, names in UPPER.items():
                self.clients[h].stream(names, [upper] * len(names))
        direct = {n: target[n] for n in STEER} if split else target
        host = self.clients['chassis_controller' if split else 'whole_body_controller']
        refs = references(direct, 2.)
        timer = self.node.create_timer(.02, lambda: host.direct(refs))
        self.wait(lambda: self.matches(target, target.values(), .012 if physical else .001)
                  and self.speed(2., .15 if physical else .05), '21 positions + 3 wheel speeds')
        self.window = []
        self.observe(100)
        window, self.window = self.window, None
        speeds = []
        for n in DRIVE:
            positions = [pos[n] for pos, _ in window]
            assert all(a < b for a, b in zip(positions, positions[1:])), (n, positions)
            speeds.append(sum(vel[n] for _, vel in window) / len(window))
        assert all(abs(v - 2.) < (.15 if physical else .05) for v in speeds), speeds
        assert self.matches(target, target.values(), .012 if physical else .001)
        print('PASS integrated wheels, mean speeds', speeds, flush=True)
        return timer

    def emergency(self, active, timer, physical=False):
        before = self.positions
        self.stop.publish(Bool(data=True))
        self.node.destroy_timer(timer)
        self.wait(lambda: all(latched(self.clients[h]) for h in active), 'mixed stop latched')
        self.wait(lambda: self.speed(0.), 'three drive wheels stopped', 2)
        frozen = self.positions
        self.window = []
        for h in active:
            c = self.clients[h]
            names = UPPER.get(h)
            cmd = c.message(0, names, [.01]*len(names)) if names else c.message(12)
            if not names:
                cmd.direct_refs = references({n: 0. for n in GROUPS[h]}, 1.)
            reply = c.call(c.submitter, SubmitCommand.Request(command=cmd))
            assert (reply.admission, reply.reason_code) == (2, 13), reply
        self.observe(180)
        window, self.window = self.window, None
        drift = max(abs(pos[n] - before[n]) for pos, _ in window for n in POSITION)
        roll = max(abs(pos[n] - frozen[n]) for pos, _ in window for n in DRIVE)
        assert all(abs(vel[n]) < .05 for _, vel in window for n in DRIVE)
        print('stop drift', drift, 'wheel displacement', roll, 'speeds', [self.velocity[n] for n in DRIVE])
        assert drift < (.015 if physical else 1e-5) and roll < (.01 if physical else 1e-5)
        assert self.speed(0.) and all(latched(self.clients[h]) for h in active)
        print('PASS mixed hold and rejection code 13')

    def mock(self, folder):
        self.emergency(SPLIT, self.track_all(True))
        tool = Path(get_package_prefix('unistackbot_tool')) / 'lib/unistackbot_tool/inspect_flight_mcap.py'
        for h in SPLIT:
            pattern = f'{h}_emergency_stop_*.mcap'
            self.wait(lambda: any(folder.glob(pattern)), h + ' automatic MCAP')
            path, = folder.glob(pattern)
            subprocess.run([sys.executable, tool, path, '--assert-monotonic',
                            '--assert-trigger', 'emergency_stop', '--min-post', '100'], check=True)
            release(self.clients[h])
        self.exchange(SPLIT, SINGLE)
        timer = self.track_all(False)
        self.node.destroy_timer(timer)
        self.clients['whole_body_controller'].direct(references({n: self.positions[n] for n in POSITION}, 0.))
        self.wait(lambda: self.speed(0.), 'stationary before reverse handover')
        self.exchange(SINGLE, SPLIT)
        timer = self.track_all(True)
        self.node.destroy_timer(timer)


def gazebo(path):
    doc = ET.parse(path)
    assert doc.findtext('ros2_control/hardware/plugin') == 'gz_ros2_control/GazeboSimSystem'
    assert doc.findtext("gazebo/plugin[@filename='gz_ros2_control-system']/parameters")
    joints = doc.findall('ros2_control/joint')
    assert len(joints) == 24 and {j.get('name') for j in doc.findall('joint')} >= set(ALL)
    assert {j.get('name') + '/' + c.get('name') for j in joints
            for c in j.findall('command_interface')} == {interface(n) for n in ALL}
    assert all({s.get('name') for s in j.findall('state_interface')} ==
               {'position', 'velocity', 'effort'} for j in joints)
    print('PASS gz_ros2_control expansion, 24 axes')


if __name__ == '__main__':
    backend = sys.argv[1]
    if backend == 'gz':
        gazebo(sys.argv[2])
    else:
        rclpy.init()
        robot = Robot(rclpy.create_node('verify_r1_pro'))
        try:
            robot.ready(backend == 'mock')
            if backend == 'mock':
                robot.mock(Path(sys.argv[2]))
            else:
                robot.emergency(SINGLE, robot.track_all(False, True), True)
        finally:
            robot.node.destroy_node()
            rclpy.shutdown()
