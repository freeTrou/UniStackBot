#!/usr/bin/env python3
"""Live assertions for the two host acceptance scripts."""
import math
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data
from unistackbot_sim_control.srv import SetFeedbackValid

sys.path.insert(0, str(Path(get_package_prefix('unistackbot_demo')) / 'lib/unistackbot_demo'))
from demo_host_client import HostClient


class Checks:
    def __init__(self, node):
        self.node = node
        self.positions = {}
        self.previous = {}
        self.max_jump = 0.
        self.samples = 0
        self.sub = node.create_subscription(JointState, '/joint_states', self.sample, qos_profile_sensor_data)
        self.manager = node.create_client(ListControllers, '/controller_manager/list_controllers')

    def sample(self, msg):
        self.previous = self.positions
        self.positions = dict(zip(msg.name, msg.position))
        self.samples += 1
        for n, value in self.positions.items():
            self.max_jump = max(self.max_jump, abs(value - self.previous.get(n, value)))

    def wait(self, predicate, label, seconds=12):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() > deadline:
                raise AssertionError(f'{label}: timeout, measured {self.positions}')
            rclpy.spin_once(self.node, timeout_sec=.05)
        print('PASS', label, flush=True)

    def host(self, name, active=True):
        client = HostClient(self.node, name)
        self.wait(lambda: client.state and client.state.anchored == active and self.positions and
                  client.publisher.get_subscription_count(), name + ' discovered', 45)
        return client

    def matches(self, names, targets, tol):
        return all(n in self.positions and math.isfinite(self.positions[n]) and
                   abs(self.positions[n] - t) < tol for n, t in zip(names, targets))

    def track(self, client, names, targets, tol=.012):
        client.stream(names, targets)
        self.wait(lambda: self.matches(names, targets, tol), 'stream tracked ' + names[0])

    def switch(self, old, new, clients):
        self.max_jump = 0
        before = self.positions.copy()
        args = ['ros2','control','switch_controllers','--strict','--deactivate',*old,'--activate',*new]
        proc = subprocess.Popen(args)
        try:
            self.wait(lambda: proc.poll() is not None, 'switch returned', 15)
            assert proc.returncode == 0, proc.returncode
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
        response = clients[0].call(self.manager, ListControllers.Request())
        states = {c.name: c.state for c in response.controller}
        assert all(states[n] == 'active' for n in new) and all(states[n] == 'inactive' for n in old), states
        claims = [i for c in response.controller if c.name in new for i in c.claimed_interfaces]
        assert len(set(claims)) == len(claims) == 12, claims
        self.wait(lambda: all(c.state and c.state.anchored == (n in new)
                              for n,c in zip(['left_arm_controller','right_arm_controller','dual_arm_controller'], clients)), 'ownership exchanged')
        assert self.max_jump < .02 and self.matches(before, before.values(), .02), (self.max_jump, before, self.positions)
        print('PASS strict switch, 12 unique claims, maximum sample jump', self.max_jump)


def piper(check, inject):
    client = check.host('piper_controller')
    hardware = check.node.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
    components = client.call(hardware, ListHardwareComponents.Request()).component
    expected = ('unistackbot_sim_control/SimControlHardware' if inject else
                'mujoco_ros2_control/MujocoSystemInterface')
    assert any(c.class_type == expected and c.state.label == 'active' for c in components), components
    print('PASS active hardware', expected, flush=True)
    names = [f'joint{i}' for i in range(1,7)] + ['gripper']
    target = [.18,.18,-.18,.14,.13,.14,.04]
    check.track(client, names, target)
    moving = target.copy()
    moving[0] = -.2
    client.stream(names, moving)
    check.wait(lambda: check.positions['joint1'] < .15, 'motion before stop')
    assert client.submit(6).admission == 1
    check.wait(lambda: client.state.controller_state == 3, 'stop reached holding')
    hold = check.positions['joint1']
    initial = check.samples
    check.wait(lambda: check.samples >= initial + 40, 'brake hold samples')
    assert abs(check.positions['joint1'] - hold) < .02 and abs(check.positions['joint1'] - moving[0]) > .04
    assert client.recover().accepted
    check.track(client, names, target)
    if inject:
        service = check.node.create_client(SetFeedbackValid, '/sim_control/set_feedback_valid')
        def health(value):
            assert client.call(service, SetFeedbackValid.Request(joint_names=['joint1'], valid=[value])).success
        health(False)
        check.wait(lambda: client.state.protection_latched and not client.state.observation_valid[0], 'feedback loss latched')
        stamp = client.state.observation_stamps_ns[0]
        count = check.samples
        check.wait(lambda: check.samples > count + 50, 'stale feedback observed')
        assert client.state.observation_stamps_ns[0] == stamp
        assert client.submit(0, names, moving).admission == 2 and not client.recover().accepted
        health(True)
        check.wait(lambda: client.state.observation_valid[0] and client.state.observation_stamps_ns[0] > stamp, 'feedback restored')
        assert client.recover().accepted
        check.wait(lambda: not client.state.protection_latched, 'recover cleared protection')
        check.track(client, names, moving)


def morphology(check):
    left, right = [check.host(side+'_arm_controller') for side in ('left','right')]
    dual = check.host('dual_arm_controller', False)
    clients = [left,right,dual]
    l, r = [[f'{side}_joint{i}' for i in range(1,7)] for side in ('left','right')]
    right_start = [check.positions[n] for n in r]
    a, b = [.16,.18,-.17,.13,.12,.14], [-.16,.16,-.16,-.13,-.12,-.14]
    check.track(left,l,a,.004)
    assert check.matches(r,right_start,.004)
    check.track(right,r,b,.004)
    assert check.matches(l,a,.004)
    split = ['left_arm_controller','right_arm_controller']
    check.switch(split,['dual_arm_controller'],clients)
    check.track(dual,l+r,b+a,.004)
    check.switch(['dual_arm_controller'],split,clients)
    check.track(left,l,a,.004)
    check.track(right,r,b,.004)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('host_acceptance')
    try:
        check = Checks(node)
        if sys.argv[1] == 'switch':
            morphology(check)
        else:
            piper(check, sys.argv[1] == 'inject')
    finally:
        node.destroy_node()
        rclpy.shutdown()
