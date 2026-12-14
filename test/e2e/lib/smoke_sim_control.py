"""Exercise the mock services and the installed demo_host_client.py through real ROS endpoints."""
import subprocess
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from std_srvs.srv import Trigger
from unistackbot_sim_control.srv import SetJointState

from host_closed_loop import Checks


def run(check):
    host = check.host('piper_controller')
    count = 0

    def expect(condition, label):
        nonlocal count
        if not condition:
            raise AssertionError(f'{label} failed, positions={check.positions}')
        count += 1
        print(f'PASS [{count}] {label}', flush=True)

    def trigger(action):
        client = check.node.create_client(Trigger, '/sim_control/' + action)
        response = host.call(client, Trigger.Request())
        if not response.success:
            raise AssertionError(f'{action} failed: {response.message}')

    def sample_after(seconds):
        # Require a new joint sample after the hold interval, even if publishing stops.
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(check.node, timeout_sec=.05)
        previous = check.samples
        check.wait(lambda: check.samples > previous, 'fresh joint feedback', 5)

    controllers = host.call(check.manager, ListControllers.Request()).controller
    active = {c.name for c in controllers if c.state == 'active'}
    expect({'joint_state_broadcaster', 'piper_controller'} <= active, 'controllers active')
    setter = check.node.create_client(SetJointState, '/sim_control/set_joint_state')

    def set_state(names, positions):
        return host.call(setter, SetJointState.Request(joint_names=names, positions=positions))

    trigger('pause')
    result = set_state(['joint1', 'gripper'], [1., .08])
    if not result.success:
        raise AssertionError(result.message)
    sample_after(.5)
    expect(check.matches(['joint1'], [1.], 1e-6), 'paused joint1=1.0')
    expect(check.matches(['gripper'], [.08], 1e-6), 'paused gripper=0.08')
    expect(check.matches(['gripper_joint1', 'gripper_joint2'], [.04, -.04], 1e-6), 'mimic fingers')
    result = set_state(['joint1'], [99.])
    expect(not result.success and 'out of limits' in result.message, 'out-of-range target rejected')
    result = set_state(['gripper_joint1'], [.02])
    expect(not result.success and 'mimic' in result.message, 'mimic target rejected')

    trigger('reset')
    sample_after(.3)
    expect(check.matches(['joint1'], [0.], 1e-6), 'reset joint1')
    expect(check.matches(['gripper_joint1', 'gripper_joint2'], [0., 0.], 1e-6), 'reset mimic fingers')
    trigger('resume')
    sample_after(2.)
    expect(check.matches(['joint1'], [0.], 1e-6), 'resume holds zero')

    names = [f'joint{i}' for i in range(1, 7)] + ['gripper']
    target = [.18, .18, -.18, .14, .13, .14, .04]
    subprocess.run(['ros2', 'run', 'unistackbot_demo', 'demo_host_client.py', 'piper_controller', 'stream',
                    *(f'{n}={q}' for n, q in zip(names, target))], check=True, timeout=20)
    check.wait(lambda: check.matches(names, target, .003), 'seven measured positions within 0.003')
    sample_after(.2)
    expect(check.matches(names, target, .003), 'demo trajectory settled')
    print(f'PASS={count} FAIL=0', check.positions)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('smoke_sim_control')
    try:
        run(Checks(node))
    finally:
        node.destroy_node()
        rclpy.shutdown()
