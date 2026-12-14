"""Run after the external publisher finishes. Verify physical mock feedback and claims."""
import subprocess
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from std_msgs.msg import Bool
from unistackbot_interface.msg import Command, InterfaceReference
from unistackbot_interface.srv import EmergencyStop, SubmitCommand
from host_closed_loop import Checks


def run(check):
    ext, internal = 'piper_external_controller', 'piper_controller'
    client = check.host(ext)
    check.wait(lambda: client.state.controller_state == 3, 'stream watchdog holding')
    assert abs(check.positions['joint1'] - .15) < .004
    held = check.positions.copy()
    start = time.monotonic()
    check.wait(lambda: time.monotonic() - start > .3, 'sampled watchdog hold')
    assert check.matches(held, held.values(), .002)
    epochs = []
    sub = check.node.create_subscription(type(client.state), '/' + ext + '/state',
                                         lambda msg: epochs.append(time.monotonic()), 1)
    check.wait(lambda: len(epochs) >= 40, 'high rate samples')
    measured_hz = (len(epochs)-1)/(epochs[-1]-epochs[0])
    assert measured_hz > 75
    print(f'PASS measured state publication {measured_hz:.1f} Hz')
    check.node.destroy_subscription(sub)
    state = client.state
    assert len(state.observation_names) == len(state.observation_values) == len(state.observation_stamps_ns) == len(state.observation_valid)
    assert abs(state.observation_values[0] - held['joint1']) < .002
    for name, channel in [('unknown', 0), ('joint1', 1)]:
        cmd = client.message(12)
        cmd.direct_refs = [InterfaceReference(resource=name, channel=channel, value=.2)]
        assert client.call(client.submitter, SubmitCommand.Request(command=cmd)).admission == 2
    assert client.call(client.submitter, SubmitCommand.Request(command=Command(cmd_type=12))).admission == 2
    for missing in ('generated_ns', 'valid_for_ns'):
        cmd = client.message(12)
        cmd.direct_refs = [InterfaceReference(resource='joint1', value=.15)]
        setattr(cmd.identity, missing, 0)
        assert client.call(client.submitter, SubmitCommand.Request(command=cmd)).admission == 2
    response = client.call(client.estop, EmergencyStop.Request(enable=True))
    assert response.success
    check.wait(lambda: client.state.protection_latched and client.state.stop_phase_state == 2 and
               client.state.protection_reason == 'emergency_stop_active', 'emergency hold')
    assert client.submit(12).reason_code == 13
    pub = check.node.create_publisher(Bool, '/robot/emergency_stop', 1)
    check.wait(lambda: pub.get_subscription_count() >= 2, 'broadcast emergency stop subscribers')
    for active in (True, False):
        pub.publish(Bool(data=active))
        assert pub.wait_for_all_acked(rclpy.duration.Duration(seconds=1))
    assert not client.recover().accepted
    cleared = client.call(client.estop, EmergencyStop.Request(enable=False))
    assert cleared.success
    check.wait(lambda: client.state.protection_reason == 'emergency_stop_latched', 'still latched')
    assert client.submit(7).reason_code == 13
    assert client.recover().accepted
    check.wait(lambda: not client.state.protection_latched and client.state.stop_phase_state == 0,
               'two-step recovery')
    other = check.host(internal, False)
    # The broadcast reached the standby host as well.
    assert other.call(other.estop, EmergencyStop.Request(enable=False)).success
    for old, new in [(ext,internal),(internal,ext)]:
        before = check.positions.copy()
        check.max_jump = 0.
        with subprocess.Popen(['ros2','control','switch_controllers','--strict','--deactivate',old,'--activate',new]) as switch:
            try:
                check.wait(lambda: switch.poll() is not None, 'strict switch completed', 15)
                assert switch.returncode == 0
            finally:
                if switch.poll() is None:
                    switch.kill()
        controllers = {c.name:c for c in client.call(check.manager,ListControllers.Request()).controller}
        assert controllers[old].state == 'inactive' and not controllers[old].claimed_interfaces
        assert controllers[new].state == 'active' and len(set(controllers[new].claimed_interfaces)) == 7
        check.wait(lambda: client.state.anchored == (new == ext) and other.state.anchored == (new == internal),'ownership exchanged')
        assert check.max_jump < .005 and check.matches(before,before.values(),.005)
        print(f'PASS {old} -> {new}, 7 unique claims, max jump {check.max_jump:.6f}')
        if new == internal:
            check.wait(lambda: other.state.stop_phase_state == 2, 'standby inherited broadcast')
            assert other.recover().accepted
            names = [f'joint{i}' for i in range(1,7)] + ['gripper']
            check.track(other,names,[.08]+[before[n] for n in names[1:]],.003)
        else:
            subprocess.run(['ros2','run','unistackbot_demo','demo_external_algorithm.py','--target','.12'],check=True,timeout=25)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('unified_access_acceptance')
    try:
        run(Checks(node))
    finally:
        node.destroy_node()
        rclpy.shutdown()
