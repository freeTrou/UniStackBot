"""Check host telemetry against every decoded six-axis UDP control frame."""
import sys
import time
from pathlib import Path

import rclpy
from controller_manager_msgs.srv import ListHardwareComponents
from std_msgs.msg import Bool
from unistackbot_interface.srv import EmergencyStop
from host_closed_loop import Checks


def run(check, capture):
    client = check.host('arm_controller')
    hardware = check.node.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
    components = client.call(hardware, ListHardwareComponents.Request()).component
    assert any(c.class_type == 'unistackbot_robot_system/RobotSystem' and c.state.label == 'active'
               for c in components)
    check.wait(lambda: len(client.state.observation_valid) == 6 and all(client.state.observation_valid),
               'RobotSystem active, six valid observations')
    names = [f'joint{i}' for i in range(1, 7)]
    broadcast = check.node.create_publisher(Bool, '/robot/emergency_stop', 10)
    check.wait(lambda: broadcast.get_subscription_count(), 'estop subscriber')

    def service(enable):
        response = client.call(client.estop, EmergencyStop.Request(enable=enable))
        assert response.success, response.message

    def rejected():
        client.stream(names, [.45]*6)
        for kind in (0, 6, 7, 8, 12):
            reply = client.submit(kind, names, [.45]*6)
            assert (reply.admission, reply.reason_code) == (2, 13), reply

    check.track(client, names, [.14]*6, .003)
    for via, direction in [('service', -1), ('broadcast', 1)]:
        client.stream(names, [.4*direction]*6)
        check.wait(lambda: direction*check.positions['joint1'] > -.06, 'moving before stop')
        measured = [check.positions[n] for n in names]
        start = time.monotonic_ns()
        if via == 'service':
            service(True)
        else:
            broadcast.publish(Bool(data=True))
        check.wait(lambda: client.state.protection_latched and client.state.stop_phase_state == 2 and
                   client.state.protection_reason == 'emergency_stop_active', 'active and captured')
        service(True)
        rejected()
        broadcast.publish(Bool(data=False))
        assert broadcast.wait_for_all_acked(rclpy.duration.Duration(seconds=1))
        assert not client.recover().accepted
        service(False)
        check.wait(lambda: client.state.protection_reason == 'emergency_stop_latched' and
                   client.state.protection_latched, 'released, still latched')
        rejected()
        until = time.monotonic() + .35
        check.wait(lambda: time.monotonic() >= until, 'held under repeated commands')
        held = [check.positions[n] for n in names]
        assert max(abs(a-b) for a,b in zip(measured,held)) < .02
        release = time.monotonic_ns()
        assert client.recover().accepted
        check.wait(lambda: not client.state.protection_latched and client.state.stop_phase_state == 0,
                   'recovered')
        until = time.monotonic() + .12
        check.wait(lambda: time.monotonic() >= until, 'no old trajectory replay')
        assert check.matches(names, held, .002)
        end = time.monotonic_ns()
        rows = [list(map(int, line.split())) for line in capture.read_text().splitlines()[1:-1]]
        frames = [row for row in rows if start <= row[0] <= end]
        assert len(frames) > 100 and all(len(row) == 19 and row[1::3] == [1]*6 for row in frames)
        locked = [r for r in frames if start + 50_000_000 < r[0] < release]
        targets = {tuple(r[2::3]) for r in locked}
        assert len(locked) > 60 and len(targets) == 1, targets
        assert all(r[3::3] == locked[-1][2::3] for r in locked[-30:])
        print('PASS', via, len(frames), 'frames, all six enable=1, locked raw targets',
              locked[-1][2::3], 'rejection=13, held', held,
              'max_delta', max(abs(a-b) for a, b in zip(measured, held)), flush=True)
        check.track(client, names, [.14*direction]*6, .003)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('udp_estop_acceptance')
    try:
        run(Checks(node), Path(sys.argv[1]))
    finally:
        node.destroy_node()
        rclpy.shutdown()
