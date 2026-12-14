"""Check synchronous host operation, same-frame stop, MCAP and supervision."""
from pathlib import Path
import sys

import rclpy
from rcl_interfaces.srv import GetParameters
from unistackbot_interface.srv import EmergencyStop

from flight_recorder_check import inspect
from supervisor_check import Monitor


def run(check, folder):
    host = check.host('piper_controller')
    params = check.node.create_client(GetParameters, '/piper_controller/get_parameters')
    values = host.call(params, GetParameters.Request(names=['execution_mode', 'inline_rt_budget_us'])).values
    assert values[0].string_value == 'inline_rt' and values[1].integer_value == 1000
    check.wait(lambda: check.ok() and len(check.devices) == 7, 'inline_rt monitored')
    names = [f'joint{i}' for i in range(1, 7)] + ['gripper']
    target = [.18, .18, -.18, .14, .13, .14, .04]
    check.track(host, names, target)
    target[0] = -.25
    host.stream(names, target)
    check.wait(lambda: check.positions['joint1'] < .12, 'in motion')
    assert host.call(host.estop, EmergencyStop.Request(enable=True)).success
    check.wait(lambda: check.alert.state == 3 and check.system['piper_controller'] == 5
               and host.state.stop_phase_state == 2, 'supervisor HOST_ESTOP')
    assert not host.recover().accepted and host.submit(0, names, target).reason_code == 13
    pattern = 'piper_controller_emergency_stop_*.mcap'
    check.wait(lambda: any(folder.glob(pattern)), 'automatic dump')
    path, = folder.glob(pattern)
    meta, frames = inspect(path, True, 'emergency_stop', True, 100)
    trigger = next(frame for frame in frames if frame['seq'] == meta['trigger_seq'])
    assert all(frame['exec_ns'] > 0 for frame in frames)
    for idx, name in enumerate(meta['cmd_names']):
        row = meta['obs_names'].index(name)
        assert trigger['obs_valid'][row] and trigger['cmd'][idx] == trigger['obs'][row]
    print('PASS same-frame measured hold, positive exec_ns for', len(frames), 'frames')
    assert host.call(host.estop, EmergencyStop.Request(enable=False)).success
    check.wait(lambda: host.state.protection_reason == 'emergency_stop_latched', 'released but latched')
    assert host.submit(0, names, target).reason_code == 13
    assert host.recover().accepted
    check.wait(lambda: check.ok() and not host.state.protection_latched, 'supervisor recovered')
    check.track(host, names, target)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('verify_inline_rt')
    try:
        run(Monitor(node, '/supervisor/alerts'), Path(sys.argv[1]))
    finally:
        node.destroy_node()
        rclpy.shutdown()
