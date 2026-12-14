"""Exercise enabled recorder on mock hardware, including independent MCAP decoding."""
import json
from pathlib import Path
import sys

import rclpy
from ament_index_python.packages import get_package_prefix
from mcap.reader import make_reader
from std_srvs.srv import Trigger
from unistackbot_interface.srv import EmergencyStop
from unistackbot_sim_control.srv import SetFeedbackValid

from host_closed_loop import Checks

sys.path.insert(0, str(Path(get_package_prefix('unistackbot_tool')) / 'lib/unistackbot_tool'))
from inspect_flight_mcap import inspect


def verify(path, reason):
    auto = reason != 'manual'
    meta, frames = inspect(path, True, reason, reason == 'emergency_stop', 150)
    assert meta['host_name'] == 'piper_controller' and meta['dropped_dumps'] == 0
    assert frames[-1]['seq'] == meta['trigger_seq'] + (150 if auto else 0)
    assert 0 < len(frames) <= 2048
    with path.open('rb') as stream:
        reader = make_reader(stream, validate_crcs=True)
        assert reader.get_summary().statistics.message_count == len(frames)
        assert list(reader.iter_metadata())[0].metadata['trigger_reason'] == reason
        count = 0
        for schema, channel, msg in reader.iter_messages():
            assert schema.encoding == 'jsonschema' and channel.topic == '/piper_controller/rt_flight'
            assert json.loads(msg.data) == frames[count]
            count += 1
        assert count == len(frames)
    print('PASS Python mcap', reason, count, flush=True)
    return frames


def run(check, folder):
    host = check.host('piper_controller')
    names = [f'joint{i}' for i in range(1, 7)] + ['gripper']
    target = [.18, .18, -.18, .14, .13, .14, .04]
    dump = check.node.create_client(Trigger, '/piper_controller/dump_flight_recorder')

    def automatic(reason):
        pattern = f'piper_controller_{reason}_*.mcap'
        check.wait(lambda: any(folder.glob(pattern)), reason + ' written')
        path, = folder.glob(pattern)
        return verify(path, reason)

    check.track(host, names, target)
    target[0] = -.25
    host.stream(names, target)
    check.wait(lambda: check.positions['joint1'] < .12, 'moving before emergency stop')
    assert host.call(host.estop, EmergencyStop.Request(enable=True)).success
    automatic('emergency_stop')
    assert host.call(host.estop, EmergencyStop.Request(enable=False)).success
    assert host.recover().accepted
    check.track(host, names, target)
    reply = host.call(dump, Trigger.Request())
    assert reply.success, reply.message
    print('PASS manual service', reply.message)
    path, count = reply.message.removeprefix('path=').rsplit(' frames=', 1)
    assert Path(path).parent == folder
    manual = verify(Path(path), 'manual')
    assert len(manual) == int(count) and not manual[-1]['protection_latched']
    assert manual[0]['cmd'] != manual[-1]['cmd']

    health = check.node.create_client(SetFeedbackValid, '/sim_control/set_feedback_valid')
    assert host.call(health, SetFeedbackValid.Request(joint_names=['joint1'], valid=[False])).success
    frames = automatic('protection_latched')
    assert frames[-151]['protection_latched'] and not frames[-151]['estop_active']
    assert not frames[-1]['obs_valid'][0]
    assert host.call(health, SetFeedbackValid.Request(joint_names=['joint1'], valid=[True])).success
    check.wait(lambda: host.state.observation_valid[0], 'feedback restored')
    assert host.recover().accepted
    assert not list(folder.glob('*.tmp')) and len(list(folder.glob('*.mcap'))) == 3


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('flight_recorder_acceptance')
    try:
        run(Checks(node), Path(sys.argv[1]))
    finally:
        node.destroy_node()
        rclpy.shutdown()
