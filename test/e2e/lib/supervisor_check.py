"""Black-box checks of the supervisor's three domains and lifecycle handling."""
import sys
import time

import rclpy
from control_msgs.msg import DynamicJointState, InterfaceValue
from std_msgs.msg import Bool
from unistackbot_interface.msg import ControlState, SystemAlert
from unistackbot_sim_control.srv import SetFeedbackValid

from r1_pro_multimorphology import Robot, SINGLE, SPLIT, latched, release


class Monitor(Robot):
    def __init__(self, node, topic):
        super().__init__(node)
        self.alert = None
        self.system = {}
        self.devices = {}
        self.buses = {}
        self.history = []
        self.alerts = node.create_subscription(SystemAlert, topic, self.receive, 10)

    def receive(self, msg):
        def domain(key):
            names, codes, counts = (getattr(msg, key + '_' + suffix)
                                    for suffix in ('locations', 'codes', 'counts'))
            assert len(set(names)) == len(names) == len(codes) == len(counts)
            return dict(zip(names, codes))

        self.alert = msg
        self.system = domain('system')
        self.devices = domain('device')
        self.buses = domain('bus')
        self.history.append((msg.state, self.system))

    def ok(self):
        return self.alert and self.alert.state == SystemAlert.STATE_OK

    def split(self):
        self.ready(True)
        expected = dict.fromkeys(['joint_states', *SPLIT, *SINGLE], 0)
        self.wait(lambda: self.ok() and self.system == expected and len(self.devices) == 24,
                  'all five hosts healthy, 24 unique resources')
        start = time.monotonic()
        self.stop.publish(Bool(data=True))
        self.wait(lambda: self.alert.state == SystemAlert.STATE_FAULT and
                  all(self.system[h] == 5 for h in SPLIT), 'four HOST_ESTOP within 1s', 1)
        elapsed = time.monotonic() - start
        assert elapsed < 1
        print(f'Broadcast to FAULT: {elapsed:.3f}s')
        self.wait(lambda: all(latched(self.clients[h]) for h in SPLIT), 'four active hosts holding')
        for h in SPLIT:
            release(self.clients[h])
        self.wait(self.ok, 'active set recovered')
        self.exchange(SPLIT, SINGLE)
        self.wait(lambda: self.ok() and self.system == expected and len(self.devices) == 24,
                  'whole body recovered')
        self.history.clear()
        end = time.monotonic() + 1.3
        self.wait(lambda: time.monotonic() >= end, 'past silence threshold')
        assert len(self.history) >= 30
        assert all(state == 1 and codes == expected for state, codes in self.history)
        print('PASS no false silence in', len(self.history), 'alerts')

    def feedback(self):
        host = self.host('piper_controller')
        self.wait(lambda: self.ok() and len(self.devices) == 7, 'seven resources healthy')
        inject = self.node.create_client(SetFeedbackValid, '/sim_control/set_feedback_valid')

        def feedback(valid):
            req = SetFeedbackValid.Request(joint_names=['joint1'], valid=[valid])
            assert host.call(inject, req).success

        # The joint adapter latches observation loss while tracking a target.
        host.stream([f'joint{i}' for i in range(1, 7)] + ['gripper'], [.15, .1, -.1, .1, .1, .1, .03])
        self.wait(lambda: self.positions['joint1'] > .01, 'tracking before injection')
        feedback(False)
        self.wait(lambda: self.devices.get("joint1") == 20, "invalid resource reported")
        self.wait(lambda: self.alert.state == 3 and self.system['piper_controller'] == 6 and
                  {n: c for n, c in self.devices.items() if c} == {'joint1': 20} and not self.buses,
                  'HOST_PROTECTION + joint1 FEEDBACK_INVALID only')
        idx = self.alert.device_locations.index('joint1')
        self.wait(lambda: self.alert.device_counts[idx] >= 2, 'invalid count accumulating')
        feedback(True)
        self.wait(lambda: self.devices['joint1'] == 0 and all(host.state.observation_valid)
                  and host.state.controller_state == 3,
                  'joint1 valid')
        assert host.recover().accepted
        self.wait(lambda: self.ok() and self.devices['joint1'] == 0 and self.alert.device_counts[idx] >= 2,
                  'recovered, cumulative count preserved')

    def loopback(self):
        values = []

        def receive(msg):
            for name, row in zip(msg.joint_names, msg.interface_values):
                if name == 'udp' and 'bus_state' in row.interface_names:
                    values.append(row.values[row.interface_names.index('bus_state')])

        self.node.create_subscription(DynamicJointState, '/dynamic_joint_states', receive, 1)
        self.host('arm_controller')
        self.wait(lambda: self.ok() and self.buses == {'udp': 0} and len(self.devices) == 6
                  and values and values[-1] == 2., 'RobotSystem udp/bus_state Enabled, six healthy devices')

    def probe(self):
        state = self.node.create_publisher(ControlState, '/probe/state', 1)
        bus = self.node.create_publisher(DynamicJointState, '/probe/dynamic', 1)
        pause = self.node.create_publisher(Bool, '/probe/paused', 1)
        self.wait(lambda: self.alert and self.alert.state == 0 and
                  all(p.get_subscription_count() for p in (state, bus, pause)), 'unknown before first source')
        frame = ControlState(anchored=True, observation_names=['axis', 'axis'],
                             observation_valid=[True, False])
        timer = self.node.create_timer(.04, lambda: state.publish(frame))
        self.wait(lambda: self.devices == {'axis': 20} and not self.buses, 'duplicate rows use AND')
        frame.observation_valid = [False, False]
        self.wait(lambda: self.buses == {'probe:bus': 10}, 'all rows invalid fallback')

        def send(value):
            row = InterfaceValue(interface_names=['bus_state'], values=[value])
            bus.publish(DynamicJointState(joint_names=['line'], interface_values=[row]))

        send(0.)
        self.wait(lambda: self.buses == {'line': 0}, 'explicit initial Unknown supersedes fallback')
        frame.observation_valid = [True, True]
        self.wait(self.ok, 'observations restored')
        send(1.)
        ready_by = time.monotonic() + .1
        self.wait(lambda: time.monotonic() >= ready_by and self.ok(), 'Ready')
        send(0.)
        self.wait(lambda: self.buses == {'line': 10} and self.alert.state == 2, 'Ready to Unknown')
        send(4.)
        self.wait(lambda: self.buses == {'line': 11} and self.alert.state == 3, 'link down')
        send(2.)
        self.wait(self.ok, 'Enabled')
        frame.controller_state = 4
        frame.protection_latched = True
        self.wait(lambda: self.system['probe'] == 8, 'fault outranks protection')
        frame.protection_reason = 'emergency_stop_latched'
        self.wait(lambda: self.system['probe'] == 5, 'latched stop outranks fault')
        self.node.destroy_timer(timer)
        self.wait(lambda: self.system['probe'] == 7 and self.alert.state == 3, 'active silence outranks stop')
        pause.publish(Bool(data=True))
        self.wait(lambda: self.alert.state == 4 and not any(self.system.values()), 'paused')
        pause.publish(Bool(data=False))
        self.wait(lambda: self.system['probe'] == 5, 'resume reanchors timeouts')
        state.publish(ControlState(anchored=False))
        self.wait(lambda: self.ok() and not self.devices, 'inactive releases observations')
        self.history.clear()
        end = time.monotonic() + .6
        self.wait(lambda: time.monotonic() >= end, 'silent standby')
        assert self.history and all(s == 1 and codes['probe'] == 0 for s, codes in self.history)


if __name__ == '__main__':
    rclpy.init()
    case = sys.argv[1]
    monitor = Monitor(rclpy.create_node('verify_supervisor'),
                      '/probe/alerts' if case == 'probe' else '/supervisor/alerts')
    try:
        checks = {'split': monitor.split, 'feedback': monitor.feedback,
                  'probe': monitor.probe, 'loopback': monitor.loopback}
        checks[case]()
    finally:
        monitor.node.destroy_node()
        rclpy.shutdown()
