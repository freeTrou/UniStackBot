#!/usr/bin/env python3
"""UnifiedController streaming, admission, telemetry and recovery client."""
import argparse
import time
import uuid

import rclpy
from unistackbot_interface.msg import Command, ControlState, InterfaceReference
from unistackbot_interface.srv import EmergencyStop, Recover, SubmitCommand


class HostClient:
    def __init__(self, node, host):
        self.node = node
        self.state = None
        self.session = list(uuid.uuid4().bytes)
        self.sequence = 0
        prefix = '/' + host.strip('/')
        self.publisher = node.create_publisher(Command, prefix + '/command', 1)
        self.subscription = node.create_subscription(ControlState, prefix + '/state', self._state, 1)
        self.submitter = node.create_client(SubmitCommand, prefix + '/submit_command')
        self.estop = node.create_client(EmergencyStop, prefix + '/emergency_stop')
        self.recovery = node.create_client(Recover, prefix + '/recover')

    def _state(self, msg):
        self.state = msg

    def message(self, kind, names=(), values=()):
        command = Command()
        self.sequence += 1
        command.identity.session_id = self.session
        command.identity.request_id = list(uuid.uuid4().bytes)
        command.identity.source_sequence = self.sequence
        command.identity.generated_ns = time.monotonic_ns()
        command.identity.valid_for_ns = 1_000_000_000
        command.cmd_type = kind
        command.joint_targets = list(names)
        command.values = list(values)
        command.speed_rate = 1.0
        return command

    def direct(self, refs):
        cmd = self.message(12)
        cmd.identity.valid_for_ns = cmd.identity.generated_ns = 0
        cmd.direct_refs = list(refs)
        self.publisher.publish(cmd)

    def stream(self, names, values):
        self.publisher.publish(self.message(0, names, values))

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(f'service unavailable: {client.srv_name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=7)
        if not future.done():
            raise TimeoutError(client.srv_name)
        return future.result()

    def submit(self, kind, names=(), values=()):
        return self.call(self.submitter, SubmitCommand.Request(command=self.message(kind, names, values)))

    def recover(self):
        req = Recover.Request(session_id=self.session, request_id=list(uuid.uuid4().bytes), intent='recover_from_stop')
        return self.call(self.recovery, req)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('controller', help='UnifiedController instance name')
    parser.add_argument('action', choices=['stream', 'submit', 'stop', 'recover', 'state', 'direct', 'estop'])
    parser.add_argument('targets', nargs='*', metavar='joint=value')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('demo_host_client')
    try:
        client = HostClient(node, args.controller)
        pairs = [s.split('=', 1) for s in args.targets]
        names, values = [p[0] for p in pairs], [float(p[1]) for p in pairs]
        if args.action in ('stream', 'state', 'direct'):
            deadline = time.monotonic() + 8
            while client.state is None or not client.publisher.get_subscription_count():
                if time.monotonic() >= deadline:
                    raise TimeoutError(args.controller)
                rclpy.spin_once(node, timeout_sec=.1)
            if args.action == 'state':
                print(client.state)
            else:
                if args.action == 'direct':
                    client.direct([InterfaceReference(resource=n, channel=0, value=v)
                                   for n, v in zip(names, values)])
                else:
                    client.stream(names, values)
                client.publisher.wait_for_all_acked(rclpy.duration.Duration(seconds=1))
        elif args.action == 'estop':
            response = client.call(client.estop, EmergencyStop.Request(enable=True))
            print(response.message)
            return int(not response.success)
        elif args.action == 'recover':
            response = client.recover()
            print(response)
            return int(not response.accepted)
        else:
            response = client.submit(6 if args.action == 'stop' else 0, names, values)
            print(response)
            return int(response.admission != 1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
