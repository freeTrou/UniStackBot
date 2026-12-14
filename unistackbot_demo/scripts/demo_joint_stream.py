#!/usr/bin/env python3
"""Stream one measured-position round trip through a UnifiedController."""
import argparse
import math
import time

import rclpy
import yaml
from rcl_interfaces.srv import GetParameters
from demo_host_client import HostClient, InterfaceReference


def read_bindings(client, args):
    """ControlState carries names and values, but kind and unit are node parameters."""
    keys = ['algorithm', 'private_config_path', 'command_resources', 'command_interface',
            'command_bindings.resource', 'command_bindings.channel',
            'observation_bindings.resource', 'observation_bindings.kind', 'observation_bindings.unit']
    service = client.node.create_client(GetParameters, '/' + args.controller.strip('/') + '/get_parameters')
    values = client.call(service, GetParameters.Request(names=keys)).values
    params = dict(zip(keys, values))
    plugin = 'joint_position_adapter' if args.cmd_type == 'joint_servo' else 'external_algorithm_adapter'
    if params['algorithm'].string_value != plugin:
        raise ValueError(f'{args.cmd_type} requires {plugin}')
    with open(params['private_config_path'].string_value, encoding='utf-8') as config:
        limits = yaml.safe_load(config)['joints']
    resources = params['command_bindings.resource'].string_array_value
    channels = params['command_bindings.channel'].string_array_value
    if not resources:
        resources = params['command_resources'].string_array_value
        channels = [params['command_interface'].string_value or 'position'] * len(resources)
    names = [name for name, kind in zip(resources, channels) if kind == 'position']
    observations = zip(*(params['observation_bindings.' + k].string_array_value
                         for k in ('resource', 'kind', 'unit')))
    rows = {name: (i, unit) for i, (name, kind, unit) in enumerate(observations) if kind == 'position'}
    radians = {name for name in names if rows[name][1] == 'rad'}
    selected = radians if args.joints is None else {s.strip() for s in args.joints.split(',')}
    if not selected or not selected <= radians:
        raise ValueError(f'select radian position resources from {sorted(radians)}')
    return names, [rows[n][0] for n in names], selected, limits


def displacement(q, limit, amplitude):
    # At a one-sided limit choose the inward half-wave, never clip a commanded peak.
    low = float(limit['min'] if 'min' in limit else limit['min_pos'])
    high = float(limit['max'] if 'max' in limit else limit['max_pos'])
    if low <= q <= high:
        for delta in (amplitude, -amplitude):
            if low <= q + delta <= high:
                return delta
    raise ValueError(f'no room for {amplitude} rad from {q} in [{low}, {high}]')


def run(client, args):
    names, rows, selected, limits = read_bindings(client, args)
    deadline = time.monotonic() + 8
    while not (client.state and client.state.anchored and client.publisher.get_subscription_count()):
        if time.monotonic() >= deadline:
            raise TimeoutError('waiting for anchored state and command subscription')
        rclpy.spin_once(client.node, timeout_sec=.05)

    def measured():
        state = client.state
        if not state.configured_ok or not state.anchored or state.protection_latched:
            raise RuntimeError(f'controller unavailable: {state.protection_reason}')
        result = []
        for name, row in zip(names, rows):
            q = state.observation_values[row]
            if state.observation_names[row] != name or not state.observation_valid[row] or not math.isfinite(q):
                raise RuntimeError(f'invalid feedback for {name}')
            result.append(q)
        return result

    origin = measured()
    delta = [displacement(q, limits[n], args.amplitude) if n in selected else 0.
             for n, q in zip(names, origin)]
    moving = [i for i, d in enumerate(delta) if d]
    print('start_rad', {names[i]: origin[i] for i in moving}, 'amplitude_rad', dict(zip(names, delta)))
    # JointServo requires a complete vector, including stationary grippers.
    start = last_state_time = time.monotonic()
    previous = client.state
    peak_error = 0.
    travel = [0.] * len(names)
    count = 0
    tick = 0
    while True:
        now = time.monotonic()
        if client.state is not previous:
            last_state_time = now
            previous = client.state
        if now - last_state_time > .5:
            raise TimeoutError('state stream lost')
        due = start + min(tick / args.hz, args.duration)
        if now < due:
            rclpy.spin_once(client.node, timeout_sec=due - now)
            continue
        elapsed = 0. if count == 0 else min(now - start, args.duration)
        scale = .5 * (1. - math.cos(2. * math.pi * elapsed / args.duration))
        target = [q + d * scale for q, d in zip(origin, delta)]
        actual = measured()
        for i in moving:
            peak_error = max(peak_error, abs(target[i] - actual[i]))
            travel[i] = max(travel[i], (actual[i] - origin[i]) / delta[i])
        if args.cmd_type == 'joint_servo':
            client.stream(names, target)
        else:
            client.direct([InterfaceReference(resource=n, channel=0, value=q)
                           for n, q in zip(names, target)])
        count += 1
        if elapsed >= args.duration:
            break
        tick = max(tick + 1, int(elapsed * args.hz) + 1)

    hz = (count - 1) / (now - start)
    deadline = now + 4.
    stable = 0
    while time.monotonic() < deadline and stable < 3:
        before = client.state
        rclpy.spin_once(client.node, timeout_sec=.05)
        if client.state is before:
            continue
        actual = measured()
        error = max(abs(actual[i] - origin[i]) for i in moving)
        stable = stable + 1 if error < .005 else 0
    if not stable:
        raise RuntimeError('no settled feedback within 0.005 rad')
    print('end_rad', {names[i]: actual[i] for i in moving})
    print(f'{args.cmd_type} frames={count} actual_hz={hz:.2f} max_tracking_error_rad={peak_error:.7f} '
          f'min_excursion_ratio={min(travel[i] for i in moving):.4f} return_error_rad={error:.7f}')
    if stable < 3 or any(travel[i] < .8 for i in moving):
        raise RuntimeError('incomplete excursion or return')
    print('PASS')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', '--host', default='piper_controller')
    parser.add_argument('--hz', type=float, default=50.)
    parser.add_argument('--duration', type=float, default=6.)
    parser.add_argument('--amplitude', type=float, default=.15, help='positive excursion in radians')
    parser.add_argument('--joints', help='comma-separated subset of radian position resources')
    parser.add_argument('--cmd-type', choices=['joint_servo', 'direct_ref'], default='joint_servo')
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.hz, args.duration, args.amplitude)):
        parser.error('hz, duration and amplitude must be positive and finite')
    if args.hz * args.duration < 2:
        parser.error('need at least two intervals for a round trip')
    rclpy.init()
    node = rclpy.create_node('demo_joint_stream')
    try:
        run(HostClient(node, args.controller), args)
    except (RuntimeError, ValueError, OSError, KeyError, IndexError) as exc:
        parser.exit(1, f'joint stream failed: {exc}\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
