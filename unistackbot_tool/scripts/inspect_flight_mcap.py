#!/usr/bin/env python3
"""Verify unchunked UniStackBot flight MCAP v0 files using only the standard library."""
import argparse
import json
import math
from pathlib import Path
import struct
import zlib

MAGIC = b'\x89MCAP0\r\n'


def check(condition, message):
    if not condition:
        raise ValueError(message)


def invalid_number(value):
    raise ValueError(f'invalid JSON number {value}')


def decode(data):
    return json.loads(data, parse_constant=invalid_number)


class Cursor:
    def __init__(self, data):
        self.data = data
        self.pos = 0

    def take(self, size):
        start = self.pos
        self.pos += size
        check(self.pos <= len(self.data), 'truncated field')
        return self.data[start:self.pos]

    def fields(self, fmt):
        return struct.unpack('<' + fmt, self.take(struct.calcsize('<' + fmt)))

    def string(self):
        return self.take(self.fields('I')[0]).decode('utf-8')

    def mapping(self):
        entries = Cursor(self.take(self.fields('I')[0]))
        values = {}
        while entries.pos < len(entries.data):
            key = entries.string()
            check(key not in values, 'duplicate map key')
            values[key] = entries.string()
        return values


def read_flight(path):
    data = Path(path).read_bytes()
    check(data[:8] == data[-8:] == MAGIC, 'invalid MCAP magic')
    offset, summary, frames, ops = 8, None, [], []
    originals = {}
    while offset < len(data) - 8:
        op, size = struct.unpack_from('<BQ', data, offset)
        end = offset + 9 + size
        check(end <= len(data) - 8, 'record exceeds data boundary')
        cur = Cursor(data[offset + 9:end])
        ops.append(op)
        if op == 1:
            check(cur.string() == 'unistackbot_flight' and
                  cur.string() == 'unistackbot_common/flight_recorder', 'unexpected header')
        elif op in (3, 4):
            if summary is not None:
                check(cur.data == originals.get(op), 'summary schema or channel mismatch')
            else:
                originals[op] = cur.data
            if op == 3:
                check(cur.fields('H') == (1,) and cur.string() == 'unistackbot.rt_flight.v1'
                      and cur.string() == 'jsonschema', 'invalid schema')
                schema = decode(cur.string())
                check(schema['type'] == 'object', 'invalid schema type')
            else:
                check(cur.fields('HH') == (1, 1), 'invalid channel')
                topic = cur.string()
                check(cur.string() == 'json', 'invalid encoding')
                channel = cur.mapping()
        elif op == 12:
            name = cur.string()
            check(name == 'unistackbot.flight_summary', 'invalid metadata name')
            meta = cur.mapping()
            index = (offset, end - offset)
            for key in ('obs_names', 'cmd_names'):
                meta[key] = decode(meta[key])
                check(isinstance(meta[key], list) and all(isinstance(s, str) for s in meta[key]), key)
            for key in ('trigger_seq', 'dropped_dumps'):
                meta[key] = int(meta[key])
                check(meta[key] >= 0, key)
            check(0 < float(meta['dt_s']) < math.inf, 'invalid dt_s')
            check(topic == '/' + meta['host_name'] + '/rt_flight' and
                  all(channel[key] == meta[key] for key in ('host_name', 'algorithm')), 'metadata mismatch')
        elif op == 5:
            cid, seq, stamp, publish = cur.fields('HIQQ')
            frame = decode(cur.take(size - cur.pos))
            check(cid == 1 and stamp == publish == frame['t_ns'] and
                  seq == frame['seq'] & 0xffffffff, 'message envelope mismatch')
            check(schema['properties'].keys() <= frame.keys(), 'missing JSON field')
            check(len(frame['obs']) == len(frame['obs_valid']) == len(meta['obs_names'])
                  and len(frame['cmd']) == len(meta['cmd_names']), 'wrong frame dimensions')
            check(all(type(frame[k]) is bool for k in ('estop_active', 'estop_latched',
                      'anchored', 'protection_latched')) and all(type(v) is bool for v in frame['obs_valid']),
                  'invalid state flags')
            check(all(v is None or (type(v) in (int, float) and math.isfinite(v))
                      for values in (frame['obs'], frame['cmd']) for v in values), 'invalid sample')
            frames.append(frame)
        elif op == 15:
            check(cur.fields('I')[0] == zlib.crc32(data[:offset]), 'DataEnd CRC mismatch')
            summary = end
        elif op == 11:
            check(frames, 'empty recording')
            stats = cur.fields('QHIIIIQQIHQ')
            check(stats == (len(frames), 1, 1, 0, 1, 0, frames[0]['t_ns'], frames[-1]['t_ns'],
                            10, 1, len(frames)), 'statistics mismatch')
        elif op == 13:
            check(cur.fields('QQ') == index and cur.string() == name, 'metadata index mismatch')
        elif op == 2:
            start, offsets, crc = cur.fields('QQI')
            check(summary == start and offsets == 0 and end + 8 == len(data), 'footer mismatch')
            check(zlib.crc32(data[start:end - 4]) == crc, 'Summary CRC mismatch')
        else:
            raise ValueError(f'unexpected record {op}')
        check(cur.pos == size, f'trailing fields in record {op}')
        offset = end
    check(ops == [1, 3, 4, 12] + [5] * len(frames) + [15, 3, 4, 11, 13, 2], 'invalid record order')
    check(any(f['seq'] == meta['trigger_seq'] for f in frames), 'trigger outside recording')
    return meta, frames


def timing(frames, key):
    values = sorted(f[key] for f in frames)
    return '/'.join(f'{values[math.ceil(len(values)*p)-1]/1000:.3f}' for p in (.5, .99, 1))


def inspect(path, monotonic=False, trigger=None, hold=False, min_post=0):
    meta, frames = read_flight(path)
    seq = meta['trigger_seq']
    continuous = all(b['seq'] == a['seq'] + 1 and b['t_ns'] > a['t_ns']
                     for a, b in zip(frames, frames[1:]))
    check(continuous or not monotonic, 'non-contiguous sequence or timestamp')
    check(not trigger or meta['trigger_reason'] == trigger, 'wrong trigger')
    print(f"{path} CRC=OK host={meta['host_name']} reason={meta['trigger_reason']} "
          f"frames={len(frames)} seq={frames[0]['seq']}..{frames[-1]['seq']} "
          f"trigger={seq} continuous={continuous} dropped={meta['dropped_dumps']}")
    print(f"us P50/P99/max period={timing(frames, 'period_ns')} exec={timing(frames, 'exec_ns')}")
    for a, b in zip(frames, frames[1:]):
        for field in ('estop_active', 'estop_latched', 'protection_latched'):
            if a[field] != b[field]:
                print(f"{field}={b[field]} seq={b['seq']} obs={a['obs']} -> {b['obs']}")
    if hold:
        i = next(i for i, f in enumerate(frames) if f['seq'] == seq)
        before, after = frames[:i], frames[i:]
        positions = [k for k, n in enumerate(meta['cmd_names']) if n.endswith('/position')]
        check(continuous and positions and before and not before[-1]['estop_active'], 'no pre-stop window')
        check(any(f['cmd'][k] != before[-1]['cmd'][k] for f in before for k in positions),
              'no commanded motion before stop')
        check(len(after) > min_post and all(f['estop_active'] and f['estop_latched'] and
              f['protection_latched'] and f['stop_phase_state'] == 2 for f in after), 'incomplete stop window')
        for k in positions:
            value = after[0]['cmd'][k]
            check(value is not None and all(f['cmd'][k] == value for f in after), 'held position drift')
        print(f"PASS held post_frames={len(after)-1} obs={after[0]['obs']} -> {after[-1]['obs']}")
    return meta, frames


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path')
    parser.add_argument('--assert-monotonic', action='store_true')
    parser.add_argument('--assert-trigger', choices=['manual', 'emergency_stop', 'protection_latched'])
    parser.add_argument('--assert-estop-hold', action='store_true')
    parser.add_argument('--min-post', type=int, default=0)
    args = parser.parse_args()
    try:
        inspect(args.path, args.assert_monotonic, args.assert_trigger, args.assert_estop_hold, args.min_post)
    except (ValueError, KeyError, TypeError, OSError, struct.error, UnboundLocalError) as exc:
        parser.error(str(exc))
