#!/usr/bin/env python3
"""Read-only Linux preflight and measured execution margin check (microseconds)."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import resource
import subprocess
import sys


def read(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return ''


def preflight(cpus):
    checks = []

    def add(name, value, ok, hint, missing=False):
        checks.append(dict(check=name, value=value, status='FAIL' if missing else 'PASS' if ok else 'WARN',
                           hint='' if ok and not missing else hint))

    kernel = os.uname()
    rt = read('/sys/kernel/realtime') == '1' or 'PREEMPT_RT' in kernel.version
    add('PREEMPT_RT', f'{kernel.release} RT={rt}', rt, 'Boot a PREEMPT_RT kernel and check uname -v')
    runtime, period = [read('/proc/sys/kernel/sched_rt_' + key + '_us') for key in ('runtime', 'period')]
    if runtime and period and int(period) > 0:
        ratio = 'disabled' if runtime == '-1' else f'{100 * int(runtime) / int(period):g}%'
        add('RT throttle', f'{runtime}/{period} us {ratio}', runtime != '-1',
            'Check independent watchdog and isolation before operating without throttling')
    else:
        add('RT throttle', 'unavailable', False, 'sysctl kernel.sched_rt_runtime_us kernel.sched_rt_period_us', True)
    args = read('/proc/cmdline').split()
    for key in ('isolcpus', 'nohz_full', 'rcu_nocbs'):
        mask = next((a.split('=', 1)[1] for a in args if a.startswith(key + '=')), '')
        ranges = [v.split('-') for v in mask.split(',') if re.fullmatch(r'\d+(-\d+)?', v)]
        covered = all(any(int(r[0]) <= c <= int(r[-1]) for r in ranges) for c in cpus)
        add(key, mask or 'absent', covered, f'Review {key}=<RT CPUs> in boot options, reserve housekeeping CPUs')
    allowed = os.sched_getaffinity(0)
    for c in cpus:
        base = Path(f'/sys/devices/system/cpu/cpu{c}')
        add(f'cpu{c} affinity', c in allowed, c in allowed, 'taskset -pc $$ and check cpuset', not base.exists())
        gov = read(base / 'cpufreq/scaling_governor')
        add(f'cpu{c} governor', gov or 'unknown', gov == 'performance',
            f'cpupower -c {c} frequency-set -g performance')
        idle = {}
        for state in sorted(base.glob('cpuidle/state*')):
            latency = read(state / 'latency')
            if read(state / 'disable') != '1':
                idle[state.name] = int(latency) if latency.isdigit() else None
        add(f'cpu{c} enabled idle us', idle or 'unknown', bool(idle) and all(
            v is not None and v <= 2 for v in idle.values()), f'cpupower -c {c} idle-info (check latency > 2 us)')
    status = dict(line.split(':', 1) for line in read('/proc/self/status').splitlines() if ':' in line)
    caps = int(status.get('CapEff', '0'), 16)
    mem = resource.getrlimit(resource.RLIMIT_MEMLOCK)[0]
    prio = resource.getrlimit(resource.RLIMIT_RTPRIO)[0]
    add('RLIMIT_MEMLOCK', f'{mem} bytes, CAP_IPC_LOCK={bool(caps & (1 << 14))}',
        mem == resource.RLIM_INFINITY or bool(caps & (1 << 14)), 'Check ulimit -l against full process size or LimitMEMLOCK=')
    add('SCHED_FIFO', f'rtprio={prio}, CAP_SYS_NICE={bool(caps & (1 << 23))}',
        prio != 0 or bool(caps & (1 << 23)), 'Check ulimit -r or LimitRTPRIO= for requested priority')
    return checks


def bench(args):
    if args.mcap:
        from inspect_flight_mcap import read_flight
        _, frames = read_flight(args.mcap)
        stats = {}
        for key in ('period_ns', 'exec_ns'):
            values = sorted(f[key] / 1000 for f in frames)
            if not values or values[-1] <= 0 or not all(math.isfinite(v) and v >= 0 for v in values):
                raise ValueError(f'no usable {key} data')
            stats[key[:-3] + '_us'] = [values[math.ceil(len(values) * p) - 1] for p in (.5, .99, .999, 1)]
        budget = args.budget_us or stats['period_us'][0] / 2
    else:
        if not args.plugin or not args.config or not args.host:
            raise ValueError('provide --mcap or --plugin with --config and --host')
        cmd = ['ros2', 'run', 'unistackbot_controller', 'qualify_algorithm_plugin',
               '--plugin', args.plugin, '--config', args.config, '--host', args.host,
               '--cycles', str(args.cycles), '--check-rt-safe']
        if args.budget_us:
            cmd.extend(['--budget-us', str(args.budget_us)])
        run = subprocess.run(cmd, text=True, stdout=subprocess.PIPE)
        stats = {}
        for line in run.stdout.splitlines():
            if line.startswith('TIMING '):
                _, key, *values = line.split()
                stats[key] = list(map(float, values))
        if not stats:
            raise ValueError(run.stdout or 'qualification failed')
        budget = float(re.search(r'budget_us=([0-9.eE+-]+)', run.stdout)[1])
        if run.returncode and stats['exec_us'][-1] < budget / 2:
            raise ValueError(run.stdout)
    passed = stats['exec_us'][-1] < budget / 2
    return dict(order=['P50', 'P99', 'P99.9', 'Max'], **stats, budget_us=budget,
                margin_2x='PASS' if passed else 'FAIL')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--preflight', action='store_true')
    mode.add_argument('--bench', action='store_true')
    parser.add_argument('--cpus', default=','.join(map(str, sorted(os.sched_getaffinity(0)))))
    parser.add_argument('--json', action='store_true')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--mcap')
    source.add_argument('--plugin')
    parser.add_argument('--config')
    parser.add_argument('--host')
    parser.add_argument('--cycles', type=int, default=5000)
    parser.add_argument('--budget-us', type=float)
    args = parser.parse_args()
    if args.budget_us is not None and not (math.isfinite(args.budget_us) and args.budget_us > 0):
        parser.error('expected positive finite --budget-us')
    if args.preflight:
        if not re.fullmatch(r'\d+(,\d+)*', args.cpus):
            parser.error('expected comma-separated CPU ids')
        result = preflight(list(map(int, args.cpus.split(','))))
        if not args.json:
            for row in result:
                print('{status:4} {check:22} {value} {hint}'.format(**row))
        failed = any(row['status'] == 'FAIL' for row in result)
    else:
        result = bench(args)
        failed = result['margin_2x'] != 'PASS'
        if not args.json:
            for key, value in result.items():
                print(key, value)
    if args.json:
        print(json.dumps(result))
    return int(failed)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, OSError, RuntimeError) as exc:
        print(f'FAIL {exc}', file=sys.stderr)
        sys.exit(1)
