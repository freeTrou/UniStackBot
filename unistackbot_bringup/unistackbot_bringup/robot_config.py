"""Resolve a unistackbot.robot/1 manifest before creating launch actions."""
from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass
class RobotConfig:
    robot: str
    backend: str
    model: Path
    controllers: dict
    active: list
    inactive: list
    use_supervisor: bool = False


def mapping(value, field):
    if not isinstance(value, dict):
        raise ValueError(f'{field} must be a mapping')
    return value


def read_yaml(path):
    with path.open() as stream:
        return mapping(yaml.safe_load(stream), str(path))


def resolve_file(value, directory, share):
    if not isinstance(value, str) or not value:
        raise ValueError(f'expected a file path relative to {directory}')
    if value.startswith('package://'):
        package, _, rel = value[len('package://'):].partition('/')
        if not package or not rel or Path(rel).is_absolute() or '..' in Path(rel).parts:
            raise ValueError(f'invalid package path: {value}')
        path = Path(share(package)) / rel
    else:
        path = directory / Path(value).expanduser()
    if not path.is_file():
        raise ValueError(f'file not found: {path}')
    return path.resolve()


EXECUTION_FIELDS = ('execution_mode', 'inline_rt_budget_us',
                    'inline_rt_max_consecutive_overruns', 'inline_rt_overrun_policy')


def validate_execution(params):
    for key, choices in [('execution_mode', ('async_worker', 'inline_rt')),
                         ('inline_rt_overrun_policy', ('latch_hold', 'warn_only'))]:
        if key in params and params[key] not in choices:
            raise ValueError(f'{key} must be one of {choices}')
    for key, low, high in [('inline_rt_budget_us', 0, (2**63 - 1) // 1000),
                           ('inline_rt_max_consecutive_overruns', 1, 2**63 - 1)]:
        if key in params and (type(params[key]) is not int or not low <= params[key] <= high):
            raise ValueError(f'{key} must be an integer in [{low}, {high}]')


def load_robot(share, *, robot='', config='', backend='', mode='single', algorithm_mode='internal',
              algorithm='', state_publish_rate_hz='', real_description='', use_supervisor='', execution_mode=''):
    root = Path(share('unistackbot_bringup')) / 'config/robots'
    try:
        if config:
            path = resolve_file(config, Path.cwd(), share)
        elif robot and robot != '..' and Path(robot).name == robot:
            path = resolve_file('robot.yaml', root / robot, share)
        else:
            raise ValueError('specify robot or config')
    except (LookupError, ValueError) as error:
        available = ', '.join(sorted(p.parent.name for p in root.glob('*/robot.yaml')))
        raise ValueError(f'{error}; available robots: {available}') from error

    spec = read_yaml(path)
    if spec.get('schema') != 'unistackbot.robot/1':
        raise ValueError(f'{path}: expected schema unistackbot.robot/1')
    name = spec.get('robot')
    if not isinstance(name, str) or not name.strip():
        raise ValueError(f'{path}: missing robot name')
    runtime = mapping(spec.get('runtime', {}), 'runtime')
    supervisor = runtime.get('supervisor', False)
    if not isinstance(supervisor, bool):
        raise ValueError('runtime.supervisor must be a boolean')
    if use_supervisor not in ('', 'true', 'false'):
        raise ValueError('use_supervisor must be true or false')
    if use_supervisor:
        supervisor = use_supervisor == 'true'
    backend = backend or runtime.get('default_backend', 'mock')
    if backend not in ('mock', 'mujoco', 'gz', 'real'):
        raise ValueError(f'unsupported backend: {backend}')
    description = mapping(spec.get('description'), 'description')
    model = resolve_file((real_description or description.get('real')) if backend == 'real'
                         else description.get('sim'), path.parent, share)
    controllers = read_yaml(resolve_file(spec.get('controllers_file'), path.parent, share))
    manager = mapping(mapping(controllers.get('controller_manager'), 'controller_manager')
                      .get('ros__parameters'), 'controller_manager.ros__parameters')
    if 'update_rate_hz' in runtime:
        rate = runtime['update_rate_hz']
        if type(rate) is not int or rate <= 0:
            raise ValueError('update_rate_hz must be a positive integer')
        manager['update_rate'] = rate
        if '/**' in controllers:
            controllers['/**']['ros__parameters']['update_rate'] = rate
    modes = mapping(spec.get('modes'), 'modes')
    if mode not in modes or algorithm_mode not in mapping(modes[mode], mode):
        raise ValueError(f'{name}: undefined mode {mode}/{algorithm_mode}')
    plan = mapping(modes[mode][algorithm_mode], 'mode configuration')
    active, inactive = plan.get('active'), plan.get('inactive', [])
    if not isinstance(active, list) or not active or not isinstance(inactive, list):
        raise ValueError('expected non-empty active list and optional inactive list')
    hosts = active + inactive
    if not all(isinstance(h, str) and h for h in hosts) or len(set(hosts)) != len(hosts):
        raise ValueError('host names must be unique across active and inactive')
    overrides = mapping(plan.get('overrides', {}), 'overrides')
    if set(overrides) - set(hosts):
        raise ValueError('overrides must refer to hosts in the selected mode')
    for host in hosts:
        if mapping(manager.get(host), f'controller_manager.{host}').get('type') != 'unistackbot_controller/UnifiedController':
            raise ValueError(f'{host} is not registered as a UnifiedController')
        # Break YAML aliases so overrides for one host cannot mutate a sibling.
        controllers[host] = deepcopy(mapping(controllers.get(host), host))
        params = mapping(controllers[host].get('ros__parameters'), host)
        params.setdefault('health_source_mode', 'strict' if backend in ('mock', 'real') else 'derived_from_host_clock')
        params.update({key: runtime[key] for key in ('state_publish_rate_hz', 'estop_topic', *EXECUTION_FIELDS) if key in runtime})
        override = mapping(overrides.get(host, {}), f'overrides.{host}')
        flight = {}
        for source in (params, runtime, override):
            flight.update(mapping(source.get('flight_recorder', {}), 'flight_recorder'))
        params.update(override)
        if execution_mode != '':
            params['execution_mode'] = execution_mode
        validate_execution(params)
        if flight:
            for key, value in flight.items():
                if key in ('enabled', 'lock_memory'):
                    valid = type(value) is bool
                elif key in ('capacity', 'post_trigger_frames'):
                    valid = type(value) is int and value >= (1 if key == 'capacity' else 0)
                else:
                    valid = key == 'output_dir' and isinstance(value, str) and value.strip()
                if not valid:
                    raise ValueError(f'{host}: invalid flight_recorder.{key}')
            params['flight_recorder'] = flight
        if algorithm and host in active:
            params['algorithm'] = algorithm
        if state_publish_rate_hz != '':
            params['state_publish_rate_hz'] = float(state_publish_rate_hz)
        if 'state_publish_rate_hz' in params:
            rate = params['state_publish_rate_hz']
            if type(rate) not in (float, int) or not 0 < rate <= 500:
                raise ValueError(f'{host}: expected 0 < state_publish_rate_hz <= 500')
            params['state_publish_rate_hz'] = float(rate)
        params['private_config_path'] = str(resolve_file(params.get('private_config_path'), path.parent, share))
    # Only the selected active hosts share the current controller manager cycle.
    inline = [controllers[h]['ros__parameters'] for h in active
              if controllers[h]['ros__parameters'].get('execution_mode') == 'inline_rt']
    if inline:
        rate = manager.get('update_rate', controllers.get('/**', {}).get('ros__parameters', {}).get('update_rate'))
        if type(rate) is not int or rate <= 0:
            raise ValueError('inline_rt requires a positive integer controller_manager update_rate')
        period_us = 1e6 / rate
        total = 0
        for params in inline:
            dt = params.get('dt_s', 0.002)
            if type(dt) not in (float, int) or not 2 <= dt * 1e6 < (2**63 - 1) // 1000:
                raise ValueError('invalid inline_rt dt_s')
            budget = params.get('inline_rt_budget_us', int(0.5 * dt * 1e6))
            if budget > min(period_us, dt * 1e6):
                raise ValueError('inline_rt_budget_us exceeds the cycle period')
            total += budget
        if total > 0.5 * period_us + 1e-6:
            raise ValueError(f'inline_rt hosts share one serial CM cycle: {total} us total. '
                             f'Split budgets to <= 50% ({period_us / 2:g} us) or use async_worker')
    return RobotConfig(name, backend, model, controllers, active, inactive, supervisor)
