"""Shared four-car configuration and topic contract, independent of ROS."""
import math
from pathlib import Path
import re
import yaml

PROJECT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = Path(__file__).with_name('fleet.yaml')
CONTROL_KEYS = ('max_speed', 'gain', 'lateral_accel', 'brake_accel', 'smooth', 'alpha')


def validate_config(config):
    if type(config.get('target_laps')) is not int or config['target_laps'] < 1:
        raise ValueError('target_laps must be a positive integer')
    cars = config.get('vehicles', [])
    if len(cars) != 4:
        raise ValueError('This scenario requires exactly four vehicles')
    names = []
    for car in cars:
        name = car.get('name', '')
        if not re.fullmatch(r'[a-z][a-z0-9_]*', name) or name in names:
            raise ValueError('Vehicle names must be unique ROS identifiers')
        names.append(name)
        for key in ('start', 'color'):
            if len(car.get(key, [])) != 3 or not all(math.isfinite(float(x)) for x in car[key]):
                raise ValueError(f'{name}: invalid {key}')
        if not all(0 <= x <= 1 for x in car['color']):
            raise ValueError('Colors must be RGB values in 0..1')
    for i, car in enumerate(cars):
        for other in cars[i+1:]:
            if math.dist(car['start'][:2], other['start'][:2]) < 1.:
                raise ValueError('Initial vehicles overlap or have less than one metre clearance')
    for environment in ('free', 'obstacles'):
        p = config['profiles'][environment]
        if p['controller'] not in ('fast', 'obstacles'):
            raise ValueError('Unknown LiDAR policy')
        if not all(math.isfinite(float(p[k])) for k in CONTROL_KEYS):
            raise ValueError('Controller parameters must be finite')
        if not (0 < p['max_speed'] <= 20 and 0 < p['gain'] and
                0 < p['lateral_accel'] and 0 < p['brake_accel'] and
                type(p['smooth']) is int and p['smooth'] > 0 and 0 < p['alpha'] <= 1):
            raise ValueError('Invalid controller limits')
    return config


def load_config(path=DEFAULT_CONFIG):
    return validate_config(yaml.safe_load(Path(path).read_text()))


def topics(name):
    return {key: f'/{name}/{key}' for key in
            ('scan', 'odom', 'drive', 'collision', 'status', 'timing_origin')}


def map_stem(environment):
    return PROJECT / 'results' / ('Sakhir_map' if environment == 'free' else 'Sakhir_obstacles_5')


def all_finished(states, names, target):
    return all(states.get(n) and not states[n].get('invalid', True)
               and len(states[n].get('laps', [])) >= target for n in names)


def physics_action(commands, names):
    """Preserve configuration/index order; never combine one car's inputs with another."""
    return [[float(commands[n][0]), float(commands[n][1])] for n in names]


def fresh_command(timestamp_ns, completed_steps, mode):
    return mode != 'lockstep' or timestamp_ns == completed_steps * 10_000_000
