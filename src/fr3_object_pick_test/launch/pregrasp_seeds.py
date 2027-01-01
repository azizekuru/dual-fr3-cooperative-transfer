"""Pregrasp IK seeds from config/pregrasp_seeds.yaml, as node parameters."""
import math
import os
from pathlib import Path

import yaml

_FILE = 'pregrasp_seeds.yaml'


def _path():
    here = Path(os.path.realpath(__file__)).parent
    for candidate in (here.parent / 'config' / _FILE, here.parent / 'share' / 'config' / _FILE):
        if candidate.is_file():
            return candidate
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('fr3_object_pick_test')) / 'config' / _FILE


def _joints(values):
    seed = [float(v) for v in values]
    if len(seed) != 7 or not all(math.isfinite(v) for v in seed):
        raise ValueError(f'Invalid pregrasp seed: {values}')
    return seed


def _override(name):
    text = os.environ.get(name)
    if not text:
        return None
    try:
        return _joints(text.split())
    except ValueError:
        return None


def enabled():
    """FR3_PREGRASP_SEEDS=0 ignores every recorded seed (left and right): each
    task then searches its postures from scratch. Explicit FR3_PROFILE_*SEED_*
    overrides still apply."""
    return os.environ.get('FR3_PREGRASP_SEEDS', '1') != '0'


def load():
    if not enabled():
        return {}
    with _path().open() as stream:
        return yaml.safe_load(stream) or {}


def left_seed(data, profile, source):
    """{'pregrasp_seed': [...]} for the left node, or {}."""
    seed = _override(f'FR3_PROFILE_SEED_{profile}_{source}')
    if seed is None:
        for entry in data.get('left') or []:
            if entry.get('profile') == profile and entry.get('source') == source:
                seed = _joints(entry['joints'])
                break
    return {'pregrasp_seed': seed} if seed else {}


def right_seeds(data, profile, target):
    """Per-task seed and the default list for a right node."""
    params = {}
    seed = _override(f'FR3_PROFILE_RIGHT_SEED_{profile}_{target}')
    if seed is None:
        for entry in data.get('right') or []:
            if entry.get('profile') == profile and entry.get('target') == target:
                seed = _joints(entry['joints'])
                break
    if seed:
        params['pregrasp_seed'] = seed
    defaults = [q for entry in data.get('right_default') or [] for q in _joints(entry['joints'])]
    if defaults:
        params['default_pregrasp_seeds'] = defaults
    return params
