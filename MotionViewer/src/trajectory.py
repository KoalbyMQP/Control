"""Strict, stdlib-only motion interchange. No interpolation across episodes."""
import json
import math
from pathlib import Path


def vector(value, size):
    if not isinstance(value, list) or len(value) != size:
        raise ValueError('invalid vector size')
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise ValueError('nonfinite/non-numeric vector')


class Validator:
    def __init__(self, meta):
        if meta.get('schema') != 'ava-motion-v1':
            raise ValueError('unsupported schema')
        names = meta['joint_names']
        if not names or len(set(names)) != len(names) or any(not isinstance(n, str) or not n for n in names):
            raise ValueError('joint names must be unique')
        if meta['quaternion_order'] != 'wxyz' or meta['units'] != {'angle': 'rad', 'length': 'm', 'time': 's'}:
            raise ValueError('unsupported units/quaternion convention')
        if meta['source_kind'] not in ('synthetic', 'isaac_runtime'):
            raise ValueError('source required')
        dt = meta['step_dt']
        if type(dt) not in (int, float) or not math.isfinite(dt) or dt <= 0:
            raise ValueError('invalid step_dt')
        ids = meta['env_ids']
        if not ids or len(set(ids)) != len(ids) or any(type(i) is not int or i < 0 for i in ids):
            raise ValueError('invalid env ids')
        self.meta, self.previous = meta, {}

    def frame(self, f):
        env, episode, step = f['env_id'], f['episode_id'], f['step']
        if type(env) is not int or env not in self.meta['env_ids']:
            raise ValueError('unknown env')
        if any(type(v) is not int or v < 0 for v in (episode, step)):
            raise ValueError('invalid counters')
        t = f['sim_time_s']
        if type(t) not in (int, float) or not math.isfinite(t) or abs(t-step*self.meta['step_dt']) > 1e-8:
            raise ValueError('time/step mismatch')
        vector(f['joint_pos_rad'], len(self.meta['joint_names']))
        vector(f['root_pos_w_m'], 3)
        vector(f['root_quat_wxyz'], 4)
        if abs(sum(x*x for x in f['root_quat_wxyz'])-1) > 1e-3:
            raise ValueError('non-unit quaternion')
        phase = f['phase']
        if phase not in ('initial', 'state', 'terminal', 'reset'):
            raise ValueError('invalid phase')
        if type(f['done']) is not bool or f['done'] != (phase == 'terminal'):
            raise ValueError('done/phase mismatch')
        if not isinstance(f['termination_reasons'], list) or any(not isinstance(x, str) for x in f['termination_reasons']):
            raise ValueError('invalid termination reasons')
        if bool(f['termination_reasons']) != f['done']:
            raise ValueError('missing/spurious termination reasons')
        prev = self.previous.get(env)
        if prev is None:
            if phase != 'initial' or step != 0 or episode != 0:
                raise ValueError('initial frame required')
        elif prev['phase'] == 'terminal':
            if phase != 'reset' or step != prev['step'] or episode != prev['episode_id']+1:
                raise ValueError('terminal must be followed by reset at same time')
        elif phase not in ('state', 'terminal') or step != prev['step']+1 or episode != prev['episode_id']:
            raise ValueError('invalid step/episode transition')
        self.previous[env] = dict(f)


class Writer:
    def __init__(self, directory, meta):
        self.validator = Validator(meta)
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        (self.directory/'manifest.json').write_text(json.dumps(meta, indent=2, allow_nan=False))
        self.file = (self.directory/'frames.jsonl').open('x')
        self.count = 0

    def append(self, frame):
        self.validator.frame(frame)
        self.file.write(json.dumps(frame, allow_nan=False)+'\n')
        self.file.flush()
        self.count += 1

    def close(self, status='incomplete'):
        if not self.file.closed:
            self.file.close()
            (self.directory/'result.json').write_text(json.dumps({'status': status, 'frames': self.count}))


def read(directory):
    directory = Path(directory)
    meta = json.loads((directory/'manifest.json').read_text())
    validator = Validator(meta)
    frames = []
    for line in (directory/'frames.jsonl').read_text().splitlines():
        f = json.loads(line)
        validator.frame(f)
        frames.append(f)
    result = json.loads((directory/'result.json').read_text())
    if result != {'status': 'completed', 'frames': len(frames)}:
        raise ValueError('incomplete or inconsistent recording')
    if set(validator.previous) != set(meta['env_ids']) or any(f['phase']=='terminal' for f in validator.previous.values()):
        raise ValueError('missing environment/reset')
    if len({f['step'] for f in validator.previous.values()}) != 1:
        raise ValueError('environments have unequal lengths')
    return meta, frames


def inspect(directory):
    meta, frames = read(directory)
    return {'source_kind': meta['source_kind'], 'joints': len(meta['joint_names']),
            'frames': len(frames), 'duration_s': max(f['sim_time_s'] for f in frames),
            'resets': sum(f['phase']=='reset' for f in frames)}


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser()
    p.add_argument('directory')
    print(json.dumps(inspect(p.parse_args().directory), indent=2))
