"""Edit 30 Hz SOMA takes and export clips for Bungine's offline retargeter."""

import gzip
import inspect
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d, uniform_filter1d
from scipy.spatial.transform import Rotation

from soma import FPS, SOMA_HASHES, SOMA_NAMES, SOMA_PARENTS, fk, goal, heading


def cut(t, a, b=None):
    return tuple(x[a:b] for x in t)


def combine(*pieces):
    return tuple(np.concatenate(group) for group in zip(*pieces, strict=True))


def _smooth(u):
    u = np.clip(u, 0, 1)
    return u * u * (3 - 2 * u)


def mix(a, b, weights):
    """Blend local rotations on SO(3), then reconstruct world rotations."""
    def local(q):
        result = q.copy()
        result[:, 1:] = q[:, SOMA_PARENTS[1:]].swapaxes(-1, -2) @ q[:, 1:]
        return result

    r, q, c, v = a
    s, u, d, h = b
    w = np.broadcast_to(weights, (len(r),))
    start = local(q)
    delta = start.swapaxes(-1, -2) @ local(u)
    log = Rotation.from_matrix(delta.reshape(-1, 3, 3)).as_rotvec()
    step = Rotation.from_rotvec(log * np.repeat(w, q.shape[1])[:, None])
    out = start @ step.as_matrix().reshape(q.shape)
    for j, parent in enumerate(SOMA_PARENTS[1:], 1):
        out[:, j] = out[:, parent] @ out[:, j]
    return r + (s - r) * w[:, None], out, c + (d - c) * w[:, None], v + (h - v) * w[:, None, None]


def blend(a, b):
    return mix(a, b, _smooth(np.linspace(0, 1, len(a[0]))))


def extend(session, t, at, target, overlap=7, **predict_kwargs):
    """Use the four frames through at as context. Both spans include at."""
    following = session.predict(_context(t, at, overlap), target, **predict_kwargs)
    return _join(t, at, following, overlap)


def _context(t, at, overlap):
    if not 3 <= at < len(t[0]) or overlap < 1:
        raise ValueError('Need four context frames and positive overlap')
    return cut(t, at - 3, at + 1)


def _join(t, at, following, overlap):
    n = min(overlap, len(t[0]) - at, len(following[0]))
    join = blend(cut(t, at, at + n), cut(following, 0, n))
    return combine(cut(t, 0, at), join, cut(following, n))


def _raw_contacts(motion):
    # Promote first so JSON prints three decimal places at most, even for FP32 input.
    return motion[2].astype(float).round(3).tolist()


def _settings(fn, **kwargs):
    """Include the effective defaults in a trace, even if they change in a later release."""
    return {k: p.default for k, p in inspect.signature(fn).parameters.items()
            if p.default is not inspect.Parameter.empty} | kwargs


class Recipe:
    """Record the calls for one take. A target is goal kwargs or an identified pose window."""

    def __init__(self, session):
        self.session = session
        self.segments = []

    def predict(self, before, target, *, context=None, anchor=None, at=None, overlap=7, **kwargs):
        if context is None:
            if not self.segments or at is None:
                raise ValueError('Identify the context source for this prediction')
            context = dict(segment=len(self.segments) - 1)
        if anchor is None:
            placement = dict(goal=_settings(goal, **target))
            target = goal(**target)
        else:
            placement = dict(anchor=anchor)
        segment = dict(context=context, target=placement, **_settings(self.session.predict, **kwargs))
        if at is not None:
            segment.update(at=at, overlap=overlap)
            window = _context(before, at, overlap)
        else:
            window = before
        prediction = self.session.predict(window, target, **kwargs)
        segment.update(predicted_tokens=(len(prediction[0]) + 6) // 4, rawContacts=_raw_contacts(prediction))
        self.segments.append(segment)
        return prediction if at is None else _join(before, at, prediction, overlap)


def _yaw(angle):
    return Rotation.from_euler('y', angle).as_matrix()


def transform_se2(t, dx=0.0, dz=0.0, dyaw=0.0, pivot=None):
    """Rotate around a world XZ pivot (default origin), then translate."""
    root, q, c, v = t
    p = np.zeros(3)
    if pivot is not None:
        p[[0, 2]] = pivot[0], pivot[-1]
    turn = _yaw(dyaw)
    return (root - p) @ turn.T + p + [dx, 0, dz], turn @ q, c.copy(), v @ turn.T


def _matrix(delta):
    dx, dz, angle = delta
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, s, dx], [-s, c, dz], [0, 0, 1]])


def cycle_se2(t, a, b, width=7):
    """Return [a,b) with a blended seam and the world transform end * inverse(start)."""
    root, q = t[:2]
    if width < 1 or a < width or b + width > len(root) or b - a < 2 * width:
        raise ValueError('Need disjoint seam windows centred at a and b')
    left = q[a : b + 1, 0, :, 0]
    angles = np.unwrap(np.arctan2(-left[:, 2], left[:, 0]))
    angle = angles[-1] - angles[0]
    dx, _, dz = root[b] - _yaw(angle) @ root[a]
    delta = (dx, dz, angle)
    ix, iz = np.linalg.inv(_matrix(delta))[:2, 2]
    incoming = transform_se2(cut(t, b - width, b + width), ix, iz, -angle)
    seam = blend(incoming, cut(t, a - width, a + width))
    tail = transform_se2(cut(seam, 0, width), *delta)
    return combine(cut(seam, width), cut(t, a + width, b - width), tail), delta


def tile_se2(t, delta_se2, first, end):
    """Sample [first,end) across any number of laps, including negative laps."""
    n = len(t[0])
    if not n or end <= first:
        raise ValueError('Expected a nonempty cycle and sample range')
    transform = _matrix(delta_se2)
    pieces = []
    for k in range(first // n, (end - 1) // n + 1):
        dx, dz = np.linalg.matrix_power(transform, k)[:2, 2]
        span = cut(t, max(0, first - k * n), min(n, end - k * n))
        pieces.append(transform_se2(span, dx, dz, k * delta_se2[2]))
    return combine(*pieces)


def _runs(mask):
    return np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)


def extract_contacts(t, rest, *, min_stance_frames=3, min_air_gap_frames=3, allow_airborne=False,
                     enter_height=.036, hold_height=.046, enter_speed=.32, hold_speed=.47,
                     enter_confidence=.18, hold_confidence=.06, ramp_width=1, first=0, last=None, floor_y=None):
    """Return left and right curves. A value above 0.5 indicates a planted foot."""
    root, q, c, v = t
    if min(min_stance_frames, min_air_gap_frames) < 1 or ramp_width < 0:
        raise ValueError('Invalid contact duration or ramp width')
    p = fk(root, q, rest)
    foot = q[:, [24, 28]]
    heel = p[:, [24, 28]] + foot @ [0, -.070, -.040]
    ball = p[:, [25, 29]] + foot @ [0, -.018, .010]
    probes = np.stack([heel, ball], axis=2)
    # On takeoff and landing one adjacent interval belongs to flight.
    diff = np.linalg.norm(np.diff(probes, axis=0), axis=-1) * FPS
    speed = np.full(probes.shape[:-1], np.inf)
    speed[1:] = diff
    speed[:-1] = np.minimum(speed[:-1], diff)
    confidence = c.reshape(-1, 2, 2)
    predicted = np.linalg.norm(v[:, [24, 25, 28, 29]], axis=-1).reshape(-1, 2, 2)
    speed = .8 * speed + .2 * predicted
    height = probes[..., 1]
    if floor_y is not None:
        floor = np.asarray(floor_y)
        if floor.shape != (len(root),) or not np.isfinite(floor).all():
            raise ValueError('Expected one finite floor height per frame')
        height = height - floor[:, None, None]

    def support_test(h, s, threshold, slow):
        return (height < h) & (speed < s + .34 * confidence) & ((confidence > threshold) | (speed < slow))

    enter = support_test(enter_height, enter_speed, enter_confidence, .18)
    hold = support_test(hold_height, hold_speed, hold_confidence, .32)
    support = enter.copy()
    for i in range(1, len(root)):
        support[i] |= support[i - 1] & hold[i]
    plant = support.any(axis=2)
    for mask in plant.T:
        for a, b in _runs(~mask):
            if a and b < len(mask) and b - a < min_air_gap_frames:
                mask[a:b] = True
        for a, b in _runs(mask):
            if b - a < min_stance_frames:
                mask[a:b] = False
    if last is None:
        last = len(plant) - 1
    if not allow_airborne and not plant[first : last + 1].any(axis=1).all():
        raise ValueError('Unsupported frame in a grounded take')
    curves = plant.astype(float)
    # Limit ramps to each run so even a single flight frame stays below 0.5.
    for side, mask in enumerate(plant.T):
        for state in (True, False):
            for a, b in _runs(mask == state):
                n = np.arange(b - a)
                distance = np.minimum(n if a else ramp_width, b - a - 1 - n if b < len(mask) else ramp_width)
                w = _smooth(.5 + .5 * (distance + .5) / (ramp_width + .5))
                curves[a:b, side] = w if state else 1 - w
    return curves


def extract_root_path(t, rest, *, first=0, last=None, xz_sigma=5.0, heading_window=31,
                      stationary=False, pin_start_yaw=False, pin_end_yaw=False, max_pelvis_yaw=.8):
    """World XZ and continuous yaw. Supply tiled neighbours around a loop's playing range."""
    root, q = t[:2]
    if last is None:
        last = len(root) - 1
    if not 0 <= first < last < len(root) or xz_sigma < 0 or heading_window < 1 or heading_window % 2 != 1:
        raise ValueError('Expected a valid interval, nonnegative sigma and positive odd heading window')
    yaw = heading(fk(root, q, rest))
    xz = root[:, [0, 2]].copy()
    # Odd reflection continues linear travel and constant angular velocity at open ends.
    pad = max(int(np.ceil(4 * xz_sigma)), heading_window // 2, 1)
    padded = np.pad(np.c_[xz, yaw], ((pad, pad), (0, 0)), mode='reflect', reflect_type='odd')
    if stationary:
        xz[:] = xz[first : last + 1].mean(axis=0)
    elif xz_sigma:
        xz = gaussian_filter1d(padded[:, :2], xz_sigma, axis=0)[pad:-pad]
    facing = uniform_filter1d(padded[:, 2], heading_window)[pad:-pad]
    radius = min(max(1, heading_window // 2), last - first)
    for pin, i in ((pin_start_yaw, first), (pin_end_yaw, last)):
        if pin:
            facing += (yaw[i] - facing[i]) * _smooth(1 - np.abs(np.arange(len(yaw)) - i) / radius)
    excursion = np.abs(yaw - facing)[first : last + 1].max()
    if excursion > max_pelvis_yaw:
        raise ValueError(f'Local pelvis yaw {excursion:.3f} rad exceeds {max_pelvis_yaw}, shorten heading_window')
    return np.c_[xz, facing]


def save_source(filename, takes, rest, idle, *, provider, keep=None, adjust_path=None):
    """Write v3 JSON. Loop motion excludes the closing frame. Other ranges are inclusive."""
    keep = list(range(len(SOMA_NAMES))) if keep is None else list(keep)
    if len(set(keep)) != len(keep) or any(i < 0 or i >= len(SOMA_NAMES) for i in keep):
        raise ValueError('Expected unique SOMA joint indices')
    idle_p = fk(*idle[:2], rest)
    ankles = idle_p[:, [24, 28]]
    idle_yaw = heading(idle_p).mean()
    center = idle[0].mean(axis=0) * [1, 0, 1]
    feet = (ankles.mean(axis=0) - center) @ _yaw(idle_yaw)
    forward = idle[1][:, [24, 28]][..., 2].mean(axis=0) @ _yaw(idle_yaw)
    ground = np.median(ankles[..., 1])
    leg = np.linalg.norm(np.diff(rest[22:25], axis=0), axis=1).sum()
    source = dict(version=3, model='NVIDIA MotionBricks SOMA v6', sha256=SOMA_HASHES,
                  provider=provider, precision='mixed FP16', fps=FPS, names=[SOMA_NAMES[i] for i in keep], rest=rest[keep],
                  stance=np.c_[feet[:, [0, 2]], np.arctan2(forward[:, 0], forward[:, 2])],
                  somaAnkleGround=ground, somaRestHipsY=ground + leg, takes={})
    for name, spec in takes.items():
        t = spec['motion']
        recipe = spec['recipe']
        if not recipe.get('segments'):
            raise ValueError(f'Missing prediction trace for {name}')
        path_options = spec.get('path_options', {})
        contact_options = spec.get('contact_options', {})
        loop = spec.get('loop', False)
        if loop:
            # Keep complete neighbouring stances for the shoe solver as well as filter support.
            n = len(t[0])
            first = max(n, int(np.ceil(4 * path_options.get('xz_sigma', 5))), path_options.get('heading_window', 31) // 2)
            last = first + n
            t = tile_se2(t, spec['cycle_delta'], -first, last + 1)
        else:
            first, last = spec.get('first', 0), spec.get('last', len(t[0]) - 1)
        airborne = spec.get('allow_airborne', False)
        contact_options = _settings(extract_contacts, first=first, last=last, allow_airborne=airborne, **contact_options)
        path_options = _settings(extract_root_path, first=first, last=last, **path_options)
        floor = contact_options.pop('floor_y')
        contacts = extract_contacts(t, rest, floor_y=floor, **contact_options)
        path = extract_root_path(t, rest, **path_options)
        origin = np.array([path[first, 0], 0, path[first, 1]])
        path[:, :2] -= origin[[0, 2]]
        delta = path[last] - path[first]
        quats = Rotation.from_matrix(t[1][:, keep].reshape(-1, 3, 3)).as_quat(canonical=True)
        source['takes'][name] = dict(
            first=int(first), last=int(last), loop=loop, allowAirborne=airborne,
            snapStartStance=spec.get('snap_start_stance', False), snapEndStance=spec.get('snap_end_stance', False),
            recipe=recipe, cleanup=dict(contact_options=contact_options, path_options=path_options,
                                        post=[], **spec.get('cleanup', {})),
            rawContacts=_raw_contacts(t), cycleDelta=delta if loop else None, root=t[0] - origin, path=path.round(6),
            rotations=quats.reshape(len(t[0]), -1, 4), contacts=contacts,
        )
        if floor is not None:
            source['takes'][name]['floorY'] = floor
    if adjust_path:
        for name, take in source['takes'].items():
            take['cleanup']['post'] = adjust_path(name, take, source['takes'])
    data = json.dumps(source, default=lambda x: x.round(6).tolist(), allow_nan=False, separators=(',', ':'))
    Path(filename).write_bytes(gzip.compress(data.encode(), mtime=0))
