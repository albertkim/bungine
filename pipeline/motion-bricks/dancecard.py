"""Hub-and-Spoke SOMA v6 motion generator with NVIDIA Scene Preview lookahead & Stage 1 QA."""

import json
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from sequence import Recipe, cut, save_source
from soma import FPS, fk, goal, heading


def _rot_y(angle):
    return Rotation.from_euler('y', angle).as_matrix()


def find_phase(motion, rest, side, *, start=30, end_pad=30):
    """Find a clean mid-clip frame where foot `side` (0=L, 1=R) is solidly planted."""
    root, q, raw = motion[0], motion[1], motion[2]
    n = len(root)
    hi = max(start + 1, n - end_pad)
    # raw columns: 0=L_heel, 1=L_toe, 2=R_heel, 3=R_toe
    foot = np.maximum(raw[:, 2 * side], raw[:, 2 * side + 1])
    other = np.maximum(raw[:, 2 * (1 - side)], raw[:, 2 * (1 - side) + 1])
    # Prefer frames shortly after foot strike while moving cleanly
    best_i, best_score = min(n - 5, max(4, n // 2)), -1e9
    for i in range(max(4, start), min(n - 4, hi)):
        if foot[i] > .75 and foot[i - 1] > .65:
            # Bonus if just struck (rising edge) and other foot is swinging
            edge = 1.0 if foot[i - 3] < .4 else 0.0
            swing = 1.0 - other[i]
            score = edge * 2.0 + swing + foot[i] * .5
            if score > best_score:
                best_score, best_i = score, i
    return best_i


def branch_context(motion, rest, index, *, source_name='hub'):
    """Extract a yaw-aligned, XZ-recentered 4-frame moving context from a hub at `index`."""
    ctx = cut(motion, index - 3, index + 1)
    root, q = ctx[0].copy(), ctx[1].copy()
    yaw0 = float(heading(fk(root[3:4], q[3:4], rest))[0])
    origin = np.array([root[3, 0], 0.0, root[3, 2]])
    r = _rot_y(-yaw0)
    root = (root - origin[None, :]) @ r.T
    q = r[None, None, :, :] @ q
    return (root, q, *[a.copy() for a in ctx[2:]]), dict(hub=source_name, first=int(index - 3), yaw=round(yaw0, 4))


class DanceCard:
    """Chases targets using NVIDIA Scene Preview lookahead & early-transition loop."""

    def __init__(self, session, motion, context, stance, *, yaw=0., aim_yaw=None,
                 role='move', speed_tier='walk', support='any'):
        self.recipe = Recipe(session)
        self.motion = motion
        self.context = context
        self.stance = stance
        self.role = role
        self.speed_tier = speed_tier
        self.support = support
        self.yaw = yaw
        self.aim_yaw = aim_yaw
        self.frame = 0
        self.floor = [0.]
        self.commands = []

    def drive(self, seconds, speed, *, turn=0., travel_yaw=None, grade=0., cue=None, hard_stop=False,
              max_tokens=None, pos_scale=1.0, early_frames=10):
        """Sweep facing by turn using Scene Preview lookahead & early transition."""
        count = round(seconds * FPS)
        if count < 7 or speed < 0:
            raise ValueError('Expected at least seven frames and nonnegative speed')
        start, end = self.frame, self.frame + count
        self.commands.append(dict(first=start, end=end, speed=speed, yaw=self.yaw, turn=turn,
                                  travel_yaw=travel_yaw, grade=grade, hard_stop=hard_stop))
        rate = turn * FPS / count
        if max_tokens is None:
            max_tokens = 8 if grade else 10 if (cue or abs(rate) > 1.2 or hard_stop) else 11
        look = max(14, round((min(pos_scale, .55) if grade else pos_scale) * FPS))
        while self.frame < end:
            at = self.frame
            root = self.motion[0]
            i = at if at else len(root) - 1
            x, _, z = root[i]
            yaw = self.yaw + rate * (at - start) / FPS
            direction = yaw if travel_yaw is None else travel_yaw
            horizon = min(look, end - at) if turn else look
            angle = yaw + rate * horizon / FPS
            half = (angle - yaw) / 2 if travel_yaw is None else 0.
            distance = speed * look / FPS * np.sinc(half / np.pi)
            dx, dz = distance * np.sin(direction + half), distance * np.cos(direction + half)
            if not speed:
                dx, dz = (root[i] - root[i - 3])[[0, 2]] * (1.2 if hard_stop else 2.2)
            rise = grade * distance
            floor = self.floor[-1]
            placement = dict(x=x + dx, z=z + dz, yaw=angle, speed=speed, yaw_rate=rate,
                             travel_yaw=direction + 2 * half, y=floor + rise + .975)
            target, anchor = placement, None
            if cue:
                target = goal(**placement)
                target[0][:, 1] += grade * speed * np.arange(4) / FPS
                anchor = dict(goal=placement, grade=grade, **cue(target, at + look))
            min_tok = 6 if grade or hard_stop else 7
            self.motion = self.recipe.predict(
                self.motion, target, context=self.context if not at else None, anchor=anchor,
                at=at or None, overlap=5, count=4 if speed or cue else 1, body=cue is not None,
                min_tokens=min(min_tok, max_tokens), max_tokens=max_tokens,
                floor_y=floor + rise * .5)
            seg_len = len(self.motion[0]) - at
            early = 0 if not speed else early_frames
            step = max(8, seg_len - early)
            if grade:
                step = min(step, 10)
            advance = min(step, seg_len - 7, end - at)
            if 0 < end - at - advance < 7 and end - at <= seg_len - 7:
                advance = end - at
            self.frame += advance
            positions = self.motion[0][at + 1 : self.frame + 1]
            run = (positions[:, 0] - x) * np.sin(direction) + (positions[:, 2] - z) * np.cos(direction)
            self.floor.extend(floor + grade * run)
        self.yaw += turn
        return self

    def plant_cut(self, angle, out_speed, *, dz_fwd=0., dx_side=0., cue, min_tokens=7, max_tokens=11):
        """Sharp athletic plant-and-push cut (TLOU style): place target directly on the exit line."""
        at = self.frame
        root = self.motion[0]
        i = at if at else len(root) - 1
        x, _, z = root[i]
        cy, sy = np.cos(self.yaw), np.sin(self.yaw)
        # Transform local (dx_side, dz_fwd) in current heading frame to world XZ
        wx = x + dx_side * cy + dz_fwd * sy
        wz = z - dx_side * sy + dz_fwd * cy
        new_yaw = self.yaw + angle
        floor = self.floor[-1]
        placement = dict(x=wx, z=wz, yaw=new_yaw, speed=out_speed, travel_yaw=new_yaw, y=floor + .94)
        target = goal(**placement)
        anchor = dict(goal=placement, grade=0., **cue(target, at + 24))
        self.motion = self.recipe.predict(
            self.motion, target, context=self.context if not at else None, anchor=anchor,
            at=at or None, overlap=5, count=4, body=True,
            min_tokens=min_tokens, max_tokens=max_tokens, floor_y=floor)
        seg_len = len(self.motion[0]) - at
        advance = max(12, seg_len - 8)
        self.commands.append(dict(first=at, end=at + advance, speed=out_speed, yaw=self.yaw,
                                  turn=angle, travel_yaw=None, grade=0., hard_stop=True))
        self.frame += advance
        self.floor.extend([floor] * advance)
        self.yaw = new_yaw
        return self

    def take(self, *, contact_options=None):
        floor = gaussian_filter1d(self.floor, 3)
        c_opts = dict(min_stance_frames=2, min_air_gap_frames=1, floor_y=floor)
        if contact_options:
            c_opts.update(contact_options)
        return dict(motion=cut(self.motion, 0, self.frame + 1),
                    recipe=dict(stance=self.stance, role=self.role, speed_tier=self.speed_tier,
                                support=self.support, aim_yaw=self.aim_yaw,
                                commands=self.commands, segments=self.recipe.segments),
                    allow_airborne=True,
                    path_options=dict(xz_sigma=2, heading_window=5, max_pelvis_yaw=1.6),
                    contact_options=c_opts)


def qa_report(name, take, motion, rest):
    """Stage 1 automatic posture & locomotion quality metrics per take."""
    path, floor = take['path'], take['floorY']
    delta = np.diff(path, axis=0)
    speed = FPS * np.linalg.norm(delta[:, :2], axis=1)
    plants = take['contacts'] > .5
    strikes = np.sum(plants[1:] & ~plants[:-1], axis=0)
    joints = fk(*motion[:2], rest)
    yaw = heading(joints)
    c, s = np.cos(-yaw), np.sin(-yaw)
    yaw_mat = np.zeros((len(yaw), 3, 3))
    yaw_mat[:, 0, 0] = c; yaw_mat[:, 0, 2] = s
    yaw_mat[:, 1, 1] = 1.
    yaw_mat[:, 2, 0] = -s; yaw_mat[:, 2, 2] = c
    chest_local = yaw_mat @ motion[1][:, 3]
    chest_pitch = np.degrees(np.arctan2(chest_local[:, 2, 1], chest_local[:, 1, 1]))
    hip_clear = motion[0][:, 1] - floor
    stance = take['recipe']['stance']
    max_chest = float(chest_pitch.max())
    min_hip = float(hip_clear.min())
    reasons = []
    is_crouch_like = stance == 'crouch' or take['recipe'].get('role') == 'transition'
    if not is_crouch_like:
        if max_chest > 44.0:
            reasons.append(f'chest_lean={max_chest:.1f}deg')
        if min_hip < 0.62:
            reasons.append(f'hip_drop={min_hip:.2f}m')
    else:
        if max_chest > 80.0:
            reasons.append(f'crouch_lean={max_chest:.1f}deg')
        if min_hip < 0.45:
            reasons.append(f'crouch_drop={min_hip:.2f}m')
    return dict(
        take=name,
        stance=stance,
        role=take['recipe'].get('role', 'move'),
        speed_tier=take['recipe'].get('speed_tier', 'any'),
        support=take['recipe'].get('support', 'any'),
        seconds=round(len(speed) / FPS, 2),
        mean_speed=round(float(speed.mean()), 2) if len(speed) else 0.,
        peak_speed=round(float(speed.max()), 2) if len(speed) else 0.,
        steps=strikes.tolist(),
        max_chest_deg=round(max_chest, 1),
        min_hip_m=round(min_hip, 3),
        status='FLAG' if reasons else 'PASS',
        reasons=reasons,
    )


def release_pivots(take, motion, rest):
    """Release the faster-moving stepping foot during stationary turns."""
    joints = fk(*motion[:2], rest)
    feet = joints[:, [24, 28]]
    speed = gaussian_filter1d(np.linalg.norm(np.gradient(feet, axis=0), axis=2) * FPS, 2, axis=0)
    turn = gaussian_filter1d(heading(joints), 3)
    contacts = take['contacts']
    for cmd in take['recipe']['commands']:
        if cmd['speed'] or not cmd['turn']:
            continue
        a, b = cmd['first'], min(cmd['end'] + FPS // 2, len(turn) - 1)
        if abs(turn[b] - turn[a]) < .4:
            continue
        for f in range(a, b):
            s0, s1 = speed[f, 0], speed[f, 1]
            if s0 > .08 and s0 >= s1 and contacts[f, 1] > .5:
                contacts[f, 0] = 0.
            elif s1 > .08 and s1 > s0 and contacts[f, 0] > .5:
                contacts[f, 1] = 0.


def save_card(filename, session, takes, idle, manifest_path=None):
    """Save modular Hub-and-Spoke takes + Stage 1 QA manifest."""
    manifest = []

    def finish(name, take, _):
        release_pivots(take, takes[name]['motion'], session.rest)
        aim = take['recipe'].get('aim_yaw')
        if aim is not None:
            take['path'][:, 2] = aim
        report = qa_report(name, take, takes[name]['motion'], session.rest)
        take['recipe']['flagged'] = report['status'] == 'FLAG'
        take['recipe']['qa'] = report
        manifest.append(report)
        flag = f"  <-- FLAG: {', '.join(report['reasons'])}" if report['reasons'] else ''
        print(f"[{report['status']}] {name:26s} {report['seconds']:5.1f}s  "
              f"spd={report['mean_speed']:4.2f}/{report['peak_speed']:4.2f}  "
              f"lean={report['max_chest_deg']:4.1f}deg  hip={report['min_hip_m']:.2f}m{flag}",
              flush=True)
        edits = [dict(op='release_pivots')]
        if aim is not None:
            edits.append(dict(op='aim_yaw', yaw=aim))
        return edits

    save_source(filename, takes, session.rest, idle, provider=session.provider, adjust_path=finish)
    total_s = sum(r['seconds'] for r in manifest)
    passed = sum(1 for r in manifest if r['status'] == 'PASS')
    flagged = len(manifest) - passed
    print(f"\nSTAGE 1 SUMMARY: {len(manifest)} takes, {total_s:.1f}s ({total_s/60:.2f} min) | "
          f"PASS={passed}  FLAG={flagged}", flush=True)
    if manifest_path:
        Path(manifest_path).write_text(json.dumps(dict(
            total_takes=len(manifest), total_seconds=round(total_s, 2),
            passed=passed, flagged=flagged, takes=manifest
        ), indent=2), encoding='utf-8')
