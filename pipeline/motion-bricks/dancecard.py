"""Chained SOMA predictions driven by timed, world-space joystick commands."""

import json

import numpy as np
from scipy.ndimage import gaussian_filter1d

from sequence import Recipe, cut, save_source
from soma import FPS, fk, goal, heading


class DanceCard:
    """Start from a traced pose window. Turn and travel angles are in radians."""

    def __init__(self, session, motion, context, stance, *, yaw=0., aim_yaw=None):
        self.recipe = Recipe(session)
        self.motion = motion
        self.context = context
        self.stance = stance
        self.yaw = yaw
        self.aim_yaw = aim_yaw
        self.frame = 0
        self.floor = [0.]
        self.commands = []

    def drive(self, seconds, speed, *, turn=0., travel_yaw=None, grade=0., cue=None, hard_stop=False,
              max_tokens=None):
        """Sweep facing by turn. A cue supplies four moving world poses and their provenance."""
        count = round(seconds * FPS)
        if count < 7 or speed < 0:
            raise ValueError('Expected at least seven frames and nonnegative speed')
        start, end = self.frame, self.frame + count
        self.commands.append(dict(first=start, end=end, speed=speed, yaw=self.yaw, turn=turn,
                                  travel_yaw=travel_yaw, grade=grade, hard_stop=hard_stop))
        rate = turn * FPS / count
        if max_tokens is None:
            max_tokens = 7 if cue else 8 if abs(rate) > 1.5 or hard_stop else 14
        short = max_tokens <= 8
        look = 18 if short else 4*max_tokens-10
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
                dx, dz = (root[i] - root[i-3])[[0, 2]] * (1.3 if hard_stop else 2.6)
            rise = grade * distance
            floor = self.floor[-1]
            placement = dict(x=x+dx, z=z+dz, yaw=angle, speed=speed, yaw_rate=rate,
                             travel_yaw=direction+2*half, y=floor+rise+.975)
            target, anchor = placement, None
            if cue:
                target = goal(**placement)
                target[0][:, 1] += grade * speed * np.arange(4) / FPS
                anchor = dict(goal=placement, grade=grade, **cue(target, at+look))
            self.motion = self.recipe.predict(
                self.motion, target, context=self.context if not at else None, anchor=anchor,
                at=at or None, overlap=7, count=4 if speed or cue else 1, body=cue is not None,
                min_tokens=6 if short else max_tokens-2, max_tokens=max_tokens,
                floor_y=floor + rise * (.25 if grade > 0 else .5))
            # Leave enough of the prediction for the next local-rotation crossfade.
            advance = min(9 if grade else 12 if short else look-12, len(self.motion[0])-at-7, end-at)
            if 0 < end-at-advance < 7 and end-at <= len(self.motion[0])-at-7:
                advance = end-at
            self.frame += advance
            positions = self.motion[0][at+1:self.frame+1]
            run = (positions[:, 0]-x)*np.sin(direction) + (positions[:, 2]-z)*np.cos(direction)
            self.floor.extend(floor + grade*run)
        self.yaw += turn
        return self

    def take(self):
        floor = gaussian_filter1d(self.floor, 3)
        return dict(motion=cut(self.motion, 0, self.frame+1),
                    recipe=dict(stance=self.stance, aim_yaw=self.aim_yaw, commands=self.commands,
                                segments=self.recipe.segments),
                    allow_airborne=True, path_options=dict(xz_sigma=3, heading_window=11),
                    contact_options=dict(min_stance_frames=2, min_air_gap_frames=1, floor_y=floor))


def coverage_report(take, motion, rest, *, speed_edges, turn_edges, grade_edges, compass=False):
    """Histogram the exported ground track, including stops and actual support changes."""
    path, floor = take['path'], take['floorY']
    delta = np.diff(path, axis=0)
    speed = FPS*np.linalg.norm(delta[:, :2], axis=1)
    rate = np.degrees(delta[:, 2])*FPS
    slope = np.divide(np.diff(floor)*FPS, speed, out=np.zeros_like(speed), where=speed > .25)
    plants = take['contacts'] > .5
    strikes = np.sum(plants[1:] & ~plants[:-1], axis=0)
    joints = fk(*motion[:2], rest)
    yaw = heading(joints)
    feet = joints[:, 24]-joints[:, 28]
    gap = feet[:, 0]*np.cos(yaw)-feet[:, 2]*np.sin(yaw)
    report = dict(seconds=round(len(speed)/FPS, 2), steps=strikes.tolist(),
                  flight_pct=round(float(100*np.mean(~plants.any(axis=1))), 2),
                  crossovers=int(np.sum(gap <= 0)), uncovered=[])

    def histogram(name, values, edges, required=None):
        bins = np.histogram(values, [-np.inf, *edges, np.inf])[0]
        report[name] = dict(edges=edges, counts=bins.tolist())
        report['uncovered'].extend(f'{name}[{i}]' for i in np.flatnonzero(bins == 0)
                                   if required is None or i in required)

    histogram('speed_mps', speed, speed_edges)
    histogram('turn_dps', rate, turn_edges)
    histogram('grade', slope, grade_edges)
    # Also show the facing change over the longest example search horizon.
    horizon = round(.6*FPS)
    if turn_edges and len(path) > horizon:
        change = np.degrees(path[horizon:, 2]-path[:-horizon, 2])
        histogram('heading_600ms_deg', change, [round(.6*x, 2) for x in turn_edges])
    if compass:
        angle = np.arctan2(delta[:, 0], delta[:, 1])-path[:-1, 2]
        sectors = (np.degrees(angle)+22.5) % 360
        for gait, mask in [('walk', (.4 < speed) & (speed < 1.5)), ('jog', speed >= 1.5)]:
            # Directional cards only require the sectors they are authored to cover.
            required = None if compass is True else {degrees//45 for degrees in compass}
            histogram(gait+'_degrees', sectors[mask], list(range(45, 360, 45)), required)
    return report


def release_pivots(take, motion, rest):
    """Release moving shoes through stationary turns, where both heel signals can stay high."""
    joints = fk(*motion[:2], rest)
    feet = joints[:, [24, 28]]
    speed = gaussian_filter1d(np.linalg.norm(np.gradient(feet, axis=0), axis=2)*FPS, 2, axis=0)
    turn = gaussian_filter1d(heading(joints), 3)
    contacts = take['contacts']
    for cmd in take['recipe']['commands']:
        if cmd['speed'] or not cmd['turn']:
            continue
        a, b = cmd['first'], min(cmd['end']+FPS//2, len(turn)-1)
        # The inside foot opens, then the other catches up as weight passes the pivot.
        angle = turn[b]-turn[a]
        if abs(angle) < .4:
            continue
        progress = (turn[a:b]-turn[a])/angle
        for side in (0, 1):
            opening = side == (0 if angle > 0 else 1)
            moving = speed[a:b, side] > .13
            moving &= (progress < .52 if opening else progress >= .52)
            moving &= contacts[a:b, 1-side] > .5
            contacts[a:b, side][moving] = 0.


def save_card(filename, session, takes, idle, coverage):
    """Save traced, open takes with an independent optional aim reference frame."""
    def finish(name, take, _):
        release_pivots(take, takes[name]['motion'], session.rest)
        aim = take['recipe']['aim_yaw']
        if aim is not None:
            take['path'][:, 2] = aim
        report = coverage_report(take, takes[name]['motion'], session.rest, **coverage[name])
        print(json.dumps(dict(take=name, **report)))
        if aim is not None and report['crossovers']:
            raise ValueError(f'{name} crosses the ankles')
        edits = [dict(op='release_pivots')]
        if aim is not None:
            edits.append(dict(op='aim_yaw', yaw=aim))
        return edits

    save_source(filename, takes, session.rest, idle, provider=session.provider, adjust_path=finish)
