"""Generate the v2 locomotion card from SOMA v6 placements and pose cues."""

import argparse
import os
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.spatial.transform import Rotation

sys.dont_write_bytecode = True
tools = Path(__file__).resolve().parent
sys.path.insert(0, str(tools.parents[2] / 'pipeline' / 'motion-bricks'))
sys.path.insert(0, str(tools.parents[1] / 'locomotion' / 'tools'))
from generate import forecast, stand
from dancecard import DanceCard, save_card
from sequence import Recipe, cut
from soma import SomaSession, fk, heading

rad = np.radians
CROUCH_HEIGHT, HIP_CEILING, LEAN = .745, .77, 26
CROUCH_PACES = (1.05, 1.85)
TACTICAL_PACE = 1.85


def rotation(axis, angle):
    return Rotation.from_euler(axis, angle, degrees=True).as_matrix()


def stance(rest, height, width, lean, guides):
    """A bent-knee target pose for the predictor. Feet remain on the floor."""
    _, pose = stand(rest, 0)
    q = pose[0]
    q[0] = rotation('x', lean * .45)
    q[1:4] = rotation('x', lean)
    q[4:10] = rotation('x', 3)
    for side, j, arm in [(1, 22, 10), (-1, 26, 16)]:
        hip = [0., height, 0.] + q[0] @ rest[j]
        # SOMA shortens the fore-aft reach by about a third at rest.
        ankle = np.array([side*width, .083, .035 + side*.17])
        axis = ankle-hip
        d = np.linalg.norm(axis)
        axis /= d
        u, v = np.diff(rest[j:j+3], axis=0)
        t = (u@u + d*d - v@v)/(2*d)
        pole = np.array([side*.24, 0., 1.])
        pole -= axis * (axis@pole)
        knee = hip + t*axis + np.sqrt(u@u - t*t)*pole/np.linalg.norm(pole)
        for k, a, b in [(j, u, knee-hip), (j+1, v, ankle-knee)]:
            a, b = a/np.linalg.norm(a), b/np.linalg.norm(b)
            q[k] = Rotation.from_quat(np.r_[np.cross(a, b), 1+a@b]).as_matrix()
        q[arm] = q[3] @ q[arm]
        q[arm+1] = rotation('x', 51+side*5) @ rotation('z', -side*73)
        q[arm+2:arm+6] = rotation('x', -8+side*5) @ rotation('z', -side*83)

    def low(gait='idle', start=0, first=40):
        def cue(target, frame):
            root, matrices = target
            root[:, 1] += height-.975
            trace = dict(height=height, width=width, lean=lean, guide=gait)
            body = np.broadcast_to(q, matrices.shape).copy()
            if gait != 'idle':
                index = first + frame-start
                flex = 42 if gait == 'run' else 38
                trace.update(first=index, elbowFlex=flex)
                arms = guides[gait][1][index:index+4, 10:22]
                body[:, 10:22] = rotation('x', lean) @ arms
                for elbow in (12, 18):
                    body[:, elbow:elbow+4] = rotation('x', -flex) @ body[:, elbow:elbow+4]
            matrices[:] = matrices @ body
            return trace
        return cue
    return low


def settle(session):
    recipe = Recipe(session)
    idle = recipe.predict(stand(session.rest, -1), stand(session.rest, 1), context=dict(stand=-1),
                          anchor=dict(stand=1), min_tokens=16)
    return cut(idle, 12, 46), dict(segments=recipe.segments, cut=[12, 46])


def fit_stance(take, rest, *, crouch=False, transition=False, first=0):
    """Fit arm carriage and re-solve the legs for posture drift and crossed strides."""
    root, q, contacts, _ = take['motion']
    joints = fk(root, q, rest)
    yaw = heading(joints)
    take['cleanup'] = dict(first=first)
    lift = np.zeros(len(root))
    downhill = np.zeros(len(root))
    # A deep compression on a tactical climb also pulls the trailing leg
    # down. Keep the stride's local height trend, then refit to its footprints.
    for cmd in take['recipe']['commands']:
        if cmd['grade'] < 0 and cmd['speed'] > TACTICAL_PACE:
            downhill[cmd['first']:cmd['end']] = 1
        if cmd['speed'] == TACTICAL_PACE and cmd['grade'] > 0:
            a, b = cmd['first'], cmd['end']
            level = root[:, 1] - take['contact_options']['floor_y']
            lift[a:b] = np.maximum(0., gaussian_filter1d(level, 4)[a:b] - level[a:b])
    root[:, 1] += lift
    lateral = np.c_[np.cos(yaw), np.zeros_like(yaw), -np.sin(yaw)]
    if crouch:
        # Keep vertical step detail while bringing the slow drift back to the cue.
        level = gaussian_filter1d(root[:, 1], 4)
        weight = np.clip((.98-level)/.16, 0., 1.) if transition else np.ones_like(level)
        root[:, 1] += weight*(np.clip(level, CROUCH_HEIGHT, HIP_CEILING)-level)
        take['cleanup'].update(hipCeiling=HIP_CEILING, transition=transition)
        facing = Rotation.from_euler('y', yaw[:, None]).as_matrix()
        for j in (1, 2, 3):
            local = facing.transpose(0, 2, 1) @ q[:, j]
            pitch = np.arctan2(local[:, 2, 1], local[:, 1, 1])
            target = np.maximum(rad(2), pitch + weight*.74*(rad(LEAN)-pitch))
            q[:, j] = facing @ Rotation.from_euler('x', (target-pitch)[:, None]).as_matrix() @ local

        # Recover the soft elbow bend lost when SOMA relaxes into the stance.
        fold = Rotation.from_rotvec(rad(-8)*weight[:, None]*lateral).as_matrix()
        for elbow in (12, 18):
            q[:, elbow:elbow+4] = fold[:, None] @ q[:, elbow:elbow+4]
    if downhill.any():
        # Keep the downhill counterbalance forward, fading across the entry
        # and exit strides without changing the predicted footfalls.
        swing = gaussian_filter1d(downhill, 5)[:, None]*lateral
        shoulder = Rotation.from_rotvec(rad(-6)*swing).as_matrix()
        forearm = Rotation.from_rotvec(rad(-21)*swing).as_matrix()
        for arm in (11, 17):
            q[:, arm] = shoulder @ q[:, arm]
            q[:, arm+1:arm+5] = forearm[:, None] @ q[:, arm+1:arm+5]

    feet = joints[:, 24]-joints[:, 28]
    gap = np.sum(feet*lateral, axis=1)
    # Shift a swing before it intersects its support leg, tapering through the neighbouring steps.
    width, window = (.135 if crouch else .095), 7
    take['cleanup'].update(ankleWidth=width, swingWindow=window)
    deficit = np.maximum(0., width-gap)
    deficit[:first] = 0
    load = contacts.reshape(-1, 2, 2).max(axis=2)
    for side, j in enumerate((22, 26)):
        free = .5+.45*(load[:, 1-side]-load[:, side])
        margin = gaussian_filter1d(maximum_filter1d(free*deficit, window), 2)
        ankle = joints[:, j+2] + (1-2*side)*margin[:, None]*lateral
        hip = root + q[:, 0] @ rest[j]
        axis = ankle-hip
        length = np.linalg.norm(axis, axis=1, keepdims=True)
        axis /= length
        a, b = np.diff(rest[j:j+3], axis=0)
        length = np.minimum(length, np.linalg.norm(a)+np.linalg.norm(b)-.0001)
        t = (a@a + length**2 - b@b)/(2*length)
        # Transport the original knee plane. Only steer it out when the
        # knees themselves approach the midline during a passing step.
        pole = joints[:, j+1]-joints[:, j]
        inside = (1-2*side)*np.sum((joints[:, j+1]-root)*lateral, axis=1)
        pole += (1-2*side)*np.maximum(0., .065-inside)[:, None]*lateral
        pole -= axis*np.sum(axis*pole, axis=1, keepdims=True)
        knee = t*axis + np.sqrt(a@a-t*t)*pole/np.linalg.norm(pole, axis=1, keepdims=True)
        affected = np.arange(len(root)) >= first
        if not crouch:
            affected &= (margin > .0001) | (inside < .065)
            affected |= lift > 0
        for k, bone, target in [(j, a, knee), (j+1, b, length*axis-knee)]:
            u = (q[:, k] @ bone) / np.linalg.norm(bone)
            v = target / np.linalg.norm(target, axis=1, keepdims=True)
            delta = Rotation.from_quat(np.c_[np.cross(u, v), 1+np.sum(u*v, axis=1)])
            q[affected, k] = delta.as_matrix()[affected] @ q[affected, k]

    if crouch:
        # Only lift a low wrist, keeping its heading and the hand's local twist.
        fitted = fk(root, q, rest)
        knee = fitted[:, [23, 27], 1].max(axis=1)
        for elbow in (12, 18):
            wrist = elbow + 1
            low = fitted[:, wrist, 1] < knee
            if not low.any():
                continue
            forearm = fitted[low, wrist] - fitted[low, elbow]
            length = np.linalg.norm(forearm, axis=1)
            height = knee[low] - fitted[low, elbow, 1]
            lift = np.arcsin(np.clip(height/length, -1, 1)) - np.arcsin(forearm[:, 1]/length)
            axis = np.cross(forearm, [0., 1., 0.])
            axis /= np.maximum(1e-6, np.linalg.norm(axis, axis=1, keepdims=True))
            delta = Rotation.from_rotvec(axis*lift[:, None]).as_matrix()
            q[low, elbow:elbow+4] = delta[:, None] @ q[low, elbow:elbow+4]


def standing(session, idle, trace):
    card = DanceCard(session, idle, trace.copy(), 'standing')
    # Sample target poses from uninterrupted natural forecasts. The predicted path
    # and stride timing come from the card, never from a repeated cycle.
    guides = {}
    for gait, speed in [('walk', 1.36), ('tactical', TACTICAL_PACE), ('run', 2.65)]:
        recipe = Recipe(session)
        guides[gait] = forecast(recipe, idle, 12, speed)
        card.context[gait] = recipe.segments

    def drive(seconds, speed, degrees=0, grade=0., gait=None, braking=False):
        if not gait:
            gait = 'run' if speed >= 2.1 else 'walk' if speed or degrees else 'idle'
        start = card.frame
        def cue(target, frame):
            root, q = target
            if gait == 'idle':
                index = 12
                guide = idle
            else:
                guide = guides[gait]
                index = 40 + frame-start
            poses = cut(guide, index, index+4)
            root[:, 1] += poses[0][:, 1]-.975
            body = poses[1].copy()
            lean, gaze = (15, -5) if grade > 0 else (-3, 12) if grade < 0 else (0, 0)
            body[:, 1:4] = rotation('x', lean) @ body[:, 1:4]
            body[:, 4:10] = rotation('x', gaze) @ body[:, 4:10]
            q[:] = q @ body
            return dict(guide=gait, first=index, lean=lean, gaze=gaze)
        tokens = 8 if braking else 7 if grade or (degrees and not speed) else 9 if abs(degrees/seconds)>90 else 12
        card.drive(seconds, speed, turn=rad(degrees), grade=grade, cue=cue, max_tokens=tokens)

    drive(2., 0.)
    for angle in (90, -90, 180, -180):
        drive(1.2, 0., angle)
        drive(.8, 0.)
    for speed in (.7, 1.45, 2.3, 3., 4.3, 5.2):
        drive(2.6, speed)
    for speed in (4.3, 3., 2.3, 1.45, .7, 0.):
        drive(1., speed)
    for speed in (1.45, 3., 4.6):
        if speed > 4:
            drive(.8, 2.5)
            drive(.7, speed)
        else:
            drive(1.5, speed)
        for angle in (58, -58, -112, 112):
            drive(1.5, speed, angle)
        card.drive(1., 0., max_tokens=8)
    for sign in (1, -1):
        for angle in (90, 180):
            # Vary approach duration to load the other foot before reversing direction.
            drive(1.5 if sign == 1 else 1.2, 3.)
            drive(.8, 2.3, sign*angle)
            drive(1., 3.)
        card.drive(1., 0., max_tokens=8)
    drive(1., 1.15)
    for sign in (1, -1):
        drive(3.5, 1.2, grade=sign*.24)
        drive(3.5, TACTICAL_PACE, grade=.18 if sign > 0 else -.16, gait='tactical')
        drive(3.5, 2.65, grade=.16 if sign > 0 else -.13)
    drive(1., 1.45)
    drive(1.6, 0.)
    # Straight braking approaches on both support phases, through to a quiet idle.
    stops = []
    for speed in (1.45, 3., 5.2):
        for approach in (1.6, 1.87):
            drive(approach, speed)
            stops.append(dict(first=card.frame, speed=speed))
            # Shorten the last stride towards a walking plant. Give SOMA the
            # remaining stopping distance without dictating a final body pose.
            drive(.4, speed*.58, gait='walk', braking=True)
            card.drive(.85, 0., max_tokens=8)
            drive(.8, 0.)
    # Keep the heading independent of travel. Leave the body unmasked so
    # SOMA chooses foot placement, shoulder motion and the weight transfer.
    diagonal = card.frame
    for speed in (1.15, 1.60):
        for angle in (42, -42):
            card.drive(2.8, speed, travel_yaw=card.yaw+rad(angle), max_tokens=10)
            card.drive(1.2, 0., hard_stop=True)
    take = card.take()
    take['recipe']['stops'] = stops
    fit_stance(take, session.rest, first=diagonal)
    take['contact_options'].update(enter_height=.085, hold_height=.105, enter_speed=.72, hold_speed=.81,
                                   hold_confidence=.16)
    return take, guides


def crouching(session, idle, trace, guides):
    low = stance(session.rest, CROUCH_HEIGHT, .15, LEAN, guides)
    takes = {}
    for suffix, pace, low_pace in [('', 0., 0.), ('Walk', 1.5, CROUCH_PACES[0]), ('Jog', 2.6, CROUCH_PACES[1])]:
        gait = 'run' if pace > 2 else 'walk' if pace else 'idle'
        guide = guides[gait] if pace else idle

        def upright(target, frame):
            index = 40+frame if pace else 12
            target[0][:, 1] = guide[0][index:index+4, 1]
            target[1][:] = guide[1][index:index+4]
            return dict(guide=gait, first=index)

        entry = DanceCard(session, idle, trace, 'crouch')
        entry.drive(1.2, pace, cue=upright if pace else None).drive(1.6, low_pace, cue=low(gait))
        name = 'standToCrouch'+suffix
        takes[name] = entry.take()
        start = entry.frame-3
        low_context = cut(entry.motion, start, start+4)
        context = dict(take=name, first=start)
        if not pace:
            card = DanceCard(session, low_context, context, 'crouch')

        rise = DanceCard(session, low_context, context, 'standing')
        rise.drive(.8, low_pace, cue=low(gait)).drive(1.8, pace, cue=upright, max_tokens=8)
        takes['crouchToStand'+suffix] = rise.take()

    card.drive(2., 0., cue=low())
    for speed, gait in zip(CROUCH_PACES, ('walk', 'run')):
        # Match the upright guide through level changes. On the compass use
        # the settled run, past the wide launch swing.
        first = 160 if gait == 'run' else 40
        for angle in range(0, 360, 45):
            card.drive(1.9, speed, travel_yaw=rad(angle), cue=low(gait, card.frame, first), max_tokens=8)
        card.drive(1., 0., cue=low())
    for sign in (1, -1):
        card.drive(2., 1.4, turn=sign*rad(120), cue=low('walk', card.frame))
        card.drive(.8, 1.15, turn=-sign*rad(120), cue=low('walk', card.frame))
        card.drive(1., 0., cue=low())
    takes['crouch'] = card.take()
    for name, take in takes.items():
        fit_stance(take, session.rest, crouch=True, transition=name != 'crouch')
        take['contact_options'].update(enter_speed=.52, hold_speed=.67, enter_height=.06, hold_height=.08)
    return takes


def backpedal(session, idle, trace):
    card = DanceCard(session, idle, trace, 'backpedal')
    card.drive(1.2, 0.)
    for speed in (1.10, 1.50):
        for angle in (180, 140, -140):
            card.drive(3.4, speed, travel_yaw=rad(angle), max_tokens=10)
            card.drive(1.2, 0., hard_stop=True)
    take = card.take()
    fit_stance(take, session.rest)
    return take


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('assets', nargs='?', type=Path, default=os.getenv('SOMA_ASSETS'))
    parser.add_argument('--provider', default='auto', choices=[
        'auto', 'CUDAExecutionProvider', 'DmlExecutionProvider', 'CPUExecutionProvider'])
    parser.add_argument('--output', type=Path, default=tools / 'dancecard.json.gz')
    args = parser.parse_args()
    if not args.assets:
        parser.error('pass the SOMA v6 directory or set SOMA_ASSETS')
    session = SomaSession(args.assets, None if args.provider == 'auto' else args.provider)
    print('SOMA v6', session.provider, args.output, flush=True)
    idle, trace = settle(session)
    upright, guides = standing(session, idle, trace)
    takes = dict(standing=upright, **crouching(session, idle, trace, guides),
                 backpedal=backpedal(session, idle, trace))
    transition = dict(speed_edges=[], turn_edges=[], grade_edges=[])
    coverage = dict(
        standing=dict(speed_edges=[.2, 1., 1.9, 2.7, 3.7, 4.8], turn_edges=[-150, -60, -15, 15, 60, 150],
                      grade_edges=[-.2, -.05, .05, .2]),
        crouch=dict(speed_edges=[.2, 1., 1.5], turn_edges=[-60, -15, 15, 60], grade_edges=[], compass=True),
        backpedal=dict(speed_edges=[.2, 1., 1.5], turn_edges=[], grade_edges=[], compass=(135, 180, 225)),
    )
    for name in takes:
        coverage.setdefault(name, transition)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    save_card(args.output, session, takes, idle, coverage)
