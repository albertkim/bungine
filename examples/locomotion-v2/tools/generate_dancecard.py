"""Generate the three stances with SOMA v6 DirectML. Pass the SOMA asset directory."""

import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.spatial.transform import Rotation

tools = Path(__file__).resolve().parent
sys.path.insert(0, str(tools.parents[2] / 'pipeline' / 'motion-bricks'))
sys.path.insert(0, str(tools.parents[1] / 'locomotion' / 'tools'))
from generate import forecast, stand
from dancecard import DanceCard, save_card
from sequence import Recipe, cut
from soma import FPS, SomaSession, fk, heading

rad = np.radians
BLADE = rad(-30)  # +X is actor left. Left foot leads, right shoulder trails.


def rotation(axis, angle):
    return Rotation.from_euler(axis, angle, degrees=True).as_matrix()


def stance(rest, height, width, lean, ready=False):
    """A bent-knee target pose for the predictor. Feet remain on the floor."""
    _, pose = stand(rest, 0)
    q = pose[0]
    q[0] = rotation('x', lean * .45)
    q[1:4] = rotation('x', lean)
    q[4:10] = rotation('x', 3)
    for side, j, arm in [(1, 22, 10), (-1, 26, 16)]:
        hip = [0., height, 0.] + q[0] @ rest[j]
        ankle = np.array([side*width, .083, .06])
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
        q[arm+1] = rotation('x', -18 if ready else 5) @ rotation('z', -side*75)
        q[arm+2:arm+6] = rotation('x', -87 if ready else -42) @ rotation('z', -side*93)
    if ready:
        q[1:4] = rotation('y', 18) @ q[1:4]
        q[4:10] = rotation('y', 30) @ q[4:10]
        q[10:22] = rotation('y', 18) @ q[10:22]

    def cue(target, frame):
        root, matrices = target
        root[:, 1] += height-.975
        matrices[:] = matrices @ q
        return dict(height=height, width=width, lean=lean, ready=ready)

    return cue


def settle(session):
    recipe = Recipe(session)
    idle = recipe.predict(stand(session.rest, -1), stand(session.rest, 1), context=dict(stand=-1),
                          anchor=dict(stand=1), min_tokens=16)
    return cut(idle, 12, 46), dict(segments=recipe.segments, cut=[12, 46])


def fit_stance(take, rest, *, low=False, transition=False):
    """Re-solve the generated legs after correcting slow posture drift and crossed strides."""
    root, q, contacts, _ = take['motion']
    joints = fk(root, q, rest)
    yaw = heading(joints)
    if low:
        # Preserve the step-to-step bounce. The predictor gradually straightens on backpedals.
        level = gaussian_filter1d(root[:, 1], 10)
        weight = np.clip((1.0-level)/.16, 0., 1.) if transition else 1.
        root[:, 1] -= weight*np.maximum(0., level-.714)
        take['cleanup'] = dict(hipCeiling=.714, transition=transition)
    else:
        # Centre the pelvis, keeping its stride twist. Aim space stays independent of hip yaw.
        correction = BLADE - gaussian_filter1d(yaw, 13)
        q[:, 0] = Rotation.from_euler('y', correction[:, None]).as_matrix() @ q[:, 0]
        yaw += correction
        # Keep the eyes downrange and lift the forearms into a low ready position.
        q[:, 1:4] = rotation('y', 16) @ q[:, 1:4]
        q[:, 4:10] = rotation('y', 24) @ q[:, 4:10]
        q[:, 10:22] = rotation('y', 16) @ q[:, 10:22]
        for j in (11, 17):
            q[:, j:j+5] = rotation('x', -23) @ q[:, j:j+5]
        take['cleanup'] = dict(blade=BLADE, chestYaw=16, gazeYaw=24, armPitch=-23)
    lateral = np.c_[np.cos(yaw), np.zeros_like(yaw), -np.sin(yaw)]
    feet = joints[:, 24]-joints[:, 28]
    gap = np.sum(feet*lateral, axis=1)
    if not low:
        gap = np.minimum(gap, feet[:, 0])
    # Shift a swing before it intersects its support leg, tapering through the neighbouring steps.
    outside = lateral.copy()
    if not low:
        outside[:, 0] += 1.
        outside /= np.linalg.norm(outside, axis=1)[:, None]
    width, window = (.14, 7) if low else (.19, 13)
    take['cleanup'].update(ankleWidth=width, swingWindow=window)
    deficit = np.maximum(0., width-gap)
    load = contacts.reshape(-1, 2, 2).max(axis=2)
    for side, j in enumerate((22, 26)):
        free = .5+.45*(load[:, 1-side]-load[:, side])
        margin = gaussian_filter1d(maximum_filter1d(free*deficit, window), 2)
        ankle = joints[:, j+2] + (1-2*side)*margin[:, None]*outside
        hip = root + q[:, 0] @ rest[j]
        axis = ankle-hip
        length = np.linalg.norm(axis, axis=1, keepdims=True)
        axis /= length
        a, b = np.diff(rest[j:j+3], axis=0)
        length = np.minimum(length, np.linalg.norm(a)+np.linalg.norm(b)-.0001)
        t = (a@a + length**2 - b@b)/(2*length)
        pole = q[:, j, :, 2].copy()
        pole -= axis*np.sum(axis*pole, axis=1, keepdims=True)
        knee = t*axis + np.sqrt(a@a-t*t)*pole/np.linalg.norm(pole, axis=1, keepdims=True)
        for k, bone, target in [(j, a, knee), (j+1, b, length*axis-knee)]:
            u = (q[:, k] @ bone) / np.linalg.norm(bone)
            v = target / np.linalg.norm(target, axis=1, keepdims=True)
            delta = Rotation.from_quat(np.c_[np.cross(u, v), 1+np.sum(u*v, axis=1)])
            q[:, k] = delta.as_matrix() @ q[:, k]


def standing(session, idle, trace):
    card = DanceCard(session, idle, trace.copy(), 'standing')
    # Sample target poses from uninterrupted natural forecasts. The predicted path
    # and stride timing come from the card, never from a repeated cycle.
    guides = {}
    for gait, speed in [('walk', 1.36), ('run', 2.65)]:
        recipe = Recipe(session)
        guides[gait] = forecast(recipe, idle, 12, speed)
        card.context[gait] = recipe.segments

    def drive(seconds, speed, degrees=0, grade=0., stop=False):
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
            root[:, 1] += poses[0][:, 1]-.975-(.035 if grade else 0.)
            body = poses[1].copy()
            lean, gaze = (15, -5) if grade > 0 else (4, 17) if grade < 0 else (0, 0)
            bank = -np.clip(speed*degrees/seconds/16, -15, 15)
            body[:, 1:4] = rotation('x', lean) @ body[:, 1:4]
            body[:, 4:10] = rotation('x', gaze) @ body[:, 4:10]
            body[:, 1:22] = rotation('z', bank) @ body[:, 1:22]
            q[:] = q @ body
            return dict(guide=gait, first=index, lean=lean, gaze=gaze, bank=bank)
        tokens = 7 if grade or stop or (degrees and not speed) else 9 if abs(degrees/seconds)>90 else 12
        card.drive(seconds, speed, turn=rad(degrees), grade=grade, cue=cue, hard_stop=stop, max_tokens=tokens)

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
        drive(1., 0., stop=True)
    for sign in (1, -1):
        for angle in (90, 180):
            # Vary approach duration to load the other foot before reversing direction.
            drive(1.5 if sign == 1 else 1.2, 3.)
            drive(.8, 2.3, sign*angle)
            drive(1., 3.)
        drive(1., 0., stop=True)
    drive(1., 1.15)
    for sign in (1, -1):
        drive(3.5, 1.2, grade=sign*.24)
        drive(3.5, 2.65, grade=.16 if sign > 0 else -.13)
    drive(1., 1.45)
    drive(1.6, 0.)
    take = card.take()
    take['contact_options'].update(enter_height=.085, hold_height=.105, enter_speed=.72, hold_speed=.81,
                                   hold_confidence=.16)
    return take


def crouching(session, idle, trace):
    low = stance(session.rest, .665, .17, 44)
    entry = DanceCard(session, idle, trace, 'crouch')
    entry.drive(.6, 0.).drive(1.6, 0., cue=low)
    card = DanceCard(session, cut(entry.motion, entry.frame-3, entry.frame+1),
                     dict(take='standToCrouch', first=entry.frame-3), 'crouch')
    card.drive(2., 0., cue=low)
    for speed in (1.05, 1.95):
        for angle in range(0, 360, 45):
            card.drive(1.5, speed, travel_yaw=rad(angle), cue=low)
        card.drive(1., 0., cue=low)
    for sign in (1, -1):
        card.drive(2., 1.4, turn=sign*rad(120), cue=low)
        card.drive(.8, 1.15, turn=-sign*rad(120), cue=low)
        card.drive(1., 0., cue=low)
    exit_card = DanceCard(session, cut(card.motion, card.frame-3, card.frame+1),
                          dict(take='crouch', first=card.frame-3), 'standing')
    def upright(target, frame):
        target[0][:, 1] = idle[0][12:16, 1]
        target[1][:] = idle[1][12:16]
        return dict(guide='idle', first=12)
    exit_card.drive(.6, 0., cue=low).drive(1.8, 0., cue=upright)
    takes = dict(standToCrouch=entry.take(), crouch=card.take(), crouchToStand=exit_card.take())
    for name, take in takes.items():
        fit_stance(take, session.rest, low=True, transition=name != 'crouch')
        take['contact_options'].update(enter_speed=.52, hold_speed=.67, enter_height=.06, hold_height=.08)
    return takes


def aiming(session, idle, trace):
    ready = stance(session.rest, .88, .265, 14, True)
    # Oversteer the cue to counter SOMA's tendency to square the hips to the target.
    card = DanceCard(session, idle, trace, 'aim', yaw=rad(-40), aim_yaw=0.)
    card.drive(2., 0., cue=ready)
    for speed in (1.17, 2.15):
        for angle in range(0, 360, 45):
            card.drive(2., speed, travel_yaw=rad(angle), cue=ready)
        card.drive(1., 0., cue=ready)
    for angle in (24, -48, 24):
        card.drive(1.2, 0., turn=rad(angle), cue=ready)
    card.drive(1., 0., cue=ready)
    take = card.take()
    fit_stance(take, session.rest)
    take['contact_options'].update(enter_speed=.53, hold_speed=.64, enter_height=.06, hold_height=.08)
    return take


if __name__ == '__main__':
    session = SomaSession(sys.argv[1], 'DmlExecutionProvider')
    idle, trace = settle(session)
    takes = dict(standing=standing(session, idle, trace), **crouching(session, idle, trace),
                 aim=aiming(session, idle, trace))
    transition = dict(speed_edges=[], turn_edges=[], grade_edges=[])
    coverage = dict(
        standing=dict(speed_edges=[.2, 1., 1.9, 2.7, 3.7, 4.8], turn_edges=[-150, -60, -15, 15, 60, 150],
                      grade_edges=[-.2, -.05, .05, .2]),
        crouch=dict(speed_edges=[.2, 1., 1.5], turn_edges=[-60, -15, 15, 60], grade_edges=[], compass=True),
        aim=dict(speed_edges=[.2, 1., 1.5], turn_edges=[], grade_edges=[], compass=True),
        standToCrouch=transition, crouchToStand=transition)
    save_card(tools / 'dancecard.json.gz', session, takes, idle, coverage)
