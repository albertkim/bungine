"""Generate the locomotion example's 30 Hz base performance.

python generate.py <directory containing soma.onnx and joints.npy>
Python 3.12, onnxruntime-directml 1.24.4, onnx 1.23.2, numpy 2.5.5, scipy 1.18.1.
NVIDIA MotionBricks SOMA v6, NVIDIA Open Model Agreement. No sample motions.
https://github.com/NVlabs/motionbricks/tree/54fc563aeaaf819a753d72cc9fdc6713989cdd43#license
https://media.githubusercontent.com/media/NVlabs/motionbricks/54fc563aeaaf819a753d72cc9fdc6713989cdd43/motionbricks/assets/onnx/soma/mmm_v6_soma_fp16.onnx
https://huggingface.co/nvidia/MotionBricks/resolve/main/soma/soma-v6-nova-4n8g-ea43dd8-fp32-v1/mmm-v6-soma-pose-nova-4n8g-ea43dd8-fp32-v1/version_0/skeleton/joints.npy
"""

import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import isotonic_regression

tools = Path(__file__).resolve().parent
sys.path.insert(0, str(tools.parents[2] / 'pipeline' / 'motion-bricks'))
from soma import FPS, SomaSession, goal
from sequence import (blend, combine, cut, cycle_se2, Recipe, extract_contacts,
                      extract_root_path, save_source, tile_se2, transform_se2)


def stand(rest, shift):
    def rotation(x=0, y=0, z=0):
        return Rotation.from_euler('xyz', [x, y, z], degrees=True).as_matrix()

    def unit(v):
        return v / np.linalg.norm(v)

    # Two stationary cues, slightly different weight and gaze. No motion keys.
    r = np.array([0.026 * shift, 1.019, 0])
    q = np.tile(np.eye(3), (30, 1, 1))
    q[0] = rotation(3, -2 * shift, -shift)
    q[1:4] = rotation(3 + shift, 3 * shift, 1.5 * shift)
    q[4:6] = rotation(1, 4 * shift)
    q[6:10] = rotation(-1, 7 * shift, shift)
    for side, a, j in [(1, 10, 22), (-1, 16, 26)]:
        q[a] = q[3] @ rotation(0, -side * 3, -side * 7)
        q[a + 1] = rotation(7 + side * shift * 2, 0, 0) @ rotation(z=-side * 85)
        q[a + 2] = rotation(-9 + side * shift * 3, side * 10, 0) @ rotation(z=-side * 91)
        q[a + 3 : a + 6] = rotation(-7 + side * shift * 3, side * 15, 0) @ rotation(z=-side * 93)
        q[j + 2 : j + 4] = rotation(0, side * 8)
        hip = r + q[0] @ rest[j]
        ankle = np.array([side * 0.125, 0.082, -0.015])
        d = ankle - hip
        u = unit(d)
        thigh, shin = np.linalg.norm(np.diff(rest[j : j + 3], axis=0), axis=1)
        distance = np.linalg.norm(d)
        along = (thigh**2 + distance**2 - shin**2) / (2 * distance)
        pole = np.array([side * 0.12, 0, 1])
        knee = hip + along * u + np.sqrt(max(thigh**2 - along**2, 0)) * unit(pole - u * (u @ pole))
        for k, b in [(j, knee - hip), (j + 1, ankle - knee)]:
            a0 = unit(rest[k + 1] - rest[k])
            q[k] = Rotation.from_quat(np.r_[np.cross(a0, unit(b)), 1 + a0 @ unit(b)]).as_matrix()
    return np.repeat(r[None], 4, 0), np.repeat(q[None], 4, 0)


GAITS = ('idle', 'walk', 'run', 'sprint')
ORDER = '''
idle turnLeft90 turnRight90 turnLeft180 turnRight180
walk walkArcLeft walkArcRight startWalkFwdLeft startWalkFwdRight
startWalkLeft90 startWalkRight90 startWalkBack180 stopWalkLeft stopWalkRight
cutWalkLeft90 cutWalkRight90 pivotWalkLeft180 pivotWalkRight180 run
runArcLeft runArcRight startRunLeft startRunRight startRunLeft90
startRunRight90 startRunBack180 walkToRun runToWalk stopRunLeft
stopRunRight cutRunLeft90 cutRunRight90 pivotRunLeft180 pivotRunRight180
sprint sprintArcLeft sprintArcRight runToSprint sprintToRun
stopSprintLeft stopSprintRight cutSprintLeft90 cutSprintRight90 pivotSprintLeft180
pivotSprintRight180
'''.split()

# name, gaits in/out, phases in/out, degrees, XZ, tokens, last frame
LINKS = [
    ('startWalkLeft90', 'idle', 'walk', 3, 15, 90, [0.9343468037284838, 0.11031912503164329], 10, 96),
    ('startWalkRight90', 'idle', 'walk', 49, 11, -90, [-1.3575972842167459, -0.06712870939137175], 13, 108),
    ('startWalkBack180', 'idle', 'walk', 10, 22, 180, [-0.04288246630033364, -1.4546085461103728], 14, 112),
    ('startRunLeft', 'idle', 'run', 111, 2, 0, [0.014647083616079748, 2.060251674330876], 11, 100),
    ('startRunRight', 'idle', 'run', 17, 35, 0, [0.06090096767616088, 2.2867978782525094], 12, 104),
    ('startRunLeft90', 'idle', 'run', 47, 27, 90, [1.7312725444261015, 0.030811530574343826], 10, 96),
    ('startRunRight90', 'idle', 'run', 28, 5, -90, [-2.2633198375334573, 0.09427975470418631], 12, 104),
    ('startRunBack180', 'idle', 'run', 0, 30, 180, [0.04793959464254684, -2.3815919932350456], 13, 108),
    ('walkToRun', 'walk', 'run', 41, 5, 0, [0.0103228993896185, 3.4796768837839425], 14, 112),
    ('runToWalk', 'run', 'walk', 17, 10, 0, [-0.07293649965434644, 3.2063599167022105], 13, 108),
    ('runToSprint', 'run', 'sprint', 8, 13, 0, [-0.08933667090024876, 5.513744870116684], 12, 104),
    ('sprintToRun', 'sprint', 'run', 18, 40, 0, [0.08798692092223281, 6.492419476347604], 14, 112),
    ('stopRunLeft', 'run', 'idle', 32, 92, 0, [0.08495848092696659, 2.2226969271761376], 14, 112),
    ('stopRunRight', 'run', 'idle', 24, 90, 0, [0.0553848923650217, 2.073497456321989], 13, 108),
    ('stopSprintLeft', 'sprint', 'idle', 33, 78, 0, [0.013271734378141747, 2.929137230445565], 12, 104),
    ('stopSprintRight', 'sprint', 'idle', 7, 109, 0, [-0.0034243518295880016, 2.5722608457600677], 13, 108),
    ('cutWalkLeft90', 'walk', 'walk', 9, 62, 90, [1.324480144116728, 1.256885750498272], 16, 120),
    ('cutWalkRight90', 'walk', 'walk', 47, 63, -90, [-1.1828893870755615, 1.2356072361093466], 15, 116),
    ('pivotWalkLeft180', 'walk', 'walk', 54, 57, 180, [0.1516537476384587, 0.01593720836309015], 16, 120),
    ('pivotWalkRight180', 'walk', 'walk', 17, 6, -180, [-0.23783504532374702, 0.18345382321156944], 16, 120),
    ('cutRunLeft90', 'run', 'run', 35, 13, 90, [2.841871762951059, 3.123727491171116], 16, 120),
    ('cutRunRight90', 'run', 'run', 16, 23, -90, [-1.9193146834327355, 1.725253673604291], 11, 100),
    ('pivotRunLeft180', 'run', 'run', 38, 37, 180, [0.4926512583875172, -0.04392858425335225], 16, 120),
    ('pivotRunRight180', 'run', 'run', 33, 1, -180, [-0.3373657680269109, 0.12761640310090516], 14, 112),
    ('cutSprintLeft90', 'sprint', 'sprint', 27, 23, 90, [4.436750788206587, 4.455668293461505], 14, 112),
    ('cutSprintRight90', 'sprint', 'sprint', 14, 9, -90, [-3.708859953123771, 3.6681306470330695], 14, 112),
]

# name, phase, step gait/phase/yaw/XZ, tokens, count, join, exit phase/yaw/tokens, last frame
TURNS = [
    ('turnLeft90', 73, 'walk', 0, 1.208551670071979, [0.053322337363191114, -0.10782131791781242], 7, 3, 45, 91, 1.5707963267948966, 10, 116),
    ('turnRight90', 24, 'walk', 50, -0.9023326969795006, [0.05065069158996256, 0.02348450861776083], 6, 4, 41, 30, -1.5707963267948966, 10, 112),
    ('turnLeft180', 39, 'walk', 7, 2.2312166746510513, [-0.07385004044449121, 0.158517288743718], 7, 3, 43, 46, 3.141592653589793, 10, 114),
    ('turnRight180', 39, 'run', 23, -1.6664692969981871, [0.1028201083729941, -0.09532183417353365], 6, 3, 46, 50, -3.141592653589793, 11, 121),
]

# name, run guide, guide frame/XZ, phase, tokens, join, exit phase/degrees/XZ/tokens, last frame
REVERSALS = [
    ('pivotSprintLeft180', (22, 6, 180, [0.4286721830805842, 0.15040931910137456], 15), 56, [0.1049952585148749, 2.557611542809427], 11, 10, 62, 27, 180, [0.2935208478379789, 0.5184009140093564], 9, 124),
    ('pivotSprintRight180', (7, 5, -180, [-0.22375884610779487, 0.1518025559883286], 12), 51, [-0.2713038148436949, 1.7481003364840193], 11, 9, 59, 6, -180, [-0.5338445761203683, -0.7126089881953588], 9, 121),
]


def base_takes(session):
    rest = session.rest

    def strikes(plants):
        return np.argwhere(plants[1:] & ~plants[:-1]) + [1, 0]

    def transition(motion, first, last, lead, stopping, recipe):
        plants = extract_contacts(motion, rest) > .5
        events = [(i, h) for i, h in strikes(plants) if first <= i <= last]
        if not events or events[0][1] != lead:
            raise ValueError(f'Lead {lead}: wrong leading foot')
        end = events[-1 if stopping else 0][0]
        if last - end < 21 or (stopping and not plants[end:last + 1].all()):
            raise ValueError(f'Lead {lead}: incomplete recovery')
        return dict(motion=motion, first=first, last=last, recipe=recipe,
                    snap_start_stance=not stopping, snap_end_stance=stopping)

    r = Recipe(session)
    idle = r.predict(stand(rest, -1), stand(rest, 1), context=dict(stand=-1), anchor=dict(stand=1), min_tokens=16)
    pause = r.predict(idle, cut(idle, 33, 37), at=46, anchor=dict(segment=0, first=33), min_tokens=14)
    back = r.predict(pause, cut(idle, 6, 10), at=len(pause[0]) - 13, anchor=dict(segment=0, first=6), min_tokens=14)
    # A stationary crossfade avoids accumulating the weight shift between laps.
    still = combine(blend(cut(back, -21, -1), cut(back, 2, 22)), cut(back, 22, -21))
    yield 'idle', dict(motion=still, loop=True, cycle_delta=(0, 0, 0), snap_start_stance=True,
                       recipe=dict(segments=r.segments, seam=dict(tail=-21, head=2, width=20)),
                       path_options=dict(stationary=True))

    context = cut(idle, 43, 47)
    cue = dict(take='idle', segment=0, first=43)
    r = Recipe(session)
    stream = r.predict(context, dict(x=-.035, z=1.65, speed=1.36), context=cue, body=False)
    for _ in range(4):
        at = len(stream[0]) - 14
        target = dict(z=stream[0][at, 2] + 2.55, speed=1.36)
        stream = r.predict(stream, target, at=at, body=False, min_tokens=12)

    landings = [int(i) for i, h in strikes(extract_contacts(stream, rest) > .5) if h == 0]
    # Straight walking must not accumulate a small turn every two strides.
    a, b = landings[2], landings[4]
    path = extract_root_path(stream, rest)
    cycle, delta = cycle_se2(stream, a, b)
    n = len(cycle[0])
    lap = tile_se2(cycle, delta, 0, n + 1)
    travel = (0, path[b, 1] - path[a, 1], 0)
    x, _, z = lap[0][0] - lap[0][-1]
    aligned = transform_se2(lap, x, z + travel[1], -delta[2], pivot=lap[0][-1])
    walk = cut(blend(lap, aligned), 0, -1)
    yield 'walk', dict(motion=walk, loop=True, cycle_delta=travel,
                       recipe=dict(segments=r.segments, cycle_se2=dict(a=a, b=b, width=7, align=travel)))

    padded = tile_se2(walk, travel, -10, n + 11)
    land = strikes(extract_contacts(padded, rest) > .5)
    for lead, side in enumerate(['Left', 'Right']):
        # Guide the second landing with four interior frames, leaving a stride for matching.
        phase = int([i - 10 for i, h in land if h != lead and 0 <= i - 10 < n][-1 if lead == 0 else 0])
        following = tile_se2(walk, travel, phase - 7, phase + 56)
        x, _, z = following[0][7]
        distance = 1.08 if lead == 0 else 1.14
        following = transform_se2(following, -x, distance - z)
        r = Recipe(session)
        anchor = dict(take='walk', phase=phase, x=0, z=distance, yaw=0)
        start = r.predict(context, cut(following, 7, 11), context=cue, anchor=anchor, min_tokens=11)
        start = combine(cut(start, 0, -8), blend(cut(start, -8), cut(following, 0, 8)), cut(following, 8))
        start = combine(cut(still, 35, 44), blend(cut(still, 44, 54), cut(start, 9, 19)), cut(start, 19))
        recipe = dict(segments=r.segments, entry=dict(take='idle', first=35, at=9, overlap=10),
                      exit=dict(first=phase-7, end=phase+56, overlap=8))
        yield 'startWalkFwd' + side, transition(start, 9, len(start[0]) - 25, lead, False, recipe)

        phase = int([i - 10 for i, h in land if h == lead and 10 < i - 10 < n][-1])
        before = tile_se2(walk, travel, phase - 32, phase + 5)
        x, _, z = before[0][32]
        quiet = transform_se2(cut(still, 10, 33), x, z + .41)
        r = Recipe(session)
        stop = r.predict(before, quiet, at=27, context=dict(take='walk', first=phase-32, end=phase+5),
                         anchor=dict(take='idle', first=10, dx=x, dz=z+.41), count=1, min_tokens=11)
        stop = combine(cut(stop, 0, -17), blend(cut(stop, -17), cut(quiet, 6)))
        recipe = dict(segments=r.segments, exit=dict(take='idle', first=16, end=33, overlap=17))
        yield 'stopWalk' + side, transition(stop, 22, len(stop[0]) - 4, lead, True, recipe)


def dynamics(gait):
    if gait in ('idle', 'walk'):
        return dict(enter_speed=.42, hold_speed=.60)
    sprint = gait == 'sprint'
    return dict(min_stance_frames=2 if sprint else 3, min_air_gap_frames=1,
                enter_speed=.73 if sprint else .46, hold_speed=.95 if sprint else .64,
                enter_height=.04, hold_height=.047, enter_confidence=.15, hold_confidence=.05)


def forward(angle):
    return np.array([np.sin(angle), np.cos(angle)])


def xz(motion, frame):
    return motion[0][frame, [0, 2]]


def forecast(recipe, idle, frame, speed, rate=0):
    motion = recipe.predict(cut(idle, frame, frame+4), dict(z=speed*1.5, speed=speed),
                            context=dict(take='idle', first=frame), body=False, min_tokens=15)
    yaw, dt = 0, 1.88
    for _ in range(5):
        at = len(motion[0]) - 13
        x, z = xz(motion, at) + dt*speed*np.sinc(rate*dt/2/np.pi)*forward(yaw + rate*dt/2)
        target = dict(x=x, z=z, yaw=yaw+rate*dt, speed=speed, yaw_rate=rate)
        motion = recipe.predict(motion, target, at=at, body=False, min_tokens=15)
        yaw += rate*(len(motion[0]) - 13 - at)/FPS
    return motion


def tilt(axis, angle):
    return Rotation.from_euler(axis, np.radians(angle)).as_matrix()


def strides(recipe, seed, frame, speed, rate, frames, bank, lean, elbow=42):
    # Two equal-pace forecasts keep the seam clear of the boundary tokens.
    def cue(first, yaw, pos):
        window = transform_se2(cut(seed, first, first+4))
        window[0][:, [0, 2]] = goal(*pos, speed=speed)[0][:, [0, 2]]
        q = window[1]
        q[:, 1:22] = tilt('z', -bank) @ tilt('x', lean) @ q[:, 1:22]
        for j, sign in [(11, 1), (17, -1)]:
            q[:, j+1:j+5] = tilt('y', -sign*elbow*.33) @ tilt('x', -elbow) @ q[:, j+1:j+5]
        ref = dict(segment=seed_id, first=first, speed=speed, x=pos[0], z=pos[1], yaw=yaw,
                   bank_deg=bank, lean_deg=lean, elbow_deg=elbow)
        return transform_se2(window, dyaw=yaw, pivot=pos), ref

    seed_id = len(recipe.segments)-1
    turn = rate*frames/FPS
    pos = frames*speed/FPS * np.sinc(turn/2/np.pi) * forward(turn/2)
    start, context = cue(frame-3, 0, (0, -speed/10))
    target, anchor = cue(frame, turn, pos)
    tokens = (frames+7)//4
    first = recipe.predict(start, target, context=context, anchor=anchor, min_tokens=tokens, max_tokens=tokens)
    c, s = np.cos(turn), np.sin(turn)
    target, anchor = cue(frame, 2*turn, pos + pos @ np.array([[c, -s], [s, c]]))
    return recipe.predict(first, target, at=frames-10, anchor=anchor, min_tokens=tokens+2, max_tokens=tokens+3)


def gait_loops(session, idle):
    # Selected pairs of interior strides, with separate predictions for each direction.
    seeds = [(70, 2.72), (12, 2.36), (35, 2.24)]
    for gait, sign, variant, a, b in [
        ('run', 0, 1, 8, 49), ('sprint', 0, 2, 23, 57),
        ('walk', 1, 3, 113, 168), ('walk', -1, 8, 170, 232),
        ('run', 1, 4, 12, 54), ('run', -1, 5, 12, 55),
        ('sprint', 1, 7, 14, 48), ('sprint', -1, 1, 23, 58),
    ]:
        r = Recipe(session)
        name = gait + {0:'', 1:'ArcLeft', -1:'ArcRight'}[sign]
        if gait == 'walk':
            motion = forecast(r, idle, variant*7, 1.48-.04+.014*(variant%5), np.radians(44*sign))
        else:
            i = variant % 3
            seed = forecast(r, idle, *seeds[i])
            run = gait == 'run'
            motion = strides(r, seed, (180 if i == 0 else 60) + variant*2, 2.9 if run else 5.54,
                             np.radians((47 if run else 36)*sign), 41 if run else 33,
                             sign*(9 if run else 15), ([0, 1, 5] if run else [7, 8, 12])[i])

        motion = transform_se2(motion, *-xz(motion, a))
        lap, delta = cycle_se2(motion, a, b, width=6)
        seam = dict(a=a, b=b, width=6, origin_frame=a)
        n = b-a
        options = dynamics(gait)
        padded = tile_se2(lap, delta, -n, 2*n+1)
        plants = extract_contacts(padded, session.rest, allow_airborne=gait!='walk', first=n, last=2*n, **options)
        support = plants[n:2*n] > .5
        steps = np.argwhere(support & ~np.roll(support, 1, axis=0))[:, 1]
        if len(steps) != 4 or (steps == np.roll(steps, 1)).any():
            raise ValueError(f'{name} needs four alternating strikes')
        if not sign:
            full = tile_se2(lap, delta, 0, n+1)
            x, z = xz(full, -1)
            distance = np.linalg.norm([x, z])
            aligned = transform_se2(full, -x, distance-z, -delta[2], pivot=full[0][-1])
            lap, delta = cut(blend(full, aligned), 0, -1), (0, distance, 0.)
            seam['align'] = delta
        yield name, dict(motion=lap, cycle_delta=delta, loop=True, recipe=dict(segments=r.segments, cycle_se2=seam),
                         contact_options=options, allow_airborne=gait!='walk', path_options=dict(xz_sigma=4, heading_window=21))


def placed(takes, gait, phase, yaw, position, entry=False):
    spec = takes[gait]
    first, end = (phase-30, phase+10) if entry else (phase-8, phase+57)
    window = tile_se2(spec['motion'], spec['cycle_delta'], first, end)
    pivot = xz(window, phase-first)
    motion = transform_se2(window, *(position-pivot), yaw, pivot=None if entry else pivot)
    return motion, dict(take=gait, phase=phase, first=first, end=end, yaw=yaw, x=position[0], z=position[1])


def finish(r, before, target, tokens, at=30, count=4):
    motion, context = before
    out, anchor = target
    t = r.predict(motion, cut(out, 8, 12), at=at, context=context, anchor=anchor,
                  count=count, min_tokens=tokens, max_tokens=tokens)
    r.segments[-1]['exit'] = dict(at=8, overlap=9, end=len(out[0]))
    return combine(cut(t, 0, -9), blend(cut(t, -9), cut(out, 0, 9)), cut(out, 9))


def link(r, takes, incoming, outgoing, phase, exit_phase, degrees, pos, tokens):
    start = placed(takes, incoming, phase, 0, (0, 0), entry=True)
    target = placed(takes, outgoing, exit_phase, np.radians(degrees), pos)
    return finish(r, start, target, tokens, count=1 if outgoing=='idle' else 4)


def one_shots(session, takes):
    for name, incoming, outgoing, phase, exit_phase, degrees, pos, tokens, last in LINKS:
        r = Recipe(session)
        motion = link(r, takes, incoming, outgoing, phase, exit_phase, degrees, pos, tokens)
        gait = max((incoming, outgoing), key=GAITS.index)
        yield name, dict(motion=motion, first=25 if incoming=='idle' else 22, last=last,
                         recipe=dict(segments=r.segments), contact_options=dynamics(gait),
                         path_options=dict(xz_sigma=2.7 if degrees else (5 if outgoing=='idle' else 4),
                                           heading_window=11 if degrees else 25),
                         allow_airborne=gait!='walk', snap_start_stance=incoming=='idle', snap_end_stance=outgoing=='idle')

    # Compress the travel of a moving cue to initiate a step, then return to standing.
    for name, phase, gait, step, yaw, pos, tokens, count, at, exit_phase, angle, exit_tokens, last in TURNS:
        r = Recipe(session)
        start, context = placed(takes, 'idle', phase, 0, (0, 0), entry=True)
        window, anchor = placed(takes, gait, step, yaw, pos)
        guide = cut(window, 8, 12)
        anchor['travel_scale'] = .43 if gait=='walk' else .22
        guide[0][:, [0, 2]] = pos + (guide[0][:, [0, 2]]-pos)*anchor['travel_scale']
        first = r.predict(start, guide, at=30, context=context, anchor=anchor,
                          min_tokens=tokens, max_tokens=tokens, count=count)
        end = placed(takes, 'idle', exit_phase, angle, (0, 0))
        motion = finish(r, (first, None), end, exit_tokens, at, count=1)
        yield name, dict(motion=motion, first=25, last=last, recipe=dict(segments=r.segments),
                         contact_options=dynamics('walk'), path_options=dict(xz_sigma=2.8, heading_window=9, stationary=True),
                         snap_start_stance=True, snap_end_stance=True)

    # Brake into a separate run reversal, then forecast the sprint acceleration.
    for name, guide, middle, target, phase, tokens, at, exit_phase, angle, pos, exit_tokens, last in REVERSALS:
        r = Recipe(session)
        src = link(r, takes, 'run', 'run', *guide)
        window = transform_se2(cut(src, middle-8, middle+8), *(target-xz(src, middle)))
        anchor = dict(segment=0, phase=middle, first=middle-8, end=middle+8, x=target[0], z=target[1])
        start = placed(takes, 'sprint', phase, 0, (0, 0), entry=True)
        brake = finish(r, start, (window, anchor), tokens)
        end = placed(takes, 'sprint', exit_phase, np.radians(angle), pos)
        motion = finish(r, (brake, None), end, exit_tokens, at)
        yield name, dict(motion=motion, first=22, last=last, recipe=dict(segments=r.segments),
                         contact_options=dynamics('sprint'), path_options=dict(xz_sigma=2.7, heading_window=11),
                         allow_airborne=True)


def assemble(session):
    takes = dict(base_takes(session))
    takes.update(gait_loops(session, takes['idle']['motion']))
    takes.update(one_shots(session, takes))
    # Align the initial heading of each arc, including its lap transform.
    for name, spec in takes.items():
        if 'Arc' in name:
            motion = spec['motion']
            dx, dz, theta = spec['cycle_delta']
            padded = tile_se2(motion, spec['cycle_delta'], -30, 31)
            yaw = extract_root_path(padded, session.rest, **spec['path_options'])[30, 2]
            spec['motion'] = transform_se2(motion, dyaw=-yaw)
            dx, _, dz = tilt('y', -np.degrees(yaw)) @ [dx, 0, dz]
            spec['cycle_delta'] = (dx, dz, theta)
            spec['recipe']['cycle_se2']['rotate'] = -yaw

    # The wider trainers need a little more clearance on three crossing steps.
    for name, side, frame, radius, offset in [
        ('startWalkBack180', 'right', 43, 7, [.027, 0, 0]),
        ('pivotSprintLeft180', 'right', 51, 4, [0, .025, .009]),
        ('pivotSprintRight180', 'left', 42, 2, [-.016, 0, 0]),
    ]:
        edit = dict(side=side, frame=frame, radius=radius, offset=offset)
        takes[name]['cleanup'] = dict(swingOffsets=dict(trainers=[edit]))
    if set(takes) != set(ORDER):
        raise ValueError('Incomplete take list')
    return {name: takes[name] for name in ORDER}


def adjust_path(name, take, takes):
    # Keep incidental twists and weight shifts on the pelvis. Only the ground track changes.
    def ease(x):
        x = np.clip(x, 0, 1)
        return x*x*(3-2*x)

    i, j, path = take['first'], take['last'], take['path']
    if take['loop']:
        if 'Arc' in name or name=='idle':
            return []
        mean = path[i:j, 2].mean()
        path[:, 2] -= mean
        return [dict(op='subtract_mean_yaw', yaw=mean)]

    angle = (90 if '90' in name else 180 if '180' in name else 0)*(-1 if 'Right' in name else 1)
    idle = takes['idle']
    base = idle['path'][idle['first'], 2] if take['snapStartStance'] else 0.
    f = np.arange(len(path))
    entry, exit_frames = 18, 21
    path[:, 2] += (base-path[i, 2])*ease(1-np.maximum(0, f-i)/entry)
    path[:, 2] += (base+np.radians(angle)-path[j, 2])*ease(1-np.maximum(0, j-f)/exit_frames)
    post = [dict(op='ease_yaw', start=base, end=base+np.radians(angle), entry_frames=entry, exit_frames=exit_frames)]
    if name.startswith('stop'):
        # Remove residual travel after braking, leaving the weight shift on the hips.
        end, brake, settle = j-22, 6, 9
        velocity = np.diff(path[i:end+1, :2], axis=0)
        speed = np.linalg.norm(velocity, axis=1)
        fit = isotonic_regression(speed, increasing=False).x
        fixed = velocity*(fit/np.maximum(1.e-8, speed)*ease((end-np.arange(i, end))/brake))[:, None]
        path[i+1:end+1, :2] = np.cumsum(fixed, axis=0)
        path[end:, :2] = path[end, :2]
        path[:, 2] *= 1-ease((f-end+settle)/settle)
        post.append(dict(op='isotonic_brake', end=end, brake_frames=brake, yaw_frames=settle))
    return post


if __name__ == '__main__':
    session = SomaSession(sys.argv[1])
    print('Generating with', session.provider)
    takes = assemble(session)
    filename = tools / 'source.json.gz'
    save_source(filename, takes, session.rest, takes['idle']['motion'], provider=session.provider,
                adjust_path=adjust_path)
    print(len(takes), 'takes,', filename.stat().st_size, 'bytes')
