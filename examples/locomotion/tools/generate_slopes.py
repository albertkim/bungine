"""Generate two ramp cycles. Run like generate.py with the same DirectML environment."""

import sys

import numpy as np

from generate import base_takes, tilt, tools
from sequence import Recipe, blend, cut, cycle_se2, save_source, tile_se2, transform_se2
from soma import FPS, SomaSession


def ramp(session, walk, grade, speed, a, b):
    # Root-only descent often becomes a jump. Guide with four moving poses
    # from the SOMA walk, placed continuously along the same inclined line.
    recipe = Recipe(session)
    lean, gaze = (21, -7) if grade > 0 else (5, 29)

    def cue(phase, z, origin):
        poses = tile_se2(walk['motion'], walk['cycle_delta'], phase, phase + 4)
        root, q = poses[:2]
        root[:, 2] = z + np.arange(4) * speed / FPS
        root[:, 1] += grade * root[:, 2] - origin - .035
        q[:, 1:4] = tilt('x', lean) @ q[:, 1:4]
        q[:, 4:10] = tilt('x', gaze) @ q[:, 4:10]
        return poses

    motion = cue(19, -speed * .1, 0)
    for i in range(17):
        # Rebase Y before each call to stay near the model's training floor.
        # Continue from the last four generated poses, before the target.
        at = 9 * i
        z = motion[0][at if i else 3, 2]
        origin = grade * (z + .6 * speed * (.25 if grade > 0 else .5))
        motion[0][:, 1] -= origin
        phase = 22 + round((at + 18) * .94)
        target = cue(phase, z + .6 * speed, origin)
        anchor = dict(take='walk', first=phase, z=z + .6 * speed, speed=speed, origin_y=origin,
                      grade=grade, lower=.035, lean_deg=lean, gaze_deg=gaze)
        context = None if i else dict(take='walk', first=19, z=-speed * .1, origin_y=0, ramp_cue=True)
        motion = recipe.predict(motion, target, at=at if i else None, context=context, anchor=anchor,
                                count=4, body=True, min_tokens=6, max_tokens=7)
        motion[0][:, 1] += origin

    # Close and tile in ramp-relative space. As with the level walk, take
    # the incidental yaw and lateral drift out of the lap transform.
    root = motion[0]
    root[:, 1] -= grade * root[:, 2]
    lap, delta = cycle_se2(motion, a, b)
    full = tile_se2(lap, delta, 0, b - a + 1)
    x, _, z = full[0][0] - full[0][-1]
    travel = (0, root[b, 2] - root[a, 2], 0)
    straight = transform_se2(full, x, z + travel[1], -delta[2], pivot=full[0][-1])
    return dict(motion=cut(blend(full, straight), 0, -1), cycle_delta=travel, loop=True,
                recipe=dict(segments=recipe.segments, grade=grade,
                            cycle_se2=dict(a=a, b=b, width=7, align=travel)),
                contact_options=dict(enter_height=.18, hold_height=.21, enter_speed=.42, hold_speed=.60))


def elevate(name, take, takes):
    grade = take['recipe']['grade']
    path = take['path']
    i, j = take['first'], take['last']
    # A slowly lifting heel can still pass the speed test on a descent.
    # Release it once both SOMA probes go quiet under the opposite stance.
    confidence = np.max(np.reshape(take['rawContacts'], (-1, 2, 2)), axis=2)
    releasing = (confidence < .20) & (confidence[:, ::-1] > .5) & (take['contacts'][:, ::-1] > .5)
    take['contacts'][releasing] = 0
    plants = take['contacts'][i:j] > .5
    strikes = np.argwhere(plants & ~np.roll(plants, 1, axis=0))[:, 1]
    if len(strikes) != 4 or (strikes == np.roll(strikes, 1)).any():
        raise ValueError(f'{name} needs four alternating strikes')
    yaw = path[i:j, 2].mean()
    path[:, 2] -= yaw
    # Keep a little knee flexion in reserve at the long reach downhill.
    reserve = .012 if grade > 0 else .03
    take['root'][:, 1] += grade * take['root'][:, 2] - reserve
    return [dict(op='release', below=.20, opposite=.5), dict(op='subtract_mean_yaw', yaw=yaw), dict(op='restore_ramp', grade=grade, lower=reserve)]


if __name__ == '__main__':
    session = SomaSession(sys.argv[1], 'DmlExecutionProvider')
    seeds = base_takes(session)
    idle = next(seeds)[1]['motion']
    walk = next(seeds)[1]
    takes = dict(walkUp=ramp(session, walk, .46, .92, 48, 120),
                 walkDown=ramp(session, walk, -.46, .72, 46, 117))
    save_source(tools / 'slopes.json.gz', takes, session.rest, idle, provider=session.provider, adjust_path=elevate)
