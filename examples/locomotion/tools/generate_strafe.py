"""Generate the two backward SOMA cycles. Run like generate.py in the same DirectML environment."""

import sys

import numpy as np

from generate import base_takes, dynamics, tools
from sequence import Recipe, blend, cut, cycle_se2, save_source, tile_se2, transform_se2
from soma import SomaSession, fk, heading


def backpedal(session, idle, gait, speed, distance, a, b):
    recipe = Recipe(session)
    # Four moving goals steer velocity along -Z while the actor faces +Z.
    # Use only the last four poses actually played from the preceding span.
    motion = recipe.predict(cut(idle, 0, 4), dict(z=-.8 * distance, speed=-speed),
                            context=dict(take='idle', first=0), body=False, min_tokens=12)
    for _ in range(3):
        at = len(motion[0]) - 16
        target = dict(z=motion[0][at, 2] - distance, speed=-speed)
        motion = recipe.predict(motion, target, at=at, body=False, min_tokens=12)

    # Close at mid-stance. Remove incidental lateral drift and heading change
    # over the whole lap without straightening the pelvis within each step.
    cycle, delta = cycle_se2(motion, a, b)
    lap = tile_se2(cycle, delta, 0, b - a + 1)
    x, _, z = lap[0][0] - lap[0][-1]
    travel = (0, motion[0][b, 2] - motion[0][a, 2], 0)
    aligned = transform_se2(lap, x, z + travel[1], -delta[2], pivot=lap[0][-1])
    loop = cut(blend(lap, aligned), 0, -1)
    joints = fk(*loop[:2], session.rest)
    feet = joints[:, 24] - joints[:, 28]
    yaw = heading(joints)
    if (feet[:, 0] * np.cos(yaw) - feet[:, 2] * np.sin(yaw) <= 0).any():
        raise ValueError(f'{gait} crosses the ankles')
    return dict(motion=loop, cycle_delta=travel, loop=True, allow_airborne=gait == 'run',
                recipe=dict(segments=recipe.segments, cycle_se2=dict(a=a, b=b, width=7, align=travel)),
                contact_options=dynamics(gait))


if __name__ == '__main__':
    session = SomaSession(sys.argv[1], 'DmlExecutionProvider')
    idle = next(base_takes(session))[1]['motion']
    takes = dict(walkBack=backpedal(session, idle, 'walk', 1.25, 2.30, 58, 114),
                 runBack=backpedal(session, idle, 'run', 2.25, 3.88, 65, 107))
    save_source(tools / 'strafe.json.gz', takes, session.rest, idle, provider=session.provider)
