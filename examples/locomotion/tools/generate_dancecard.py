"""Stage 1 Hub-and-Spoke MotionBricks (SOMA v6) Locomotion Matrix Generator.

Architecture:
  1. Generate clean canonical steady-state HUBS (idle, walk, jog, run, fast, crouch, backpedal).
  2. Automatically detect clean Left-foot and Right-foot plant launch windows in each Hub.
  3. Branch independent modular SPOKES directly off those 4-frame moving Hub windows:
     - Directional starts from idle (0, +/-90, 180 deg) at walk/run/fast
     - Braking stops from walk/jog/run/fast on both L & R feet
     - Speed shifts (walk <-> jog <-> run <-> fast)
     - Banked curves (arcs) at walk/run/fast
     - Sharp 90 & 180 cuts BY SPEED (walk, run, fast) on both L & R feet
     - Slopes (flat -> uphill/downhill -> flat) at walk/jog/run
     - Stand <-> crouch transitions (idle, walk, jog)
     - Moving aim hemisphere flips (+42 <-> +140, -42 <-> -140)
     - Short compound combos (zig-zag cuts, fast reversal)
  4. Score every take in a Stage 1 QA manifest and auto-flag bad cells so they never pollute matching.
"""

import argparse
import os
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.dont_write_bytecode = True
tools = Path(__file__).resolve().parent
sys.path.insert(0, str(tools.parents[2] / 'pipeline' / 'motion-bricks'))
from dancecard import (DanceCard, branch_context, find_phase, harvest_arc_loop,
                       harvest_strafe_loop, save_card, straighten_hub_loop)
from sequence import Recipe, blend, combine, cut
from soma import FPS, SomaSession

rad = np.radians
WALK, JOG, RUN, FAST = 1.5, 2.3, 3.2, 4.5
CROUCH_HEIGHT = .66
CROUCH_WALK, CROUCH_JOG = 1.15, 1.75
STAND_CONTACTS = dict(enter_height=.085, hold_height=.105, enter_speed=.72, hold_speed=.81, hold_confidence=.16)
CROUCH_CONTACTS = dict(enter_speed=.55, hold_speed=.70, enter_height=.065, hold_height=.085)


def stand(rest, shift):
    def rotation(x=0, y=0, z=0):
        return Rotation.from_euler('xyz', [x, y, z], degrees=True).as_matrix()

    def unit(v):
        return v / np.linalg.norm(v)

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


def forecast(recipe, idle, frame, speed, rate=0):
    motion = recipe.predict(cut(idle, frame, frame + 4), dict(z=speed * 1.5, speed=speed),
                            context=dict(take='idle', first=frame), body=False, min_tokens=15)
    yaw, dt = 0, 1.88
    for _ in range(5):
        at = len(motion[0]) - 13
        angle = yaw + rate * dt / 2
        x, z = motion[0][at, [0, 2]] + dt * speed * np.sinc(rate * dt / 2 / np.pi) * np.array([np.sin(angle), np.cos(angle)])
        target = dict(x=x, z=z, yaw=yaw + rate * dt, speed=speed, yaw_rate=rate)
        motion = recipe.predict(motion, target, at=at, body=False, min_tokens=15)
        yaw += rate * (len(motion[0]) - 13 - at) / FPS
    return motion


def rot(axis, angle):
    return Rotation.from_euler(axis, angle, degrees=True).as_matrix()


def curved_crouch_cue(rest, height=CROUCH_HEIGHT, width=.15):
    """Progressive thoracic C-curve stealth crouch cue with calm natural arms."""
    _, pose = stand(rest, 0)
    q = pose[0]
    q[0] = rot('x', 18)
    q[1] = rot('x', 28)
    q[2] = rot('x', 39)
    q[3] = rot('x', 49)
    q[4] = rot('x', 24)
    q[5] = rot('x', 12)
    q[6:10] = rot('x', 4)
    for side, j, arm in [(1, 22, 10), (-1, 26, 16)]:
        hip = [0., height, 0.] + q[0] @ rest[j]
        ankle = np.array([side * width, .083, .04 + side * .14])
        axis = ankle - hip
        d = np.linalg.norm(axis)
        axis /= d
        u, v = np.diff(rest[j : j + 3], axis=0)
        t = (u @ u + d * d - v @ v) / (2 * d)
        pole = np.array([side * .24, 0., 1.])
        pole -= axis * (axis @ pole)
        knee = hip + t * axis + np.sqrt(max(0., u @ u - t * t)) * pole / np.linalg.norm(pole)
        for k, a, b in [(j, u, knee - hip), (j + 1, v, ankle - knee)]:
            a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
            q[k] = Rotation.from_quat(np.r_[np.cross(a, b), 1 + a @ b]).as_matrix()
        q[arm] = q[3] @ rot('y', -side * 10) @ q[arm]
        q[arm + 1] = rot('x', 18) @ rot('z', -side * 78)
        q[arm + 2 : arm + 6] = rot('x', -48) @ rot('z', -side * 86)

    def cue(target, frame):
        root, matrices = target
        root[:, 1] += height - .975
        matrices[:] = matrices @ q
        return dict(height=height, width=width, curve='18-28-39-49')

    return cue


def settle(session):
    recipe = Recipe(session)
    idle = recipe.predict(stand(session.rest, -1), stand(session.rest, 1),
                          context=dict(stand=-1), anchor=dict(stand=1), min_tokens=16)
    return cut(idle, 12, 46), dict(segments=recipe.segments, cut=[12, 46])


def build_matrix(session, idle, trace):
    rest = session.rest
    guides = {}
    for gait, spd in [('walk', 1.36), ('run', 2.8)]:
        r = Recipe(session)
        guides[gait] = forecast(r, idle, 12, spd)

    def idle_cue(target, frame):
        root, q = target
        root[:, 1] += idle[0][12:16, 1] - .975
        q[:] = q @ idle[1][12:16]
        return dict(guide='idle', first=12)

    def upright_cue(gait, start=0):
        def cue(target, frame):
            root, q = target
            guide = guides[gait]
            idx = 40 + (frame - start) % 60
            poses = cut(guide, idx, idx + 4)
            root[:, 1] += poses[0][:, 1] - .975
            q[:] = q @ poses[1]
            return dict(guide=gait, first=idx)
        return cue

    def slope_cue(gait, grade, start=0):
        def cue(target, frame):
            root, q = target
            guide = guides[gait]
            idx = 40 + (frame - start) % 60
            poses = cut(guide, idx, idx + 4)
            root[:, 1] += poses[0][:, 1] - .975
            body = poses[1].copy()
            lean, gaze = (3, -2) if grade > 0 else (-2, 8)
            body[:, 1:4] = rot('x', lean) @ body[:, 1:4]
            body[:, 4:10] = rot('x', gaze) @ body[:, 4:10]
            q[:] = q @ body
            return dict(guide=gait, first=idx, lean=lean, gaze=gaze)
        return cue

    low_cue = curved_crouch_cue(rest)
    takes = {}
    hubs = {}  # name -> (motion, L_ctx, R_ctx)

    def register(name, card, contacts=STAND_CONTACTS):
        tk = card.take(contact_options=contacts)
        takes[name] = tk
        return tk

    # =========================================================================
    # 1. CANONICAL HUBS (steady states + L/R phase anchor extraction)
    # =========================================================================
    # Seamless breathing standing idle loop (loop=True, zero jump seams!)
    r_idle = Recipe(session)
    id0 = r_idle.predict(stand(rest, -1), stand(rest, 1), context=dict(stand=-1), anchor=dict(stand=1), min_tokens=16)
    id1 = r_idle.predict(id0, cut(id0, 33, 37), at=46, anchor=dict(segment=0, first=33), min_tokens=14)
    id2 = r_idle.predict(id1, cut(id0, 6, 10), at=len(id1[0]) - 13, anchor=dict(segment=0, first=6), min_tokens=14)
    still = combine(blend(cut(id2, -21, -1), cut(id2, 2, 22)), cut(id2, 22, -21))
    takes['hub_idle'] = dict(
        motion=still,
        loop=True,
        cycle_delta=(0.0, 0.0, 0.0),
        floorY=[0.0] * len(still[0]),
        recipe=dict(stance='standing', role='idle', speed_tier='idle', support='any',
                    segments=r_idle.segments, seam=dict(tail=-21, head=2, width=20)),
        snap_start_stance=True,
        path_options=dict(stationary=True),
    )
    idle_ctx = (cut(idle, 12, 16), dict(hub='hub_idle', first=12))

    # Separate stationary turns (+/-90, +/-180) so turning in place never interrupts the idle loop
    c_tip = DanceCard(session, idle, trace.copy(), 'standing', role='idle', speed_tier='idle')
    c_tip.drive(.8, 0., cue=idle_cue)
    for ang in (90, -90, 180, -180):
        c_tip.drive(1.2, 0., turn=rad(ang), cue=idle_cue, max_tokens=8)
        c_tip.drive(.8, 0., cue=idle_cue)
    register('hub_turn_in_place', c_tip)

    # Build clean rail-anchored progressive straight hubs, then harvest each into a
    # dead-straight (0.0 cm lateral drift, 0.0 deg yaw drift) seamless 2-stride loop!
    def make_steady_hub(name, speed, tier, prev_ctx=None, ramp_steps=()):
        ctx, tr = prev_ctx if prev_ctx else idle_ctx
        card = DanceCard(session, ctx, tr, 'standing', role='move', speed_tier=tier)
        for dur, spd, use_cue in ramp_steps:
            card.drive(dur, spd, cue=upright_cue('walk') if use_cue == 'walk' else upright_cue('run') if use_cue == 'run' else None)
        card.drive(6.8, speed)
        raw_tk = card.take(contact_options=STAND_CONTACTS)
        raw_mot = raw_tk['motion']
        # Harvest cleanest symmetric 2-stride L-R-L-R loop aligned to exact +Z!
        loop_mot, travel, seam = straighten_hub_loop(raw_mot, rest, STAND_CONTACTS)
        n = len(loop_mot[0])
        takes[name] = dict(
            motion=loop_mot,
            loop=True,
            cycle_delta=travel,
            floorY=[0.0] * n,
            recipe=dict(stance='standing', role='move', speed_tier=tier, support='any',
                        turn_deg=0, seam=seam, segments=card.recipe.segments),
            allow_airborne=True,
            path_options=dict(xz_sigma=4, heading_window=21),
            contact_options=dict(min_stance_frames=2, min_air_gap_frames=1, **STAND_CONTACTS),
        )
        # Extract clean L-plant and R-plant 4-frame launch windows directly from the aligned loop
        # (tiled so phase windows never hit boundaries).
        from sequence import tile_se2
        tiled = tile_se2(loop_mot, travel, 0, n * 3)
        l_idx = find_phase(tiled, rest, 0, start=n // 2, end_pad=n // 2)
        r_idx = find_phase(tiled, rest, 1, start=n // 2, end_pad=n // 2)
        hubs[tier] = dict(motion=loop_mot,
                          L=branch_context(tiled, rest, l_idx, source_name=name),
                          R=branch_context(tiled, rest, r_idx, source_name=name))

    make_steady_hub('hub_walk', WALK, 'walk', ramp_steps=[(1.0, 1.0, 'walk')])
    make_steady_hub('hub_jog', JOG, 'jog', prev_ctx=hubs['walk']['L'], ramp_steps=[(.9, 1.9, None)])
    make_steady_hub('hub_run', RUN, 'run', prev_ctx=hubs['jog']['L'], ramp_steps=[(.9, 2.8, None)])
    make_steady_hub('hub_fast', FAST, 'fast', prev_ctx=hubs['run']['L'], ramp_steps=[(1.0, 3.9, None)])

    # Reusable automatic directional strafe loop harvester (aim diagonals, backpedals, 8-way crouch)
    def make_strafe_loop(name, ctx, stance, speed, tier, travel_deg, contacts, *, cue=None, pos_scale=.9):
        c_dir = DanceCard(session, *ctx, stance, aim_yaw=0., role='move', speed_tier=tier)
        c_dir.drive(6.4, speed, travel_yaw=rad(travel_deg), cue=cue, pos_scale=pos_scale, max_tokens=13)
        raw_tk = c_dir.take(contact_options=contacts)
        mot, travel, seam = harvest_strafe_loop(raw_tk['motion'], rest, rad(travel_deg), contacts)
        n = len(mot[0])
        takes[name] = dict(
            motion=mot,
            loop=True,
            cycle_delta=travel,
            floorY=[0.0] * n,
            recipe=dict(stance=stance, role='move', speed_tier=tier, support='any',
                        aim_yaw=0., travel_deg=travel_deg, seam=seam, segments=c_dir.recipe.segments),
            allow_airborne=True,
            path_options=dict(xz_sigma=4, heading_window=21),
            contact_options=dict(min_stance_frames=2, min_air_gap_frames=1, **contacts),
        )

    # Forward aim diagonal loops (+/-42 deg at walk & run)
    for tier, spd in [('walk', 1.35), ('run', 2.05)]:
        for tag, ang in [('L', 42), ('R', -42)]:
            make_strafe_loop(f'hub_aim_fwd{tag}_{tier}', idle_ctx, 'standing', spd, tier, ang, STAND_CONTACTS)

    # Backpedal loops (180, +/-140 deg at walk & run)
    for tier, spd in [('walk', 1.25), ('run', 1.85)]:
        for tag, ang in [('B', 180), ('BL', 140), ('BR', -140)]:
            make_strafe_loop(f'hub_back_{tag}_{tier}', idle_ctx, 'backpedal', spd, tier, ang, STAND_CONTACTS)

    # Crouch stand <-> crouch transitions (idle, walk, jog)
    c_sc_idle = DanceCard(session, idle, trace.copy(), 'crouch', role='transition', speed_tier='idle')
    c_sc_idle.drive(1.0, 0., cue=idle_cue).drive(1.8, 0., cue=low_cue, pos_scale=.8)
    tk_sc = register('standToCrouch', c_sc_idle, CROUCH_CONTACTS)
    crouch_idle_ctx = branch_context(tk_sc['motion'], rest, len(tk_sc['motion'][0]) - 2, source_name='standToCrouch')

    c_cs_idle = DanceCard(session, *crouch_idle_ctx, 'standing', role='transition', speed_tier='idle')
    c_cs_idle.drive(.8, 0., cue=low_cue, pos_scale=.8).drive(1.6, 0., cue=idle_cue, max_tokens=9)
    register('crouchToStand', c_cs_idle, CROUCH_CONTACTS)

    # Moving stand <-> crouch transitions branched directly from walk & jog hubs!
    for suffix, tier, up_spd, low_spd, gait in [('Walk', 'walk', WALK, CROUCH_WALK, 'walk'),
                                                 ('Jog', 'jog', JOG, CROUCH_JOG, 'run')]:
        c_down = DanceCard(session, *hubs[tier]['L'], 'crouch', role='transition', speed_tier=tier)
        c_down.drive(.9, up_spd, cue=upright_cue(gait)).drive(1.8, low_spd, cue=low_cue, pos_scale=1.0, max_tokens=10)
        tk_down = register('standToCrouch' + suffix, c_down, CROUCH_CONTACTS)
        c_low_ctx = branch_context(tk_down['motion'], rest, len(tk_down['motion'][0]) - 2, source_name='standToCrouch' + suffix)
        c_up = DanceCard(session, *c_low_ctx, 'standing', role='transition', speed_tier=tier)
        c_up.drive(.8, low_spd, cue=low_cue, pos_scale=.9).drive(1.8, up_spd, cue=upright_cue(gait), pos_scale=1.0, max_tokens=10)
        register('crouchToStand' + suffix, c_up, CROUCH_CONTACTS)

    # Seamless 2-stride 8-way crouch loops (all 4 cardinals + all 4 diagonals)
    for tag, ang in [
        ('fwd', 0), ('fwdL', 45), ('left', 90), ('backL', 135),
        ('back', 180), ('backR', -135), ('right', -90), ('fwdR', -45),
    ]:
        make_strafe_loop(f'hub_crouch_{tag}', crouch_idle_ctx, 'crouch', 1.55, 'walk', ang,
                         CROUCH_CONTACTS, cue=low_cue, pos_scale=.85)

    # Seamless breathing crouch idle loop (loop=True, zero jump seams!)
    c_cr = DanceCard(session, *crouch_idle_ctx, 'crouch', role='idle', speed_tier='idle')
    c_cr.drive(3.6, 0., cue=low_cue, pos_scale=.8)
    raw_cr_idle = c_cr.take(contact_options=CROUCH_CONTACTS)['motion']
    cr_still = combine(blend(cut(raw_cr_idle, -21, -1), cut(raw_cr_idle, 12, 32)), cut(raw_cr_idle, 32, -21))
    takes['hub_crouch_idle'] = dict(
        motion=cr_still,
        loop=True,
        cycle_delta=(0.0, 0.0, 0.0),
        floorY=[0.0] * len(cr_still[0]),
        recipe=dict(stance='crouch', role='idle', speed_tier='idle', support='any',
                    segments=c_cr.recipe.segments, seam=dict(tail=-21, head=12, width=20)),
        path_options=dict(stationary=True),
        contact_options=dict(min_stance_frames=2, min_air_gap_frames=1, **CROUCH_CONTACTS),
    )

    # Crouched turn-in-place (+/-90, +/-180) so turning while crouched has real stepping feet
    c_ctip = DanceCard(session, *crouch_idle_ctx, 'crouch', role='idle', speed_tier='idle')
    c_ctip.drive(.8, 0., cue=low_cue, pos_scale=.8)
    for ang in (90, -90, 180, -180):
        c_ctip.drive(1.3, 0., turn=rad(ang), cue=low_cue, pos_scale=.8, max_tokens=8)
        c_ctip.drive(.8, 0., cue=low_cue, pos_scale=.8)
    register('hub_crouch_turn', c_ctip, CROUCH_CONTACTS)

    # =========================================================================
    # 2. INDEPENDENT SPOKES BRANCHED DIRECTLY FROM HUB L/R PHASES
    # =========================================================================

    # 2A. Directional starts from idle (0, +90, -90, 180 deg) at walk & run
    for tier, spd, gait in [('walk', WALK, 'walk'), ('run', RUN, 'run')]:
        for tag, ang in [('fwd', 0), ('left', 90), ('right', -90), ('back', 180)]:
            c = DanceCard(session, *idle_ctx, 'standing', role='start', speed_tier=tier)
            if ang:
                c.drive(.9, 1.2, turn=rad(ang), cue=upright_cue('walk'), max_tokens=9)
            else:
                c.drive(.9, 1.2, cue=upright_cue('walk'))
            if tier == 'run':
                c.drive(.8, 2.3)
            c.drive(1.6, spd)
            tk = register(f'start_{tier}_{tag}', c)
            tk['recipe']['turn_deg'] = ang

    # 2B. Braking stops from EVERY speed tier on BOTH L & R planted feet!
    for tier, spd, decel in [('walk', WALK, None), ('jog', JOG, None),
                             ('run', RUN, 1.6), ('fast', FAST, 2.4)]:
        for side in ('L', 'R'):
            c = DanceCard(session, *hubs[tier][side], 'standing', role='stop', speed_tier=tier, support=side)
            c.drive(.8, spd)
            if decel:
                c.drive(.65, decel, cue=upright_cue('run' if decel > 2 else 'walk'), max_tokens=9)
            c.drive(1.1, 0., cue=idle_cue, max_tokens=9)
            c.drive(.9, 0., cue=idle_cue)
            register(f'stop_{tier}_{side}', c)

    # 2C. Speed shifts (accel & decel between adjacent tiers)
    for name, src_tier, tgt_tier, mid_spd, end_spd, gait in [
        ('shift_walk_run', 'walk', 'run', 2.3, RUN, 'run'),
        ('shift_run_fast', 'run', 'fast', 3.9, FAST, None),
        ('shift_fast_run', 'fast', 'run', 3.6, RUN, 'run'),
        ('shift_run_walk', 'run', 'walk', 2.1, WALK, 'walk'),
    ]:
        c = DanceCard(session, *hubs[src_tier]['L'], 'standing', role='shift', speed_tier=tgt_tier)
        c.drive(.7, mid_spd, cue=upright_cue(gait) if gait else None)
        c.drive(1.8, end_spd, cue=upright_cue(gait) if gait and end_spd < mid_spd else None)
        tk = register(name, c)
        tk['recipe']['from_tier'] = src_tier

    # 2D. Seamless 2-stride banked arc loops at walk, run, and fast run (left & right)
    # 6.0s sweeps with 14-token horizon give the harvester 4-6 clean 2-stride candidates
    # while keeping curved lookahead at 1.0s so SOMA holds full cruise speed on both L & R arcs.
    for tier, spd, turn_deg in [('walk', WALK, 225), ('run', 3.3, 210), ('fast', FAST, 180)]:
        for tag, sgn in [('L', 1), ('R', -1)]:
            c = DanceCard(session, *hubs[tier]['L'], 'standing', role='arc', speed_tier=tier)
            c.drive(6.0, spd, turn=rad(sgn * turn_deg))
            raw_tk = c.take(contact_options=STAND_CONTACTS)
            arc_mot, delta, seam = harvest_arc_loop(raw_tk['motion'], rest, STAND_CONTACTS)
            n = len(arc_mot[0])
            takes[f'arc_{tier}_{tag}'] = dict(
                motion=arc_mot,
                loop=True,
                cycle_delta=delta,
                floorY=[0.0] * n,
                recipe=dict(stance='standing', role='arc', speed_tier=tier, support='any',
                            turn_deg=round(float(np.degrees(delta[2])), 1),
                            seam=seam, segments=c.recipe.segments),
                allow_airborne=True,
                path_options=dict(xz_sigma=4, heading_window=21),
                contact_options=dict(min_stance_frames=2, min_air_gap_frames=1, **STAND_CONTACTS),
            )

    # 2E. SHARP ATHLETIC PLANT-AND-PUSH 90 & 180 CUTS BY SPEED (Walk, Run, Fast!) ON BOTH L & R FEET!
    # 180 deg reversals: target placed back along the same straight line -> hard outward foot plant (~0.8s)!
    plant_180_specs = [
        # (tier, cruise_spd, out_spd, dz_fwd, dx_mag, gait, sides)
        ('walk', WALK, 1.5, -0.25, 0.20, 'walk', ('L', 'R')),
        ('run',  RUN,  2.8, -0.30, 0.25, 'run',  ('L', 'R')),
        ('fast', FAST, 3.0, -0.20, 0.30, 'run',  ('L', 'R')),
    ]
    for tier, cruise, out_spd, dz_fwd, dx_mag, gait, sides in plant_180_specs:
        for sgn, tag in [(1, 'L180'), (-1, 'R180')]:
            for side in sides:
                c = DanceCard(session, *hubs[tier][side], 'standing', role='cut', speed_tier=tier, support=side)
                c.drive(.5, cruise)
                if tier == 'fast':
                    # Brief upright braking gather before fast 180 plant so chest stays clean (<40 deg)
                    c.drive(.5, 2.8, cue=upright_cue('run'), max_tokens=8)
                # +sgn turns left (+180), nudge x slightly +dx_mag so SOMA pivots cleanly around outer foot
                c.plant_cut(rad(sgn * 180), out_spd, dz_fwd=dz_fwd, dx_side=sgn * dx_mag,
                            cue=upright_cue(gait), min_tokens=8, max_tokens=11)
                c.drive(1.4, cruise if tier != 'fast' else RUN)
                if tier == 'fast':
                    c.drive(1.2, FAST)
                tk = register(f'cut_{tier}_{tag}_{side}', c)
                tk['recipe']['turn_deg'] = sgn * 180

    # Sharp 90 deg plant cuts by speed (Walk, Run, Fast)
    plant_90_specs = [
        ('walk', WALK, 1.5, 0.40, 0.70, 'walk'),
        ('run',  RUN,  2.8, 0.55, 1.05, 'run'),
        ('fast', FAST, 3.0, 0.65, 1.15, 'run'),
    ]
    for tier, cruise, out_spd, dz_fwd, dx_mag, gait in plant_90_specs:
        for sgn, tag in [(1, 'L90'), (-1, 'R90')]:
            side = 'R' if sgn > 0 else 'L'  # outside plant foot pushes into the 90 cut
            c = DanceCard(session, *hubs[tier][side], 'standing', role='cut', speed_tier=tier, support=side)
            c.drive(.5, cruise)
            if tier == 'fast':
                c.drive(.5, 2.8, cue=upright_cue('run'), max_tokens=8)
            c.plant_cut(rad(sgn * 90), out_spd, dz_fwd=dz_fwd, dx_side=sgn * dx_mag,
                        cue=upright_cue(gait), min_tokens=7, max_tokens=10)
            c.drive(1.4, cruise if tier != 'fast' else RUN)
            if tier == 'fast':
                c.drive(1.2, FAST)
            tk = register(f'cut_{tier}_{tag}_{side}', c)
            tk['recipe']['turn_deg'] = sgn * 90

    # 2F. Slopes (flat entry -> sustained slope -> flat exit) at walk, jog, run!
    slope_specs = [
        ('walk', WALK, 'walk',  .20, 'up'),
        ('walk', WALK, 'walk', -.20, 'down'),
        ('jog',  1.95, 'walk',  .17, 'up'),
        ('jog',  1.95, 'walk', -.16, 'down'),
        ('run',  2.55, 'run',   .14, 'up'),
        ('run',  2.65, 'run',  -.13, 'down'),
    ]
    for tier, spd, gait, grade, tag in slope_specs:
        c = DanceCard(session, *hubs[tier]['L'], 'standing', role='slope', speed_tier=tier)
        c.drive(.7, spd, grade=grade * .5, cue=slope_cue(gait, grade * .5))
        c.drive(2.8, spd, grade=grade, cue=slope_cue(gait, grade))
        c.drive(.8, spd, grade=0., cue=upright_cue(gait))
        register(f'slope_{tier}_{tag}', c)

    # 2G. Short compound combos (zig-zag cuts + moving aim hemisphere flip!)
    c_zig = DanceCard(session, *hubs['run']['L'], 'standing', role='combo', speed_tier='run')
    c_zig.drive(.6, RUN)
    c_zig.drive(1.0, 2.2, turn=rad(85), max_tokens=9)
    c_zig.drive(.9, RUN)
    c_zig.drive(1.0, 2.2, turn=rad(-85), max_tokens=9)
    c_zig.drive(1.2, RUN)
    register('combo_zigzag_run', c_zig)

    c_hemi = DanceCard(session, *hubs['walk']['L'], 'standing', role='combo', speed_tier='walk')
    c_hemi.drive(1.6, 1.4, travel_yaw=rad(42), pos_scale=.9, max_tokens=10)
    c_hemi.drive(1.6, 1.4, travel_yaw=rad(-42), pos_scale=.9, max_tokens=10)
    c_hemi.drive(1.2, WALK)
    register('combo_strafe_switch', c_hemi)

    return takes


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
    print('SOMA v6 Hub-and-Spoke', session.provider, args.output, flush=True)
    idle, trace = settle(session)
    takes = build_matrix(session, idle, trace)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    save_card(args.output, session, takes, idle, manifest_path=tools / 'manifest.json')
