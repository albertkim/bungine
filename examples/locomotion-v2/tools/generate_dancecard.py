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
sys.path.insert(0, str(tools.parents[1] / 'locomotion' / 'tools'))
from generate import forecast, stand
from dancecard import DanceCard, branch_context, find_phase, save_card
from sequence import Recipe, cut
from soma import SomaSession

rad = np.radians
WALK, JOG, RUN, FAST = 1.5, 2.3, 3.2, 4.5
CROUCH_HEIGHT = .66
CROUCH_WALK, CROUCH_JOG = 1.15, 1.75
STAND_CONTACTS = dict(enter_height=.085, hold_height=.105, enter_speed=.72, hold_speed=.81, hold_confidence=.16)
CROUCH_CONTACTS = dict(enter_speed=.55, hold_speed=.70, enter_height=.065, hold_height=.085)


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
            lean, gaze = (6, -3) if grade > 0 else (-2, 8)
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
    # Idle + stationary turns (+/-90, +/-180)
    c_idle = DanceCard(session, idle, trace.copy(), 'standing', role='idle', speed_tier='idle')
    c_idle.drive(2.2, 0., cue=idle_cue)
    for ang in (90, -90, 180, -180):
        c_idle.drive(1.2, 0., turn=rad(ang), cue=idle_cue, max_tokens=8)
        c_idle.drive(.8, 0., cue=idle_cue)
    register('hub_idle', c_idle)
    idle_ctx = (cut(idle, 12, 16), dict(hub='hub_idle', first=12))

    # Build clean progressive straight hubs: walk -> jog -> run -> fast
    def make_steady_hub(name, speed, tier, prev_ctx=None, ramp_steps=()):
        ctx, tr = prev_ctx if prev_ctx else idle_ctx
        card = DanceCard(session, ctx, tr, 'standing', role='move', speed_tier=tier)
        for dur, spd, use_cue in ramp_steps:
            card.drive(dur, spd, cue=upright_cue('walk') if use_cue == 'walk' else upright_cue('run') if use_cue == 'run' else None)
        card.drive(5.0, speed)
        tk = register(name, card)
        mot = tk['motion']
        # Extract clean L-plant and R-plant 4-frame launch windows in the steady second half
        steady_start = max(30, len(mot[0]) - 135)
        l_idx = find_phase(mot, rest, 0, start=steady_start, end_pad=20)
        r_idx = find_phase(mot, rest, 1, start=steady_start, end_pad=20)
        hubs[tier] = dict(motion=mot, L=branch_context(mot, rest, l_idx, source_name=name),
                          R=branch_context(mot, rest, r_idx, source_name=name))

    make_steady_hub('hub_walk', WALK, 'walk', ramp_steps=[(1.0, 1.0, 'walk')])
    make_steady_hub('hub_jog', JOG, 'jog', prev_ctx=hubs['walk']['L'], ramp_steps=[(.9, 1.9, None)])
    make_steady_hub('hub_run', RUN, 'run', prev_ctx=hubs['jog']['L'], ramp_steps=[(.9, 2.8, None)])
    make_steady_hub('hub_fast', FAST, 'fast', prev_ctx=hubs['run']['L'], ramp_steps=[(1.0, 3.9, None)])

    # Forward aim diagonals (+/-42 deg)
    c_aimf = DanceCard(session, idle, trace.copy(), 'standing', role='move', speed_tier='walk')
    c_aimf.drive(.8, 0., cue=idle_cue)
    for spd in (1.35, 2.05):
        for ang in (42, -42):
            c_aimf.drive(3.0, spd, travel_yaw=rad(ang), pos_scale=.9, max_tokens=10)
            c_aimf.drive(.8, 0., cue=idle_cue)
    register('hub_aim_fwd', c_aimf)

    # Backpedal hub (180, +/-140 deg at walk & jog)
    c_back = DanceCard(session, idle, trace.copy(), 'backpedal', role='move', speed_tier='walk')
    c_back.drive(1.0, 0., cue=idle_cue)
    for spd in (1.2, 1.8):
        for ang in (180, 140, -140):
            c_back.drive(3.4, spd, travel_yaw=rad(ang), pos_scale=.9, max_tokens=10)
            c_back.drive(.9, 0., cue=idle_cue)
    register('hub_backpedal', c_back)

    # Crouch hub + stand <-> crouch transitions (idle, walk, jog)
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

    # Curved crouch 8-way + turns hub
    c_cr = DanceCard(session, *crouch_idle_ctx, 'crouch', role='move', speed_tier='walk')
    c_cr.drive(1.8, 0., cue=low_cue, pos_scale=.8)
    for spd in (CROUCH_WALK, CROUCH_JOG):
        for ang in range(0, 360, 45):
            c_cr.drive(2.2, spd, travel_yaw=rad(ang), cue=low_cue, pos_scale=.8, max_tokens=10)
        c_cr.drive(.9, 0., cue=low_cue, pos_scale=.8)
    for sgn in (1, -1):
        c_cr.drive(2.0, 1.4, turn=sgn * rad(120), cue=low_cue, pos_scale=.8)
        c_cr.drive(.9, 0., cue=low_cue, pos_scale=.8)
    register('hub_crouch', c_cr, CROUCH_CONTACTS)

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
            register(f'start_{tier}_{tag}', c)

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
        c = DanceCard(session, *hubs[src_tier]['L'], 'standing', role='move', speed_tier=tgt_tier)
        c.drive(.7, mid_spd, cue=upright_cue(gait) if gait else None)
        c.drive(1.8, end_spd, cue=upright_cue(gait) if gait and end_spd < mid_spd else None)
        register(name, c)

    # 2D. Smooth banked arcs at walk, run, and fast run (left & right)
    for tier, spd in [('walk', WALK), ('run', RUN), ('fast', 4.2)]:
        for tag, ang in [('L', 100), ('R', -100)]:
            c = DanceCard(session, *hubs[tier]['L'], 'standing', role='move', speed_tier=tier)
            c.drive(1.8, spd, turn=rad(ang))
            c.drive(1.2, spd)
            register(f'arc_{tier}_{tag}', c)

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
                # +sgn turns left (+180), nudge x slightly +dx_mag so SOMA pivots cleanly around outer foot
                c.plant_cut(rad(sgn * 180), out_spd, dz_fwd=dz_fwd, dx_side=sgn * dx_mag,
                            cue=upright_cue(gait), min_tokens=8, max_tokens=11)
                c.drive(1.4, cruise if tier != 'fast' else RUN)
                if tier == 'fast':
                    c.drive(1.2, FAST)
                register(f'cut_{tier}_{tag}_{side}', c)

    # Sharp 90 deg plant cuts by speed (Walk, Run, Fast)
    plant_90_specs = [
        ('walk', WALK, 1.5, 0.40, 0.70, 'walk'),
        ('run',  RUN,  2.8, 0.55, 1.05, 'run'),
        ('fast', FAST, 3.2, 0.75, 1.20, 'run'),
    ]
    for tier, cruise, out_spd, dz_fwd, dx_mag, gait in plant_90_specs:
        for sgn, tag in [(1, 'L90'), (-1, 'R90')]:
            side = 'R' if sgn > 0 else 'L'  # outside plant foot pushes into the 90 cut
            c = DanceCard(session, *hubs[tier][side], 'standing', role='cut', speed_tier=tier, support=side)
            c.drive(.5, cruise)
            c.plant_cut(rad(sgn * 90), out_spd, dz_fwd=dz_fwd, dx_side=sgn * dx_mag,
                        cue=upright_cue(gait), min_tokens=7, max_tokens=10)
            c.drive(1.4, cruise if tier != 'fast' else RUN)
            if tier == 'fast':
                c.drive(1.2, FAST)
            register(f'cut_{tier}_{tag}_{side}', c)

    # 2F. Slopes (flat entry -> sustained slope -> flat exit) at walk, jog, run!
    slope_specs = [
        ('walk', WALK, 'walk',  .20, 'up'),
        ('walk', WALK, 'walk', -.20, 'down'),
        ('jog',  1.95, 'walk',  .17, 'up'),
        ('jog',  1.95, 'walk', -.16, 'down'),
        ('run',  2.85, 'run',   .15, 'up'),
        ('run',  2.85, 'run',  -.13, 'down'),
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
