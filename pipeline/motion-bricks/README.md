# MotionBricks

Generate one performance offline and cook it for each rig and shoe. Bungine handles SOMA bind axes and the DirectML 5D MatMul workaround. Heel and toe probes replace fixed contact windows. Rigid transforms preserve turns and lateral travel across loops. Local rotation blending avoids the distortion of interpolating 3×3 matrices.

## Set up SOMA v6

Use Python 3.11+ with NumPy, SciPy, ONNX and ONNX Runtime. The session prefers CUDA, then DirectML, then CPU. Only DirectML needs the in-memory graph patch. Keep weights outside the repository. Save the [mixed FP16 graph](https://media.githubusercontent.com/media/NVlabs/motionbricks/54fc563aeaaf819a753d72cc9fdc6713989cdd43/motionbricks/assets/onnx/soma/mmm_v6_soma_fp16.onnx) as `soma.onnx` beside [joints.npy](https://huggingface.co/nvidia/MotionBricks/resolve/main/soma/soma-v6-nova-4n8g-ea43dd8-fp32-v1/mmm-v6-soma-pose-nova-4n8g-ea43dd8-fp32-v1/version_0/skeleton/joints.npy). The session verifies both SHA-256 hashes.

See [NVIDIA MotionBricks](https://github.com/NVlabs/motionbricks), the [SOMA model card](https://github.com/NVlabs/motionbricks/blob/main/docs/soma_model.md), [runtime API](https://github.com/NVlabs/motionbricks/blob/main/docs/runtime_api.md) and [Hugging Face checkpoint](https://huggingface.co/nvidia/MotionBricks/tree/main/soma). The [NVIDIA Open Model Agreement](https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-open-model-agreement/) covers the weights. Never ship the evaluation-only sample BVH clips.

## Generate a source file

Run from the repository root with `pipeline/motion-bricks` on `PYTHONPATH` and `SOMA_ASSETS` set to the asset directory. Positions use metres, Y up and +Z forward. Positive yaw turns towards +X.

```python
import os
from soma import SomaSession, goal
from sequence import Recipe, cut, save_source

session = SomaSession(os.environ["SOMA_ASSETS"])
still = dict(speed=0, y=1.015)
rest = Recipe(session)
settle = rest.predict(goal(**still), still, context=dict(goal=still), body=False, min_tokens=16)
idle = cut(settle, 16, 42)
move = Recipe(session)
walk = move.predict(idle, dict(z=1.8), context=dict(take="idle", first=22), body=False, min_tokens=14)
takes = {
    "idle": dict(motion=idle, recipe=dict(segments=rest.segments, cut=[16, 42]), path_options=dict(stationary=True)),
    "walk": dict(motion=walk, recipe=dict(segments=move.segments), first=6, last=len(walk[0]) - 7),
}
save_source("motion.json.gz", takes, session.rest, idle, provider=session.provider)
```

`predict` uses four context frames and `count=1..4` target frames at 30 Hz. One pose sets a destination. Two add velocity. Three or four add momentum. The masks use zero-based slots.

- `has_global_root_values` enables XYZ and heading cosine and sine for all supplied frames.
- `has_local_root_values` enables yaw rate, XZ velocity and height except at slots 3 and `count + 3`, which have no next frame in their group.
- `has_local_poses` enables body positions and rotations. With `body=False`, only context poses are enabled. Target placement, heading and velocity steer the model without forcing a target posture.

Set `min_tokens` and `max_tokens` within 6 to 16. Each token gives four frames. Trimming three frames at each end leaves 18 to 58 frames without endpoint correction. Harvest the interior of long spans or chain them early with `Recipe.predict(..., at=frame, overlap=7)`. The result holds root XYZ, world rotation matrices, left heel, left toe, right heel and right toe confidences (`362:366`) and world joint velocities (`272:362`).

Pass an explicit idle take for stance calibration. The exporter stores all 30 joints by default. For a loop, pass the two results of `cycle_se2` as `motion` and `cycle_delta` with `loop=True`. Export tiles neighbouring laps for filters and foot placement. Non-loop `first` and `last` are inclusive. For sharp turns try `path_options=dict(xz_sigma=2, heading_window=9)`. For sprints use `allow_airborne=True` and `contact_options=dict(min_stance_frames=2, min_air_gap_frames=1)`.

## Generate a continuous dance card

Run `python examples/locomotion-v2/tools/generate_dancecard.py <SOMA_ASSETS>` with DirectML, then `node examples/locomotion-v2/tools/cook.ts`. The first command saves the traced 30-joint source and reports coverage. The second cooks and checks both shoe profiles.

Start a `DanceCard(session, motion, context, stance)` from four or more generated poses. Chain `drive(seconds, speed, turn=..., travel_yaw=..., grade=...)` calls, then pass each `take()` to `save_card`. Angles are radians. Turn is relative, travel yaw is absolute and defaults to facing. Supply `aim_yaw` to keep the search frame fixed while the hips turn. A `cue(target, frame)` edits four target poses in place and returns their provenance. Use short cues on grades and for low postures.

`predict(floor_y=...)` rebases context and target heights together and returns world positions. `extract_contacts(floor_y=...)` accepts one height per frame. The card stores these heights in `floorY`. Keep terrain on the motion root and bounce on the pelvis. With `elevation: true`, queries still supply XYZ. The trajectory weight applies to XZ and the elevation weight applies to the squared error in vertical displacement.

## Trace a take

Version 3 records the model, asset SHA-256 hashes, precision, active ONNX provider, frame rate, joint names, rest pose, standing height and stance.

- `recipe.segments` records each prediction in order, including its context, goal or pose anchor, body mask, target count and allowed and chosen token counts. Frame and segment indices start at zero. `at` ends the four-frame context and starts the overlap. Record loop boundaries and seam width in `recipe.cycle_se2`.
- `rawContacts` stores left heel, left toe, right heel and right toe confidence to three decimals on the same frames as the two cleaned `contacts` curves. The take includes crossfades and loop padding. Each segment retains its original predictions before blending.
- `cleanup` records effective `contact_options` and `path_options`, including defaults. The optional `adjust_path(name, take, takes)` callback edits the path in place and returns the ordered `post` adjustments. The example also records shoe-specific free-foot offsets here.

## Cook and inspect a rig

Run this ES module from the repository root on Node 24+. Replace the example rig and mapping with your own. Footwear probes use ankle coordinates. The audit measures each probe relative to its moving bone.

```js
import {readFileSync} from 'node:fs'
import {gunzipSync} from 'node:zlib'
import {createHash} from 'node:crypto'
import {createRig} from './examples/locomotion/rig.ts'
import {retargetSoma, somaGround, clipFromPoses, auditClips, formatClipAudit, assertClipAudit} from './pipeline/animation-clips/src/index.ts'
import {cookMotionPack} from './pipeline/motion-database/src/index.ts'

const bytes = readFileSync('motion.json.gz')
const source = JSON.parse(gunzipSync(bytes))
const sourceSha256 = createHash('sha256').update(bytes).digest('hex')
const {skeleton, heel, ball, toe} = createRig('male')
const limb = side => Object.fromEntries(
  ['Clavicle','Shoulder','Elbow','Wrist','Hip','Knee','Ankle','Toe'].map(n => [n.toLowerCase(), side + n]))
const bones = {
  root:'root', pelvis:'pelvis', spine:'spine', chest:'chest', neck:'neck', head:'head',
  left:limb('left'), right:limb('right')
}
const contactCurves = ['leftPlant', 'rightPlant']
const footwear = {heel, ball, toe, rollScale:1, maxDorsiflexion:.43}
const spec = {skeleton, bones, contactCurves, footwear, clavicleDrop:.105}
const ground = somaGround(spec)
const entries = Object.entries(source.takes).map(([name, take]) => {
  const poses = retargetSoma(source, take, spec)
  return {clip:clipFromPoses(skeleton, name, poses, source.fps, {ground}), loop:take.loop}
})
const schema = {root:bones.root, positions:['pelvis','leftAnkle','rightAnkle'], curves:contactCurves}
const provenance = {sourceSha256, model:source.model, profile:'trainers'}
const {pack, database, clips, size} = cookMotionPack(skeleton, entries, schema, {provenance, quantizeRotations:new Set()})
const reports = auditClips({skeleton, root:bones.root, contacts:ground.feet, fps:source.fps},
  clips.map(clip => ({clip, loop:source.takes[clip.name].loop})))
console.log(pack.length, database.length, size)
console.log(formatClipAudit(reports))
assertClipAudit(reports, {penetrationMm:1, driftMm:5})
```

`retargetSoma` tracks heading across the shoe, anticipates ankle limits, holds small yaw changes still and pivots larger turns on the ball. It checks the sole again after joint projection. Passing `ground` to `clipFromPoses` preserves every native pose and contact value and adds keys on corrected intervals at eight times the source rate. Verify the decoded pack at the playback rates you use. These checks cover sampled instants.

For elevated takes, set `retargetSoma`'s `ground` to `'preserve'` or a height function `(x, z, frame) => y`. Omit the flat subkey constraint in `clipFromPoses` and pass `floor: (x, z) => y` to `auditClips`.

`cookMotionPack` preserves root rotation precision, writes optional `provenance` to every clip's metadata and indexes only entries selected by `searchable` (default all). Non-looping searchable clips need at least `max(horizons)` seconds of tail motion for [runtime playback](../../examples/locomotion/controller.ts). Save `pack` and `database` together. The locomotion example hashes the compressed source and audits both rigs at 30, 60, 120 and 240 Hz with `npm run cook:motion`.
