# Bungine animation

Games supply time in seconds and decide which actions to play. The runtime evaluates poses without a renderer, DOM, GPU or built-in clock.

For a standalone install, run `npm ci` and `npm pack ./runtime/animation` in the Bungine checkout. Install the resulting tarball in the game. To use the local package directory directly, first run `npx tsc -p runtime/animation` in Bungine. Games already bundling the pinned Git renderer can import the same source from `@bungine/renderer/animation`. Choose one import path per game.

## Sample and combine poses

```ts
import { createAnimator, createPose, createSkeleton, boneMask, layer } from '@bungine/animation'
import type { Clip } from '@bungine/animation'

const rig = createSkeleton([
  { name: 'root', parent: -1 },
  { name: 'spine', parent: 0, translation: [0, 1, 0] },
  { name: 'head', parent: 1, translation: [0, 0.5, 0] }
], ['blink'])

function character(walk: Clip, wave: Clip) {
  const animator = createAnimator(rig)
  const stride = animator.bind(walk)
  const upperBody = boneMask(rig, { spine: 1 })
  const output = createPose(rig)
  const action = createPose(rig)
  return (previous: number, now: number, waveTime: number, weight: number) => {
    stride.sample(now, output, { loop: true, inPlace: 'root' })
    animator.sample(wave, waveTime, action)
    layer(output, action, { mask: upperBody, weight }, output)
    return {
      pose: output,
      movement: stride.rootMotion('root', previous, now, true),
      markers: stride.eventsBetween(previous, now, true)
    }
  }
}
```

The output pose is reused on the next update. Copy it with `copyPose` to keep a snapshot. Share a skeleton and animator across characters using the same clips. Keep separate pose buffers per character. Treat rig data, rest poses and bound clips as immutable.

- Supply parent-first local transforms in metres, right-handed, Y up, +Z forward. Quaternions use XYZW. Angles are radians. Roots have parent −1.
- A clip has a name, positive duration, tracks and optional events. Each track names a joint or scalar curve and supplies increasing key times, flat values and optional `step` or `linear` interpolation. Translation and scale use three components per key, rotation four and curves one. Rotation uses shortest-arc spherical interpolation. Missing tracks use rest values.
- `blend(a, b, weight, out)` crossfades full poses. A mask inherits down each selected branch. Masked layers preserve scalar curves unless `curves: true`. Set `space: 'model'` on a non-additive layer to hold an aimed chest steady as the pelvis turns. Only rotations change space. For local additive layers pass `additiveFrom` with the reference pose. Translation uses differences, rotation uses relative quaternions and scale uses ratios.
- Pass continuous times across loops. Events exclude the starting instant and include the ending instant in either direction. Use one marker at a seam unless two are intended. Root motion returns translation and rotation relative to the starting root, including turns across loops. The game applies movement and resolves collisions. In-place sampling restores the selected root's rest translation and rotation.

## Rig operations and motion matching

`forwardKinematics(pose)` returns model-space transforms. `solveTwoBoneIK(pose, ['hip', 'knee', 'foot'], target, { pole })` and `lookAt(pose, 'head', target, { maxAngle: 0.6 })` edit the local pose in place. Both accept a separate `scratch` pose for reuse. Targets and poles use model space. Rig operations require positive uniform scale per joint.

Build `createRetargeter(source, target, { mapping: { pelvis: 'hips' }, rootScale: 1.1 })` once and call the result with a pose and optional output buffer. Names match by default. The mapping runs from source to target. Target bone lengths and scales stay fixed. Root displacement transfers between mapped roots. Choose a scale from character proportions. Matching curves transfer by name.

```ts
const database = createMotionDatabase(samples, { bones: ['hips', 'leftFoot', 'rightFoot'] })
const match = database.search({ pose, trajectory, velocity }, { trajectory: 2 })
animator.sample(match.clip, match.time, candidate)
blend(pose, candidate, transitionWeight, output)
```

Give samples and queries local poses from the same skeleton. The matcher composes parent transforms before comparing selected joint positions in model space. A knee bend now moves a tracked foot even if the foot's own transform stays fixed. Use positive uniform scale per joint. Keep world placement outside the pose and sample in place if root travel belongs in the trajectory.

Positions drive the pose comparison by default. Set `rotationWeight` when building the database to include model-space orientations. A value of 1 gives position and rotation equal weight after normalizing each group by its variance. The search weight `pose` scales both together. Supply trajectory and velocity arrays in the same frame, units and order for all samples and queries.

Search scans the database. Pick relevant joints and a search cadence that fits the game. The game controls continuation, transitions and foot placement.

## Stride and contact correction

Use `createGaitClock` from `@bungine/animation/transitions` when a repeating schedule drives movement. Each offset marks a foot strike in cycles. Stance is the fraction of a cycle spent in contact. This example pairs diagonal paws for a trot.

```ts
const trot = createGaitClock([
  { name: 'frontLeft', offset: 0, stance: .55 },
  { name: 'backRight', offset: 0, stance: .55 },
  { name: 'frontRight', offset: .5, stance: .55 },
  { name: 'backLeft', offset: .5, stance: .55 }
])
trot.advanceDistance(speed * dt, strideLength)
for (const paw of trot.limbs) updatePaw(paw.name, paw.contact, paw.progress)
```

Stride length is the positive distance between successive strikes of the same paw. Distance and cycle increments must be nonnegative. Use `advance(cycles)` instead for a turn in place or a time-driven cycle. Both methods accept a final callback `(name, kind, phase)` for strike and lift events. The clock counts whole and fractional cycles. Each limb’s progress restarts at zero on entering stance or swing. Read the reused limb states before advancing again.

Use `reset(phase)` to hand off silently to another schedule. The game chooses the handoff, footholds and how to finish a step on stopping. Treat scheduled contact as a request to the contact lock. For authored clips, use the clip’s own contact curves when available and keep one source of phase.

Call `supportContact(forwardKinematics(pose), probes, normal)` from `@bungine/animation/ik` with one or more `{ bone, offset }` probes. Offsets are bone-local. The result gives the model-space `point` with the smallest signed `distance` from the origin along the normalized model-space normal (default +Y). The first probe wins ties and supplies the zero-based `index`.

Use `warpStride(point, origin, { heading, yaw, maxYaw, scale, scaleRange })` from `@bungine/animation/warping` on a model-space limb target. It clamps the stride multiplier to `[min, max]` along the authored heading, preserves width and height, then turns the offset about the origin by the requested relative yaw up to `maxYaw`.

Create one `createContactLock(options)` from `@bungine/animation/contacts` per effector. Call `update(point, origin, yaw, signal, dt, lever)` with the animated world point, reach origin and effector heading. Blend toward `anchor` and add `swivelDelta` to the heading using the returned `weight`. Turn release uses `headingDelta` from the original plant.

Set `compliance: { maxCorrection, maxTwist }` and pass a pivot offset in the effector's yaw frame as `lever`. The anchor swivels about that pivot beyond `maxTwist`, then slides to stay within `maxCorrection` horizontal metres of the animated point. Use `[0, 0, 0]` to swivel in place. Omit the lever for a rigid update.

Use `createLimbSolver` for two segments. For other lengths, pass consecutive bones from root through tip to `createChainSolver(rig, bones)` from `@bungine/animation/ik`. Call `solve(pose, target, options)` with a model-space target. The solver starts from the supplied pose, rotates the chain in place and reports `iterations` and the remaining tip distance (`residual`) after weighting. The defaults are `iterations: 24`, `tolerance: .001`, `weight: 1` and `limits: true`. The solver can stop above tolerance, so check the residual before assuming contact. A model-space `pole` guides ambiguous bends.

Before solving two-bone IK, call `transportPole(root, mid, end, target, fallback)` from `@bungine/animation/ik` with the authored joint positions and corrected target in model space. Pass its result as `pole`. Choose a fallback pole point off the reach axis to guide nearly straight limbs.

## Offline motion matching

Use `@bungine/animation/matching` or the Git package's `@bungine/renderer/animation/matching` for a clip library. Build its feature table in Node 24+ from a Bungine checkout. This example uses three limbs. The names, contact curves and forecast times belong to the game.

```ts
import { buildMotionDatabase } from './pipeline/motion-database/src/index.ts'
import { writeFile } from 'node:fs/promises'

const pads = ['front', 'backLeft', 'backRight']
const bytes = buildMotionDatabase(rig, {
  root: 'motionRoot',
  positions: pads,
  velocities: pads,
  curves: ['frontPlant', 'leftPlant', 'rightPlant'],
  horizons: [0.2, 0.4, 0.6],
  facing: true
}, [{ clip: walk, loop: true }, { clip: run, loop: true }], 30)
await writeFile('stride.bmm', bytes)
```

Use a dedicated parentless travel root. The matcher restores its rest rotation and translation for joint comparisons. It samples displacement and facing from the original root across turns and loop boundaries. For in-place clips omit `root` and supply a `travel(time, horizon)` function per source. Return `{ position, facing }` in the starting actor frame, including travel across loop boundaries. For a turn, integrate the arc or sample the game's path. Never apply travel twice.

The builder samples an integer number of intervals per clip, rounding up to meet the requested rate. Loops store one cycle without a duplicate endpoint. One-shots omit frames without enough previous or future data. The binary file stores features and clip references. Ship the original clips separately. Each clip needs a unique name. Rebuild when the rig, schema, tracks or travel inputs change. Loading checks rig and clip revisions. The game owns versioning of external travel data.

```ts
import { loadMotionDatabase } from '@bungine/animation/matching'

const db = loadMotionDatabase(bytes, rig, [walk, run])
const match = db.search({
  pose, previous, dt,
  trajectory: [0.2, 0.4, 0.6].map(horizon => ({
    horizon, position: forecastDisplacement(horizon), facing: forecastForwardXZ(horizon)
  }))
}, {
  weights: { trajectory: 2, curves: 0.5 },
  continuation: playing && { clipId: playing.clip.name, time: playing.time },
  transitionCost: 0.15,
  eligible: (clip, time) => allowed(clip, time),
  diagnostics: true
})
```

Supply two distinct local poses before IK, with `dt` in seconds between samples. Velocity uses the backward difference of joint positions in model space. Provide predicted XYZ offsets in metres and XZ facing vectors relative to the current actor. All horizons must match the baked times. Omit history when there are no velocity features. Omit trajectory when there are no horizons.

The groups `positions`, `velocities`, `trajectory` and `facing` use separate variance normalization with a floor for nearly constant data. Curves use raw squared differences so rare contacts stay bounded for values in [0, 1]. Weights default to one. With diagnostics, `match.costs` shows the winning contribution from each group plus the transition penalty.

Advance the current clip clock before searching. The nearest baked row scores continuation while the returned time keeps its fractional phase. An eligible continuation wins ties. A switch pays the optional transition cost. When no row is eligible the result is `null`. Filters must be pure. Share the database across actors and keep their clocks, prediction and contact handling in the game.

Search is linear by default. Pass `{ indexed: true }` as the fourth load argument to build bounds for groups of 16 and 128 frames. These skip groups that cannot improve the score. Bounds add about 14% of the feature table size on large libraries. Measure with your own clips, especially when consecutive poses differ widely.

## Inertialization

Create one `createInertializer(rig, { duration: 0.2 })` per actor from the main animation package. Feed ordinary playback through `update` so it can measure the displayed velocity. At a switch, start the new clip at the winning sample and carry the outgoing pose and velocity into it.

```ts
if (match && !match.continued) {
  const first = animator.sample(match.clip, match.time, target, { inPlace: 'motionRoot' })
  smoother.transition(first)
  smoother.update(first, 0, displayed)
} else {
  smoother.update(currentTarget, dt, displayed)
}
```

Advance the incoming clip normally on subsequent frames. The correction fades to zero over the duration, even when another cut interrupts it. Use positive uniform joint scales. Curves are smoothed too and may overshoot, so use unsmoothed values for hard contact rules. Apply procedural corrections after smoothing. `reset()` forgets history after a teleport. Omitted output buffers are reused.

## Joint limits and grips

Declare each bone as `free`, `fixed`, `hinge` or `swingTwist` via `bone.limit` or a name-keyed third argument to `createSkeleton` or `bindThreeSkeleton`. Axes are local at rest and angles use radians. Check `validateRig(rig)` for omissions. Missing limits leave the joint free.

Use `createInteraction(rig, [shoulder, elbow, hand])` once per arm. Each tick call `arm.solve(pose, prop, socket, {pole, limits:true})`. The prop and elbow pole use actor space. The grip uses prop space. Check `residual` in metres when limits prevent a reach.

Inspect the composite pose with `inspectJointLimits` before calling `applyJointLimits(pose)`. Use `{soft:true}` only once on a fresh pose. For clip or playback checks use `analyzeClip(rig, clip, options)` or `createPoseMonitor(rig, emit, options).sample(pose, dt, world)`. Keep one monitor per actor.

For offline motion analysis, iterate `analyzeClipMotion(rig, clip, {root, bones, fps:60})` or call `createMotionAnalysis(rig, {root, bones}).sample(pose, dt, world)` on one analyzer per actor. Call `stage(name, pose)` before each intermediate pose is overwritten and `reset()` across discontinuities. Compare local joint acceleration and world root acceleration across stages. Optional grouped contact probes infer support on stationary terrain. Supply placement for in-place clips and set `expectSupport` only when the action requires it.

## Interchange

Install Three.js to use `@bungine/animation/three`. Bind a Three.js skeleton in its rest pose with `bindThreeSkeleton(skeleton, meshes)`. Use the returned skeleton for sampling and call the binding's `apply(pose)` before updating world matrices and skin palettes. Pass meshes for morph weights. Include unique names for joints, intervening nodes and animated meshes.

Use `importThreeClip(clip, meshes)` for absolute Three.js clips, including compatible clips from a glTF loader. Export with `exportThreeClip(clip)`. The adapter handles position, quaternion, scale and indexed morph weights. Bake cubic tracks to linear keys first. Keep events and non-morph curves separately on export. Convert authoring axes and units in the asset pipeline. Native Blender and Unreal project files require export through an interchange format.

Use `createMotionWarp(start, end, sourceEnd, target)` from `@bungine/animation/warping` on world-space samples `{x,y,z,yaw}` (metres, yaw in radians). Pass original samples and their time to the returned function as `warp(time, sample)`. It preserves travel after the window in the new heading.

For fixed-rate clips or replays, import `createCoordinationAnalysis` from `/diagnostics`. Call `const check = createCoordinationAnalysis(rig, rules, dt)`, track `check.bones`, and collect results from `check.add(frame, sample.stages, cut)` and the final `check.flush()`. A rule such as `{name:"Reach", driver:"Arm", axis:[1,0,0], response:["Shoulder"], minimum:0.7, ratio:0.06}` checks local swing in radians. Omit `axis` for full rotation or set `world:true` to include parent motion. Response joints form a parent-to-child chain. Evidence pairs show driver and response excursions for review.
