# Bungine

A browser game engine with a WebGPU renderer and a separate headless animation runtime. Games own cameras, controls, content, gameplay, editors and animation decisions. Bungine owns GPU resources, lighting, shadows, motion-vector temporal anti-aliasing and post-processing. The optional Render Lab and example scenes use the same public API as games.

The [MIT licence](LICENSE) covers Bungine code and documentation. It excludes the sample assets in `public/`. See the scene manifests for scan licences.

## Public modules

| Import | Use for |
| --- | --- |
| `@bungine/renderer` | WebGPU rendering, materials, lighting, shadows and post-processing |
| `@bungine/renderer/data` | Shader-free asset loading, geometry, terrain and lighting tools |
| `@bungine/renderer/baker` | Offline lightmaps, directional probes and placement occlusion |
| `@bungine/renderer/programmable` | Custom world shaders and render passes |
| `@bungine/renderer/animation` | Skeletons, clips, blending, inertialization, retargeting, basic IK and in-memory motion matching |
| `@bungine/renderer/animation/matching` | Loading and searching motion databases built offline |
| `@bungine/renderer/animation/contacts` | Rigid or compliant contacts with bounded slide and swivel |
| `@bungine/renderer/animation/ik` | Two-bone and variable-length chain IK, support probes, terrain adaptation and pivots |
| `@bungine/renderer/animation/transitions` | Multi-limb gait timing, contact phase selection and synchronized crossfades |
| `@bungine/renderer/animation/clips` | Decoding rig-specific clip packs |
| `@bungine/renderer/animation/limits` | Inspecting and enforcing joint rotation limits |
| `@bungine/renderer/animation/warping` | Root motion targets, stride length and direction |
| `@bungine/renderer/animation/interactions` | Tracking moving grips and measuring reach |
| `@bungine/renderer/animation/diagnostics` | Analyzing clips, pose stages, joint limits, coordination, acceleration and contacts |
| `@bungine/renderer/animation/three` | Three.js skeleton binding and clip import and export |

The renderer does not load animation. For standalone animation, pack `runtime/animation` and replace `@bungine/renderer/animation` with `@bungine/animation` in any import above.

On Node 24+, run `node pipeline/animation-clips/src/cli.ts input.glb output.bin` for a clip pack and JSON diagnostics. Direct glTF imports include every node. For a different runtime rig, use a TypeScript recipe exporting a default `{skeleton, entries, pack?, diagnostics?}` and retarget with `cookClip`. Decode with `loadClipPack(bytes, rig)` before building search tables in `pipeline/motion-database`.

## Run the lab

Use Node 22.12+ and a desktop browser with WebGPU enabled. Run `npm ci` and `npm run dev`. The lab opens at `/examples/` with Lighting Lab, Grasslands and Forest ready to use.

Run `npm run build` then `npm run preview` to preview the scenes and Locomotion Lab in production mode. The build includes the Grasslands and Forest assets from `public/nature/`. The scene manifests identify the [Poly Haven CC0](https://polyhaven.com/license) scans. The renderer package excludes the labs and sample assets.

Open **Locomotion Lab** at `/examples/locomotion/` and choose **Athletic** (1) or **Runway** (2). Switch characters during movement, while paused or in the demo without resetting the course. The male athlete wears trainers and the female runway model wears heels. Each has a separate body mesh, motion pack and search database on the same skeleton. Their idle and walk cycles are authored separately. The runway set adapts the athlete’s runs, directional steps, starts, stops and jumps. Both use the same traversal and interaction logic. Press **Demo** to run the course. On touchscreens, tap the current pace to cycle through walk, jog and sprint. Drag to orbit. Press **I** to inspect the rig, search cost, contact errors and cuts. Vaults warp the approach velocity to the landing point. Use WASD to walk, Alt to jog, Shift to sprint, Q to face the camera heading while moving, C to crouch, Space to jump, vault the rail or clamber up either side of the platform, and E to lift or place the case. At the stands left of spawn, E takes or returns a rifle, pistol, sabre or longsword. Hold right mouse or T to aim or guard. Return the weapon to its stand before jumping or lifting the case. With a firearm or empty hands, press F by the striped wall to enter or leave cover. Face the wall to move along it with A/D and hold aim to rise. P pauses and R resets.

The example owns the motor, controls, camera, rig and contact adjustments. It predicts movement at 0.2, 0.4 and 0.6 seconds and queries the public motion database at 15 Hz. The 60 Hz simulation blends the winning gait into the current pose. Cyclic strides share a left foot strike at phase zero. Starts and stops use separate takes. Jumps select standing, walking, jogging or sprinting motion at takeoff, mirror the lead foot for travel and return to the gait on landing. The hurdle and case use procedural reach targets.

On Node 24+, `npm run analyze:locomotion` writes ranked incidents, interactive curves and five-frame pose strips with skeleton overlays and PNG export under `.artifacts/locomotion/`. Append `-- --style heels --scenario walk` to inspect starts, steady steps and stops. The style options are `athletic` (default) and `heels` (Runway). Use `-- --stress` for turns, taps, stairs, pickups and cover or `-- --scenario stairs-up --trace` for a full stage trace. Balance estimates centre of mass, velocity and support margins using assumed body and prop weights. Coordination flags large turns or swings with little movement in related joints and compares playback stages. Use `--chains rules.json` to replace the runner defaults with an array of coordination rules. The CLI uses degrees for `minimum`, the diagnostics API uses radians. Floor depth includes stair edges.

The example includes its cleaned animation data. The cooker builds idle and walking loops from continuous movement curves and bakes a matching search database for each style. MotionBricks supplied jogging, sprinting, starts, stops and four jump takes. Kimodo supplied lateral and backward travel and source poses for MotionBricks. To add a runner gait, declare one in-place GLB or glTF cycle and its [left, forward] velocity in metres per second in `examples/locomotion/gaits.ts`. Run `npm run cook:locomotion` on Node 24+, then `npm run analyze:locomotion -- --gait "Diagonal jog"` with your clip name. Only regenerating the base captures needs the original SOMA30 directory.

Use `bake(snapshot)` and `encodeBakedLighting` from `@bungine/renderer/baker` offline. Set `options.sourceRevision` to identify authored inputs. A contributor can use a coarser mesh LOD when it receives probes instead of a UV chart. The renderer applies material and mesh occlusion at half strength to probe irradiance only. An occlusion-only snapshot can include a directional R8 probe grid for meshes without UV2. Keep light volumes inside the grid with room for falloff.

Decode the BGL with `decodeBakedLighting` from `@bungine/renderer/data`. The standard renderer accepts `bakedLighting`. Programmable worlds use `bakedShader` and `createBakedGpu`, passing the returned entries and coordinates to `lighting.bindSurfaces`. An undefined bake supplies neutral bindings. Use the same unique part IDs for baking, scene validation and packing. Release replaced maps with `dispose()`.

In Lighting Lab, compare **Placement AO** with the baseline to see contact shading around fixed objects under identical live lighting. The included atlas uses one byte per texel. Regenerate it with `npm run bake:ao` on Node 24+.

Lighting Lab opens with **Baked lighting** for the wall strips and diffuse probes. The sun and overhead spotlight stay live. **Baseline** keeps the strips live without strip shadows. Rebuild the sample with Node 24+ and `npm run bake:lighting`. Switching scenes resets the comparison. Grasslands and Forest start on **Baseline** with their authored occlusion. Locomotion Lab adapts resolution during playback when GPU timing is available.

Choose a scene, camera preset, motion mode and comparison variant. Run benchmark warms up for 3 seconds and measures the next 10 seconds. Keep the tab visible. Export JSON saves raw frame intervals, GPU timestamp samples, camera, render settings, memory breakdown, draw statistics and browser details.

The lab fixes the render buffer at 1920 × 1080 and scales the preview to fit. FPS measures browser frame delivery. GPU timestamps measure the render workload separately when supported. `renderer.memory` tracks allocated GPU bytes across material maps, geometry buffers, render targets, shadow maps and lighting structures.

## Use the renderer

With Git access to the repository, pin the dependency to a reviewed commit with `npm install "github:albertkim/bungine#<commit>"`. The package ships TypeScript and WGSL source. Use Vite or a bundler that supports WGSL imports with `?raw`. For strict TypeScript projects install `@types/three` and `@webgpu/types` as dev dependencies. Include `vite/client` and `@webgpu/types` in the compiler types and use bundler module resolution. Serve over HTTPS or localhost. Give the canvas a CSS size.

```ts
import {createRenderer, type Draw} from '@bungine/renderer'

const canvas = document.querySelector('canvas')!
const renderer = await createRenderer({canvas, validatePlacements: true})
const objects: Draw[] = [
  {id: 'cube', p: [0, 0, 0], s: [1, 1, 1], color: '#bc7850',
   mobility: 'static', deformation: 'rigid', castShadow: true}
]
const scene = {geometry: objects}
renderer.draw({
  camera: {p: [0, 0, 4], yaw: 0, pitch: 0, fov: Math.PI / 3},
  objects,
  scene
})
```

Positions and sizes use metres. Camera angles use radians and FOV is vertical. Keep static `scene.geometry` arrays stable between frames and replace them after edits. Submit moving draws in `moving` for dynamic shadow updates and include visible ones in `objects`. Call `renderer.dispose()` when the view closes.

### Shadow placement

Set `mobility`, `deformation` and `castShadow` on a mesh or its draw. A draw can override mobility and casting. Use `validatePlacements: true` to require all three fields after inheritance. Otherwise the scene lists supply mobility, mesh data determines deformation and casting defaults to true.

Put `static` placements in `geometry` or `scenery`. Include `movable` props and `dynamic` actors in `moving`, even off camera. Replace the static array after edits. Development builds check for in-place changes. Deformation must match the mesh. Use `skeletal` for a skin, `procedural` for revised vertex data, `wind` for bending vegetation and `rigid` for boxes or fixed vertices. A rooted tree can be static and sway.

Use `mobility: 'stationary'` on fixed local lights whose brightness can change. Bungine can reuse static depth when a caster moves. Use `static` for unchanging lights and `movable` for travelling lights. Moving and transient lights can also reuse fixed depth once their position and range settle. Emissive surfaces cast shadows according to `castShadow`, independently of their glow. For a flickering source, set `reflectionIntensity` to its steady brightness so reflections stay stable while direct light varies. Inspect `renderer.stats.localShadowRebuilds`, `localShadowRestores`, `sunShadowTriangles` and `renderer.memory.shadows` to check work and storage.

### Temporary lights

Spotlights light surfaces by default. Set `scattering` from 0 to 1 for visible beams. Bungine renders them at half width and height, then filters against scene depth. `graphics.volumetrics: false` disables beams.

Pass muzzle flashes and moving spotlights in `Frame.transientLights`. Omit the list to clear them. Persistent emitters take priority, then active temporary emitters fill the remaining slots in array order up to 256 total. Temporary lights default to no shadows. Enable `shadow: true` for a light that needs its own depth map. They contribute to direct lighting and visible beams without entering reflection captures or invalidating probes.

### Package entry points

Use `@bungine/renderer/data` for CPU asset readers, geometry, terrain and lighting utilities in Node, Bun and browser tools. The npm Git install runs `prepare` to bundle this shader-free ESM module. Run `npm run prepare` after editing the data sources locally. The normal build also regenerates it.

Use `createRenderer` for the standard PBR renderer and its material hooks. Set a material's `response.model` to `skin`, `eye` or `hair` for diffuse wrap, area-light catchlights or strand highlights. Hair uses the normal map's XY channels for strand direction. For applications supplying a complete world shader, `@bungine/renderer/programmable` exposes the same WebGPU host through `createWorldRenderer(options, setup)`. Pin the exact package commit. In Vite, exclude the imported renderer entry point from dependency optimization to preserve raw WGSL imports.

The setup callback receives the device and compiled pipelines. It supplies instance packing, material resources and per-frame draw lists. Call `lighting.bindSurfaces` when instance storage, material maps or shadow atlases change. Pass its groups to `renderer.draw` and its resources to `lighting.capture`. The host owns target resizing, deformation, shadow caching, lighting, capture, post-processing and queue submission. Call `lighting.dispose()` and release application resources before `renderer.dispose()`. Failed setup releases the device.

Build the fixed shadow and reflection plans with `shadowBatches(...).scene` when placements or detail settings change. Pass a stable fixed caster plan to `locals.update` and submit sun and local shadows with `renderer.renderShadows`. The optional `afterSun` pass receives moving casters and returns its draw count. Use `snapshotCaster` and `sameCaster` to track transforms, masks and revisions for custom passes. Track IDs and LOD separately. The common shader supplies local light bindings, `localEmission(light)` for direct and reflected light, and `localClip(worldPosition)` for casters. Sample spotlight shadows only inside the cone, with a receiver offset of at most 4 mm. Faces outside that bound are skipped. The programmable host validates placements.

The shader contract follows `runtime/renderer/src/world.wgsl` and the stock bindings in `gpu.ts`. Keep the Frame prefix through coverage and grade at the same float offsets, including the camera at 0, shadow projection at 20, sun basis at 24, jitter at 40, coverage at 72 and time at 79. Bind the frame at group 0 binding 0 and packed instances at binding 1. Supply the stock geometry, mesh, depth, sky, local shadow and occlusion inputs, including the standardMesh override. Provide `mappingParams(obj)` for texture mapping, detail, normal gain and repeat. The host adds shared lighting, screen occlusion, material decoding, irradiance, terrain, water and presentation. With `customPresentation`, supply `presentationScene` for scene composition, `presentationDebug` for diagnostic output and `presentationLens` for lens effects. Exposure, temporal resolve, bloom and tone mapping stay shared. With `motionVectors`, output previous UV minus current UV (both unjittered) at location 1 and pass `velocityView` to `makePost.prepare`. The host supplies `projectUnjittered`, `screenVelocity`, `applyWind` and `temporalResolve` from `temporal.wgsl`. Reserve binding 33 for the velocity texture in `accumulate`. Write negative history depth for pixels that must bypass accumulation. Use `diffuseVisibility(cavity, assetVisibility(vertexOcclusion), placementVisibility)` on ambient diffuse to avoid counting self-occlusion twice. With `foreground`, keep world depth in the lower half of reverse Z even on frames with no held geometry. The translucent callback draws after the sky and before the foreground.

For a programmable shader, import `surfaceEffectFunctions` and the presets you need from `@bungine/renderer/programmable`. Append the result of `surfaceEffectFunctions({wear:weathering, runoff:waterStains})` to the world shader. Both functions take a `SurfaceInput`, a `SurfaceContext`, a stable position in metres and a `vec4f` of strength, scale, seed and reserved zero. Each returns a new `SurfaceInput`. Use strength in [0, 1] and scale of at least 0.001 metres. The caller supplies masks and layer order. These functions require no extra bindings.

## Shared materials

Store material IDs in game assets. Resolve them once when creating draws. The renderer shares texture storage across compatible definitions and instances.

```ts
import {createRenderer, type MaterialEntry, type SurfaceRef} from '@bungine/renderer'

const materials: MaterialEntry[] = [
  {id: 'stone/base', maps: '/nature/materials/sandstone-w03'},
  {id: 'stone/damp', base: 'stone/base', colorScale: [0.65, 0.7, 0.77], roughnessOffset: -0.2}
]
const renderer = await createRenderer({canvas, materials})
const surface: SurfaceRef = {material: renderer.material('stone/damp'), roughnessOffset: 0.05}
await renderer.prepareMaterials([materials[0], {...materials[1], roughnessOffset: -0.1}])
```

Assign `surface` to a draw or mesh slot. Each instance references one base directly. Base calibration, instance colour and draw colour scales multiply in linear space. Instance and surface roughness offsets add to the calibrated map before clamping. The default mapped offset is zero. Use draw roughness for solid colours. Terrain layers use registered IDs and accept the same named instances.

A handle remains valid across palette reordering and edits to that ID. Removing an ID retires the handle, even if the name returns. Handles belong to one renderer. Save IDs for serialization. Numeric references still follow the current input array order. Shader `ctx.layer` identifies the shared texture layer. Use `tag` for custom behaviour that differs between instances.

Pass the complete palette to `prepareMaterials` and await each update. Parameter edits refresh scene data without fetching textures. Map directories, texture revisions, alpha coverage thresholds, fine map settings and packed detail scales determine texture sharing. Increment `textureRevision` after replacing files at the same URL. Changes to the set of textures currently rebuild the arrays while the previous set stays live, so allow for temporary memory overhead. Check `renderer.materialTextureSets` and `renderer.materialTextureBytes` for actual usage. Initialize crown foliage up front if the game needs canopy shadows.

Set `graphics.fineMapSlots` above zero to stream high-resolution albedo and normal pairs within the material budget. Base maps stay resident. Mixed 2K/4K palettes stream at 2K. Adjust demand with `material.fineMapPriority` (default 1, zero skips) and check `renderer.fineMapStats`. Zero slots keeps eager loading. Render Lab’s **Textures** panel and benchmark JSON use `renderer.inspectMaterials()` to show requested, allocated and resident albedo and normal widths, plus reasons for reductions. ORM stays at base resolution. These widths describe available textures, not the mip sampled at a pixel.

## Composable surface effects

Compare **Bare surfaces** and **Surface effects** in Lighting Lab at the same camera preset. Both use the same concrete and exposed aggregate maps. The effects add mineral weathering, iron-coloured runoff on walls and sand on upward-facing surfaces.

```ts
import {createRenderer, weathering, waterStains, sandDeposits} from '@bungine/renderer'

const renderer = await createRenderer({
  canvas,
  surfaceEffects: [weathering, waterStains, sandDeposits],
  materials: [
    {id: 'concrete', maps: '/nature/materials/concrete-wall-006'},
    {id: 'concrete/exposed', base: 'concrete', effects: [
      {id: weathering.id, params: [0.8, 1, 0, 0]},
      {id: waterStains.id, params: [0.7, 1.2, 3, 0]},
      {id: sandDeposits.id, params: [0.9, 1, 1, 0]}
    ]}
  ]
})
const surface = {material: renderer.material('concrete/exposed'), metricUV: true}
```

Each preset takes strength (0?1), pattern scale in metres (at least 0.001), a seed and a reserved fourth value. The patterns follow rigid objects. Slope masks use the world normal. These are procedural finishes, so a stain does not require a separate texture or simulate water flow.

Effects run in list order. An instance inherits the base list unless it supplies a replacement. An empty list clears it. Use up to eight effects per surface. Terrain evaluates each layer before blending. Contact deposits on neighbouring props still sample the source maps. Register the definitions once, then use `prepareMaterials` to change order, parameters or assignments without recompiling. Omit `surfaceEffects` to skip the extra shader code and GPU buffer.

Games can register a trusted `SurfaceEffectDefinition` with an ID and a WGSL function body. For example, `{id: 'fade', body: 'var out=m; out.color=mix(m.color,params.rgb,params.a); return out;'}` tints the incoming surface. The body receives `m: SurfaceInput`, `ctx: SurfaceContext`, `local: vec3f` (object-space metres, world position for terrain) and `params: vec4f`. Return a `SurfaceInput`. Use `effectNoise(local)` for smooth 3D noise. Avoid derivatives and implicit texture gradients inside the per-pixel switch. The existing `bungineSurface` hook runs after the stack. Effects change shading only. They cannot change geometry, shadow silhouettes or offline lighting.

## Temporal quality, materials and GPU memory

- **Motion-vector TAA**: The main pass outputs per-pixel screen-space motion vectors (`rg16float`) covering camera motion, moving/rotating/scaling objects, wind-deformed vegetation and sky. Bungine automatically tracks previous-frame transforms by `draw.id` (or accepts explicit `draw.prev`), and resolves TAA with Halton(2, 3) jitter, closest-depth 3×3 velocity dilation, Catmull-Rom history reconstruction and Karis-weighted YCoCg variance clipping.
- **Data-driven materials and shader extensions**: Materials are defined purely by PBR maps and numeric parameters (`Material`). For custom procedural surfaces, pass a WGSL `surfaceShader` implementing `fn bungineSurface(m: SurfaceInput, ctx: SurfaceContext) -> SurfaceInput`. Grasslands uses this extension to drive its meadow blades and terrain cover without hardcoding biome shaders into the renderer.
- **GPU memory control**: When the adapter supports `texture-compression-bc`, Bungine compresses uploaded material maps and mip chains on the GPU into BC7 (albedo/ORM) and BC5 (normals) using single-layer staging, cutting material VRAM and bandwidth by 4×. Configure `graphics.textureCompression`, `graphics.maxMaterialSize`, `graphics.materialBudgetMiB` and `graphics.geometryBudgetMiB` to bound VRAM in large worlds.

```wgsl
fn bungineSurface(m: SurfaceInput, ctx: SurfaceContext) -> SurfaceInput {
  var result = m;
  if (ctx.layer == 0) {
    result.roughness = 0.3;
  }
  return result;
}
```

Run `npm run check` to type-check and `npm run build` to verify the production build.
