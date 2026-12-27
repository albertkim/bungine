# Lightmap baker

Run the optional baker offline with Node 24 or newer from a Bungine checkout. Games supply the complete scene before camera culling. The browser only loads the resulting file. No editor or extra dependencies are required.

Run `npm run bake:lighting` from the repository root to regenerate the Lighting Lab sample. A fresh checkout includes the result. For your own level, run `node pipeline/lightmap-baker/src/cli.ts room.ts public/room.bgl`. The input can be a trusted TypeScript module with a default export or a JSON file with plain arrays for vertices and indices. The TypeScript API also exposes `encodeBakedLighting(bake(snapshot))`.

```ts
import type {Snapshot} from './pipeline/lightmap-baker/src/index.ts'

export default {
  instances: [
    {id:'floor', p:[0,-0.1,0], s:[6,0.2,6], color:'#989084'},
    {id:'column', p:[0,1,0], s:[0.5,2,0.5], color:'#685040'},
    {id:'door', p:[2,1,0], s:[1,2,0.1], color:'#887060', mobility:'movable'}
  ],
  lights: [
    {id:'lamp', kind:'point', p:[1,2,1], color:'#fff0d0', intensity:4, range:8}
  ],
  probes: {origin:[-3,0.25,-3], step:[1,1,1], counts:[7,3,7]},
  options: {texelsPerMeter:16, bounceSamples:16}
} satisfies Snapshot
```

## Placement ambient occlusion

Use placement AO for contacts between fixed objects, such as a cabinet against a wall. The lighting can change at runtime. To bake only visibility, supply the static scene with an empty light list and omit the probe grid.

```ts
const room: Snapshot = {
  instances: roomGeometry,
  lights: [],
  options: {texelsPerMeter: 10, occlusion: {radius: 1, samples: 64}}
}
```

Run `npm run bake:ao` to regenerate the Lighting Lab example. The browser loads this file through the same `bakedLighting` option as a lightmap. Visibility uses a bilinearly filtered R8 atlas. With lights supplied, the baker stores visibility in the irradiance atlas's alpha channel at no additional texture cost. Omit `occlusion` for the original irradiance-only format.

- `occlusion: {}` traces 64 cosine-weighted rays per lightmap texel. Nearby hits have the most influence, falling smoothly to zero at the radius of one metre. Increase density for narrow contacts and samples for smoother gradients. Both settings affect offline bake time.
- Rays include the receiving object if it contributes. The renderer uses the darker of placement and vertex AO for live diffuse ambient light. Material cavities still apply. Direct light, reflections, baked irradiance and diffuse probes receive no extra attenuation from placement AO.
- Movables never leave permanent contact shading. Screen-space AO remains a separate game setting and can darken the same contacts again. Compare with it off first. Rebuild the atlas when static contributors change.

## Choose what to bake

- `lights` lists fixed point, spot and rectangular lights. The default stores one diffuse bounce from those lights. Direct light, specular highlights and moving shadows stay live. The renderer's sky, sun and emissive lighting remain separate.
- `direct:true` also stores direct diffuse and any enabled static shadows. These lights leave the live pass for the entire scene, so their specular highlights, moving shadows, scattering and lens effects disappear. Leave moving or glossy key lights out of the snapshot. Set `bounceSamples:0` for direct only.
- Rigid placements default to lightmaps. `contributeBaked` defaults to the fixed object's shadow flag and controls both occlusion and bounce. `receiveBaked` independently selects `lightmap`, `probe` or `none`. Movables never contribute and use probes when present. Unlisted runtime draws also sample available probes. An explicit opt-out receives no light from direct-baked sources.
- For indirect-only previews, `options.receivers` selects placement IDs. All contributors and the entire probe grid still participate. Each bake produces a replacement atlas. Rebuild the full scene after changes to shared lighting or geometry.
- For a reusable asset alone, `bakeVertexAO(mesh, samples, distance)` returns a copy with ambient occlusion packed into the existing tangent channel. Use rigid geometry. The renderer applies this occlusion separately from lightmap irradiance.

## Prepare geometry

Use stable draw IDs and full-detail geometry. Boxes get six generated charts. Supply cooked meshes keyed by mesh ID in `meshes` and a separate `uv2[meshId]` with one pair per cooked vertex. Use unique islands in [0,1] with room for two texels of padding on each side. Preserve chart seams across LODs. Instances share geometry and UV2 but have separate atlas locations.

The solver traces opaque triangles. Export terrain as a mesh, resolve cutouts and hidden slots offline, and use representative draw colours and metallic values for bounce. Texture detail, transmission, wind and skin deformation are outside the solver. Mark deforming objects movable. Place the six-direction diffuse probe grid in open space. Sampling clamps to the grid and can leak across thin walls.

Start at 8 texels per metre. Override density per placement for detailed shadows. Increase `lightSamples` for long rectangular emitters and `bounceSamples` for smoother bounce. A single bilinearly filtered RGBA16F atlas defaults to a 2048-pixel side limit (32 MiB). `maxAtlasSize` supports up to 4096. Oversized bakes fail instead of silently reducing resolution.

## Load the result

```ts
import {createRenderer, decodeBakedLighting} from '@bungine/renderer'

const response = await fetch('/room.bgl')
if (!response.ok) throw Error('Missing room lighting')
const bakedLighting = decodeBakedLighting(await response.arrayBuffer())
const renderer = await createRenderer({canvas, bakedLighting})
```

Pass the complete light list on each frame, including the fixed lights in the bake. The renderer filters direct-baked lights by ID. Include all fixed contributors and lightmapped receivers in the scene geometry or scenery even when the camera cannot see them. Replace the scene arrays when editing static content. The loader checks file integrity and the renderer checks mesh revisions at creation, fixed placements as they are packed and lights when edited. Rebuild after material, UV2, layout or light changes. Omit `bakedLighting` to use the live path without atlas allocations.
