import type {MaterialHandle} from './materialRegistry'

// Packed position, normal, UV and tangent shared by mesh cooking, GI and GPU draws.
export const vertexFloats=3+3+2+4
export type V=[number,number,number]
export type Quat=[number,number,number,number]

export type Lighting={direction:number,elevation:number,intensity:number,fill:number}

export type Presentation={
  fog:number
  clouds:number
  bloom:number
  exposure:number
  adaptation:boolean
  temporal:boolean
  fitShadows?:boolean
  distanceFog?:number
  shafts?:number
  canopyFill?:number // 0..1 open sky and ground bounce through porous canopy
  lowMist?:boolean
  contrast?:number
  saturation?:number
  skyExposure?:number
}

export const cameraDefaults=Object.freeze({verticalFov:65,exposure:0,adaptation:true,contrast:1,saturation:1})
export const defaultPresentation:Readonly<Presentation>=Object.freeze({
  fog:1,clouds:1,bloom:1,exposure:cameraDefaults.exposure,adaptation:cameraDefaults.adaptation,temporal:true,
  contrast:cameraDefaults.contrast,saturation:cameraDefaults.saturation
})

export type Camera={
  p:V
  yaw:number
  pitch:number
  fov:number
  near?:number
  far?:number
  roll?:number
}

export type SurfaceRef={
  /** Stable renderer handle or zero-based index into the current materials array. */
  material:number|MaterialHandle
  /** Optional linear RGB tint multiplier applied over the material's albedo map. */
  colorScale?:readonly [number,number,number]
  /** Additive roughness offset applied after calibration. */
  roughnessOffset?:number
  /** Repeat length in metres when metricUV is true, or UV repeat scale otherwise. */
  repeat?:number
  /** When true, scale UVs by world/metric coordinates using `repeat`. */
  metricUV?:boolean
  /** Alpha-cutout threshold in ORM.b (0..1), inherited from the material if omitted. */
  alphaCutoff?:number
}

export type SlotColor={
  color:string
  roughness?:number
  metallic?:number
  glow?:number
  vertexColor?:boolean
}

export type PrevTransform={
  p:V
  s?:V
  yaw?:number
  rotation?:Quat
}

export type Mobility='static'|'movable'|'dynamic'
export type Deformation='rigid'|'wind'|'procedural'|'skeletal'

/** Draws inherit placement defaults from their mesh. Mobility describes the
 * transform independently of deformation, so a rooted tree can sway. */
export type Placement={
  mobility?:Mobility
  deformation?:Deformation
  castShadow?:boolean
}

export type Draw=Placement&{
  id:string
  p:V
  s:V
  color:string
  yaw?:number
  rotation?:Quat
  mesh?:string
  lod?:number
  roughness?:number
  metallic?:number
  glow?:number
  /** Increment after a pose or deformation changes to invalidate cached local shadows. */
  revision?:number
  /** Include thin structural surfaces in voxel occlusion. */
  occluder?:boolean
  surface?:SurfaceRef
  slotSurfaces?:Record<string,SurfaceRef|undefined>
  slotColors?:Record<string,SlotColor|undefined>
  hiddenSlots?:readonly string[]
  /** Explicit previous-frame transform for temporal motion vectors. When omitted, Bungine tracks transforms by `id`. */
  prev?:PrevTransform
  /** Optional user-defined scalar passed to custom `surfaceShader` via `ctx.tag`. */
  tag?:number
  /** Optional rank (0..128) to bias coplanar box depth order deterministically. */
  layer?:number
  /** Marks a draw as the active terrain mesh bound via `RendererOptions.terrain`. */
  terrain?:'ground'
}

export type SceneGeometry={
  /** Static scene geometry used for shadows, voxel GI and reflection capture. Keep array reference stable between edits. */
  geometry:Draw[]
  /** Dynamic solid blockers that update voxel GI occlusion (doors, moving walls, etc.). */
  blockers?:Draw[]
  /** Distant backdrop geometry included in landscape shadows and reflection probes, excluded from local GI bounds. */
  scenery?:Draw[]
  /** When true, shadows and GI use full mesh detail instead of simplified LODs. */
  fullDetail?:boolean
}

export type MemoryStats=Readonly<{
  materials:number
  geometry:number
  renderTargets:number
  shadows:number
  lighting:number
  total:number
}>

export type RenderStats={
  probeCaptures:number
  worldCalls:number
  shadowCalls:number
  shadowTriangles:number
  sunShadowTriangles:number
  localShadowUpdates:number
  localShadowRestores:number
  localShadowRebuilds:number
  localShadowTriangles:number[]
  triangles:number
  scale:number
  meshes:number
}
