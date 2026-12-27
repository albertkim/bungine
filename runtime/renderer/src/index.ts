import {createRenderer as initialize} from './gpu'
import {defaults,type GraphicsSettings,type RenderLimit} from './graphics'
import type {SurfaceEffectDefinition} from './surfaceEffects'
export type {SurfaceEffect,SurfaceEffectDefinition} from './surfaceEffects'
export {weathering,waterStains,sandDeposits} from './surfacePresets'
import type {MaterialEntry} from './materialRegistry'
export type {MaterialEntry,MaterialHandle,MaterialInstance} from './materialRegistry'
import type {MeshLibrary} from './mesh'
import type {TerrainSurface} from './terrainSurface'
import type {Atmosphere} from './light'
import type {Camera,Draw,Lighting,Presentation,SceneGeometry,V} from './api'
import type {BakedLighting} from './bakedLighting'
import type {LocalLight,TransientLight} from './lights'

export * from './api'
export {decodeBakedLighting,encodeBakedLighting,type BakedLighting,type BakedInstance,type Chart} from './bakedLighting'
export {validateMaterials,type Material,type LightResponse,type MaterialCalibration,type TerrainAffinity} from './materials'
export {type MeshLibrary,type Mesh,type MeshSkin,type MeshLOD,type MeshRange,cookMesh,registerMeshes,type MeshSource} from './mesh'
export {defaults as defaultGraphics,type GraphicsSettings,type RenderLimit,type MaterialResolution} from './graphics'
export {daylight,daylightAir,type Atmosphere,type SkyStyle,type SkyHorizonGround} from './light'
export {validateLights,type LocalLight,type TransientLight} from './lights'
export {type ReflectionLayout,type ReflectionPortal} from './reflections'
export {createTerrain,type Terrain,type TerrainSource,type Aperture} from './terrain'
export {assetBytes} from './assetBytes'
export {defaultBlend,type Blend,type TerrainSurface} from './terrainSurface'
export {basis,frustum,ray} from './view'
export {createSceneIndex,projectedLod,type SceneIndexOptions} from './visibility'
export {openMeshes,type Descriptor} from './packedMeshes'

export type RendererOptions={
  canvas:HTMLCanvasElement
  limit?:RenderLimit
  materials?:readonly MaterialEntry[]
  meshes?:MeshLibrary
  terrain?:TerrainSurface
  atmosphere?:Atmosphere
  graphics?:Partial<GraphicsSettings>
  surfaceShader?:string
  surfaceEffects?:readonly SurfaceEffectDefinition[]
  bakedLighting?:BakedLighting
}

type DeviceRenderer=Awaited<ReturnType<typeof initialize>>
export type Frame={
  camera:Camera
  objects:Draw[]
  /** Preserve stable arrays between frames while static scene geometry is unchanged. */
  scene:SceneGeometry
  moving?:Draw[]
  lighting?:Lighting
  lights?:LocalLight[]
  /** Frame-local direct lights, excluded from captures. Active persistent lights take
   * priority, followed by these in array order up to 256 total. Omit to clear. */
  transientLights?:readonly TransientLight[]
  presentation?:Presentation
  profile?:boolean
  adaptive?:boolean
  edgeTint?:readonly [number,number,number,number]
  origin?:V
}

export async function createRenderer(options:RendererOptions):Promise<Omit<DeviceRenderer,'draw'>&{draw:(frame:Frame)=>void}>{
  const {canvas,limit={width:1920,height:1080},materials,meshes,terrain,atmosphere,surfaceShader}=options
  const graphics={...defaults,...options.graphics}
  const gpu=await initialize(limit,canvas,materials,meshes,terrain,atmosphere,graphics,surfaceShader,options.bakedLighting,options.surfaceEffects)
  const submit=gpu.draw
  function draw(frame:Frame){
    submit(
      frame.camera,frame.objects,frame.lighting,frame.profile??false,
      frame.scene,frame.moving??[],frame.presentation,frame.adaptive??false,
      frame.edgeTint,frame.lights,frame.origin,frame.transientLights
    )
  }
  return Object.assign(gpu,{draw})
}
