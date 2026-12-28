import {createRenderer as initialize} from './gpu'
import {defaults,type GraphicsSettings,type RenderLimit} from './graphics'
import type {SurfaceEffectDefinition} from './surfaceEffects'
export type {SurfaceEffect,SurfaceEffectDefinition} from './surfaceEffects'
export {weathering,waterStains,sandDeposits} from './surfacePresets'
import type {MaterialEntry} from './materialRegistry'
export type {MaterialEntry,MaterialHandle,MaterialInstance} from './materialRegistry'
import {meshDeformation,resolvePlacement,validateMeshPlacement,type MeshLibrary} from './mesh'
import type {TerrainSurface} from './terrainSurface'
import type {Atmosphere} from './light'
import type {Camera,Draw,Lighting,Presentation,SceneGeometry,V} from './api'
import type {BakedLighting} from './bakedLighting'
import {sameCaster,snapshotCaster,type LocalLight,type TransientLight} from './lights'

export * from './api'
export {decodeBakedLighting,encodeBakedLighting,type BakedLighting,type BakedInstance,type Chart} from './bakedLighting'
export {validateMaterials,type Material,type LightResponse,type MaterialCalibration,type TerrainAffinity} from './materials'
export {type MeshLibrary,type Mesh,type MeshSkin,type MeshLOD,type MeshRange,cookMesh,registerMeshes,type MeshSource,resolvePlacement,meshDeformation} from './mesh'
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
  /** Require explicit mobility, deformation and castShadow on each draw or its mesh. */
  validatePlacements?:boolean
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
  /** All movable and dynamic placements, including off-camera casters. */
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

function placementChecks(meshes:MeshLibrary|undefined,strict:boolean){
  for(const mesh of Object.values(meshes??{}))validateMeshPlacement(mesh)
  function check(d:Draw,moving:boolean){
    const mesh=d.mesh?meshes?.[d.mesh]:undefined
    if(d.mesh&&!mesh)throw Error('Draw '+d.id+' / unknown mesh '+d.mesh)
    if(strict)for(const key of ['mobility','deformation','castShadow'] as const)
      if(d[key]==null&&mesh?.[key]==null)throw Error('Draw '+d.id+' / missing '+key)
    const p=resolvePlacement(d,meshes,moving?'dynamic':'static')
    if(typeof p.castShadow!=='boolean')throw Error('Draw '+d.id+' / invalid castShadow')
    if(p.deformation!==meshDeformation(mesh))throw Error('Draw '+d.id+' / expected '+meshDeformation(mesh)+' deformation')
    if(moving?p.mobility!=='dynamic'&&p.mobility!=='movable':p.mobility!=='static')
      throw Error('Draw '+d.id+' / '+p.mobility+' mobility conflicts with '+(moving?'moving':'static scene'))
    return p
  }

  let geometry:Draw[]|undefined,scenery:Draw[]|undefined
  const fixed=new Map<string,Draw>(),mobile=new Map<string,Draw>()
  const snapshots:Draw[]=[]
  return ({scene,objects,moving}:Frame)=>{
    const changed=geometry!==scene.geometry||scenery!==scene.scenery
    if(changed){
      geometry=undefined
      fixed.clear()
      snapshots.length=0
      for(const list of [scene.geometry,scene.scenery??[]])for(const d of list){
        const placement=check(d,false)
        if(fixed.has(d.id))throw Error('Duplicate static draw '+d.id)
        fixed.set(d.id,d)
        if(import.meta.env.DEV)snapshots.push({...snapshotCaster(d),...placement})
      }
      geometry=scene.geometry
      scenery=scene.scenery
    }else if(import.meta.env.DEV){
      let i=0
      for(const list of [scene.geometry,scene.scenery??[]])for(const d of list){
        const old=snapshots[i++]
        const placement=check(d,false)
        if(!old||old.id!==d.id||fixed.get(d.id)!==d||old.mobility!==placement.mobility||
          old.castShadow!==placement.castShadow||old.deformation!==placement.deformation||
          !sameCaster(old,d,old.deformation==='rigid'))
          throw Error('Static draw '+d.id+' changed. Replace the scene array after edits.')
      }
      if(i!==snapshots.length)throw Error('Static draw removed. Replace the scene array after edits.')
    }
    mobile.clear()
    if(moving)for(const d of moving){
      check(d,true)
      if(fixed.has(d.id)||mobile.has(d.id))throw Error('Duplicate moving draw '+d.id)
      mobile.set(d.id,d)
    }
    if(strict||import.meta.env.DEV)for(const d of objects){
      const source=fixed.get(d.id)??mobile.get(d.id)
      if(source===d)continue
      const p=check(d,mobile.has(d.id))
      if(!source){
        if(strict&&p.castShadow)throw Error('Caster '+d.id+' missing from scene or moving')
      }else{
        const ref=resolvePlacement(source,meshes,mobile.has(d.id)?'dynamic':'static')
        if(!sameCaster(source,d)||ref.mobility!==p.mobility||ref.castShadow!==p.castShadow)
          throw Error('Visible draw '+d.id+' conflicts with its scene placement')
      }
    }
  }
}

export async function createRenderer(options:RendererOptions):Promise<Omit<DeviceRenderer,'draw'>&{draw:(frame:Frame)=>void}>{
  const {canvas,limit={width:1920,height:1080},materials,meshes,terrain,atmosphere,surfaceShader}=options
  const graphics={...defaults,...options.graphics}
  const validate=placementChecks(meshes,options.validatePlacements??false)
  const gpu=await initialize(limit,canvas,materials,meshes,terrain,atmosphere,graphics,surfaceShader,options.bakedLighting,options.surfaceEffects)
  const submit=gpu.draw
  function draw(frame:Frame){
    validate(frame)
    submit(
      frame.camera,frame.objects,frame.lighting,frame.profile??false,
      frame.scene,frame.moving??[],frame.presentation,frame.adaptive??false,
      frame.edgeTint,frame.lights,frame.origin,frame.transientLights
    )
  }
  return Object.assign(gpu,{draw})
}
