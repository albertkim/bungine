import {snapshotEffects,type SurfaceEffect} from './surfaceEffects.ts'

// Data-driven PBR material definitions. Custom procedural surface behavior
// belongs in `RendererOptions.surfaceShader`, never hardcoded material kinds.

export type LightResponse=Readonly<{
  /** Optical response. Hair uses the normal map XY as a tangent-space strand direction. */
  model?:'skin'|'eye'|'hair'
  /** Diffuse subsurface / backlight transmission fraction (0..1). */
  transmission?:number
  /** Flip normals toward the viewer for thin sheets and foliage cards. */
  twoSided?:boolean
  /** Multiplier for direct specular and environment reflections (0..4). */
  reflectivity?:number
  /** Lower bound on final surface roughness (0..1). */
  minRoughness?:number
}>

export type MaterialCalibration=Readonly<{
  gain:readonly [number,number,number]
  roughness:number
  normal:number
}>

export type TerrainAffinity=Readonly<{
  moss?:number
  dry?:number
  ripples?:number
}>

export type Material={
  effects?:readonly SurfaceEffect[]
  id:string
  /** Base URL directory containing albedo.webp, normal.webp and orm.webp. */
  maps:string
  /** Change this revision to reload textures at unchanged URLs. Defaults to zero. */
  textureRevision?:number
  /** Physical tile repeat size in metres (default 1). */
  metres?:number
  /** Optional high-resolution albedo + normal detail maps (4096 when true, or 2048). */
  fineMaps?:boolean|2048
  /** Projected-size multiplier for streaming. Zero skips demand, default 1. */
  fineMapPriority?:number
  /** Optional physical repeat for packed detail tiles (detail-mask, detail-normals, detail-finish). */
  detailMetres?:number
  /** Enable hex-grid stochastic tiling to break visible repetition on large surfaces. */
  stochastic?:boolean
  /** Low-frequency world-space albedo/roughness variation (0..1) for metric surfaces. */
  macro?:number
  /** Secondary high-frequency normal detail strength (0..1) for UV-mapped surfaces. */
  detailNormal?:number
  /** World-space repeat scale in metres when applied as metric UVs. */
  worldRepeat?:number
  /** Alpha-cutout threshold in ORM blue channel (0..1). */
  alphaCutoff?:number
  /** Generic foliage canopy hint controlling normal blending and shadow transmission. */
  foliage?:'crown'|'frond'
  /** Direct/environment light response parameters. */
  response?:LightResponse
  /** Alternate light response when bound to blade-tagged vegetation meshes. */
  bladeResponse?:LightResponse
  /** Scan reflectance, roughness and normal gain calibration. */
  calibration?:MaterialCalibration
  /** Optional terrain layer blend affinities. */
  ground?:TerrainAffinity
}

function validateResponse(r?:LightResponse){
  if(!r)return
  const {transmission=0,twoSided=false,reflectivity=1,minRoughness=0}=r
  if(r.model!==undefined&&!['skin','eye','hair'].includes(r.model)||typeof twoSided!=='boolean'||
     ![transmission,minRoughness].every(v=>Number.isFinite(v)&&v>=0&&v<=1)||
     !Number.isFinite(reflectivity)||reflectivity<0||reflectivity>4)
    throw Error('Invalid material light response')
  return Object.freeze({...r})
}

export function validateMaterials(entries:readonly Material[]):readonly Readonly<Material>[]{
  const ids=new Set<string>()
  const out:Readonly<Material>[]=[]
  for(const m of entries){
    if(!/^[a-z][a-z0-9-]*(?:\/[a-z][a-z0-9-]*)*$/.test(m.id)||ids.has(m.id))throw Error('Invalid or duplicate material ID '+m.id)
    if(!m.maps.trim())throw Error('Missing maps path on material '+m.id)
    if(m.textureRevision!==undefined&&(!Number.isSafeInteger(m.textureRevision)||m.textureRevision<0))
      throw Error('Invalid texture revision on '+m.id)
    const metres=m.metres??1
    if(!(metres>0&&Number.isFinite(metres)))throw Error('Invalid metres on material '+m.id)
    if(m.stochastic!==undefined&&typeof m.stochastic!=='boolean')throw Error('Invalid stochastic flag on '+m.id)
    if(m.macro!==undefined&&(!Number.isFinite(m.macro)||m.macro<0||m.macro>1))throw Error('Invalid macro variation on '+m.id)
    if(m.detailNormal!==undefined&&(!Number.isFinite(m.detailNormal)||m.detailNormal<0||m.detailNormal>1))throw Error('Invalid detail normal on '+m.id)
    if(m.worldRepeat!==undefined&&(!Number.isFinite(m.worldRepeat)||m.worldRepeat<=0))throw Error('Invalid worldRepeat on '+m.id)
    if(m.detailMetres!==undefined&&(!Number.isFinite(m.detailMetres)||m.detailMetres<=0||m.alphaCutoff||m.worldRepeat||m.detailNormal))
      throw Error('Detail tiles require an opaque UV-mapped material on '+m.id)
    if(m.foliage&&!m.alphaCutoff)throw Error('Foliage material requires alphaCutoff on '+m.id)
    if(m.alphaCutoff!==undefined&&(!(m.alphaCutoff>0&&m.alphaCutoff<1)||m.stochastic))
      throw Error('Invalid alphaCutoff on '+m.id)
    if(m.fineMapPriority!==undefined&&(!Number.isFinite(m.fineMapPriority)||m.fineMapPriority<0))
      throw Error('Invalid fine map priority on '+m.id)
    if(m.fineMaps&&m.alphaCutoff)throw Error('Fine maps require opaque materials on '+m.id)
    const c=m.calibration
    if(c&&(c.gain.length!==3||![...c.gain,c.roughness,c.normal].every(v=>Number.isFinite(v)&&v>0&&v<=4)))
      throw Error('Invalid scan calibration on '+m.id)
    ids.add(m.id)
    const calibration=c?Object.freeze({...c,gain:Object.freeze([...c.gain] as [number,number,number])}):undefined
    out.push(Object.freeze({
      ...m,
      effects:snapshotEffects(m.effects,m.id),
      metres,
      calibration,
      ground:m.ground&&Object.freeze({...m.ground}),
      response:validateResponse(m.response),
      bladeResponse:validateResponse(m.bladeResponse),
    }))
  }
  return Object.freeze(out)
}
