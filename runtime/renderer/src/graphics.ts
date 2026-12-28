const heights=[720,900,1080] as const
const targets=[30,60,90,120] as const
export type RenderLimit=Readonly<{width:number,height:number}>
export type MaterialResolution=512|1024|2048|4096

export type GraphicsSettings={
  reflectionIntensity:number
  ssao:boolean
  contact:boolean
  volumetrics:boolean
  groundFog:boolean
  airShadows:boolean
  msaa:1|4
  floor:number
  skyOcclusion:boolean|undefined
  microshadowsScale:number
  areaLights:'sampled'|'ltc'|'reference'
  resolution:'auto'|'native'|typeof heights[number]
  dynamicResolution:boolean
  targetFps:typeof targets[number]
  /** GPU block compression for material maps ('auto' uses BC7/BC5 when supported; 'none' keeps RGBA8). */
  textureCompression:'auto'|'none'
  /** Upper limit for individual material map dimensions (caps 2K/4K fine maps when lower). */
  maxMaterialSize:MaterialResolution
  /** Soft VRAM ceiling for material texture arrays in MiB; downscales fine/base tiers automatically if exceeded. */
  materialBudgetMiB:number
  /** Maximum streamed fine-map pairs. Zero or omitted loads fine maps eagerly. */
  fineMapSlots?:number
  /** Soft VRAM ceiling for cached GPU mesh vertex/index buffers in MiB; evicts LRU inactive meshes when exceeded. */
  geometryBudgetMiB:number
}

export const defaults:Readonly<GraphicsSettings>=Object.freeze({
  reflectionIntensity:35,
  ssao:false,
  contact:true,
  volumetrics:true,
  groundFog:false,
  airShadows:false,
  msaa:1,
  floor:5,
  skyOcclusion:undefined,
  microshadowsScale:0,
  areaLights:'sampled',
  resolution:'auto',
  dynamicResolution:true,
  targetFps:120,
  textureCompression:'auto',
  maxMaterialSize:4096,
  materialBudgetMiB:256,
  geometryBudgetMiB:256,
})

export function renderSize(width:number,height:number,dpr:number,limit:number,
  resolution:GraphicsSettings['resolution'],scale:number,max:RenderLimit){
  const w=Math.max(1,width),h=Math.max(1,height)
  // Use a single ratio to preserve the field of view on wide and tall displays.
  const heightLimit=typeof resolution==='number'?Math.min(max.height,resolution):max.height
  const fit=Math.min(dpr,limit/w,limit/h,max.width/w,heightLimit/h)
  const ratio=resolution==='native'?fit:fit*Math.min(1,scale)
  return {width:Math.max(1,Math.round(w*ratio)),height:Math.max(1,Math.round(h*ratio))}
}
