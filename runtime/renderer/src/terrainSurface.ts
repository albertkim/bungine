import type {Terrain} from './terrain'
import type {MaterialEntry,MaterialRegistry} from './materialRegistry'

export type TerrainSurface={
  field:Terrain
  layers:readonly MaterialEntry[]
  /** Optional contact deposit layer index (0..3) blended onto adjacent rocks/props. */
  contact?:{layer:number}
  /** Optional horizontal water plane level in metres. */
  water?:{level:number}
}

export const defaultBlend={relief:1.28,softness:.31,contact:.44,view:0}
export type Blend=typeof defaultBlend

// Mirrors GroundField in terrain.wgsl. The storage buffer remains bound across
// strokes. Raw bytes keep all four authored weights intact, including alpha.
export function groundBinding(device:GPUDevice,parents:MaterialRegistry,surface?:TerrainSurface){
  const layerIds=surface?.layers.map(layer=>layer.id)
  return createGroundBuffer(device,parents,surface,registry=>{
    if(!layerIds)return []
    const indices=layerIds.map(id=>registry.resolve(registry.handle(id)))
    if(indices.some(i=>registry.materials[i].alphaCutoff))throw Error('Terrain requires registered opaque layers')
    return indices.map(index=>{
      const m=registry.materials[index],variant=registry.instances[index],c=m.calibration
      const gain=[0,1,2].map(k=>(c?.gain[k]??1)*(variant?.colorScale?.[k]??1))
      return {index:registry.layers[index],metres:m.metres??1,normal:c?.normal??1,roughness:c?.roughness??1,
        gain,moss:m.ground?.moss??0,dryness:m.ground?.dry??0,ripples:m.ground?.ripples??0,offset:variant?.roughnessOffset??0}
    })
  })
}

type GroundLayer={
  index:number,metres:number,normal:number,roughness:number,gain:readonly number[],
  moss:number,dryness:number,ripples:number,offset:number
}
export function createGroundBuffer<T>(device:GPUDevice,parents:T,surface:Pick<TerrainSurface,'field'|'contact'>|undefined,
  resolve:(parents:T)=>GroundLayer[]){
  const dry=12+4*8,ripples=dry+4,offsets=ripples+4,header=offsets+4,field=surface?.field
  const data=new Float32Array(header+(field?field.heights.length*4:4))
  const bytes=new Uint8Array(data.buffer,header*4,field?.weights.length)
  function configure(registry:T){
    if(!surface)return
    const layers=resolve(registry)
    if(layers.length!==4)throw Error('Expected four terrain layers')
    layers.forEach(({index,metres,normal,roughness,gain,moss,dryness,ripples:wave,offset},i)=>{
      data.set([index,metres,normal,roughness,...gain,moss],12+i*8)
      data[offsets+i]=offset
      data[dry+i]=dryness
      data[ripples+i]=wave
    })
  }
  configure(parents)
  const buffer=device.createBuffer({label:'Terrain blend',size:data.byteLength,usage:GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_DST})
  function update(next:Terrain,b:Blend){
    if(!field||next.columns!==field.columns||next.rows!==field.rows||next.weights.length!==bytes.length)
      throw Error('Terrain updates require the original grid resolution')
    data.set([next.minX,next.minZ,next.width,next.depth,next.columns,next.rows,surface?.contact?.layer??-1,next.heights.length])
    data.set([b.relief,b.softness,b.contact,b.view],8)
    bytes.set(next.weights)
    data.set(next.heights,header+next.heights.length)
    if(next.contactShade)data.set(next.contactShade,header+next.heights.length*2)
    else data.fill(0,header+next.heights.length*2)
    if(next.coverShade)data.set(next.coverShade,header+next.heights.length*3)
    else data.fill(0,header+next.heights.length*3)
    device.queue.writeBuffer(buffer,0,data)
  }
  if(field)update(field,defaultBlend)
  function rebind(next:T){
    configure(next)
    if(field)device.queue.writeBuffer(buffer,0,data,0,header)
  }
  return {entry:{binding:29,resource:{buffer}},bytes:data.byteLength,update,rebind,dispose:()=>buffer.destroy()}
}
