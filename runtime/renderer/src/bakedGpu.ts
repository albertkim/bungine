import {vertexFloats,type Draw} from './api'
import {drawHash,lightHash,meshHash,validateBakedLighting,type BakedLighting} from './bakedLighting'
import type {LocalLight} from './lights'
import type {MeshLibrary} from './mesh'

function sameVector(a?:number[],b?:number[]){
  if(!a||!b)return a===b
  for(let i=0;i<a.length;i++)if(a[i]!==b[i])return false
  return true
}

// Keep the same bindings in editors that swap levels or invalidate a bake.
const neutral:BakedLighting={version:2,occlusion:'r8',direct:false,lights:{},meshes:{},instances:[],
  width:1,height:1,pixels:new Uint8Array([255])}

export function createBakedGpu(device:GPUDevice,bake:BakedLighting=neutral,library:MeshLibrary){
  validateBakedLighting(bake)
  const {width,height,pixels,instances,meshes,lights,direct,probes}=bake
  // One read-only buffer holds the probe grid, charts and per-mesh UVs.
  // Offsets after the grid header are measured in vec2s.
  const header=36
  let length=header
  const uvOffsets=new Map<string,number>()
  for(const [id,{hash,uv2}] of Object.entries(meshes)){
    const mesh=library[id]
    if(!mesh||meshHash(mesh)!==hash||uv2.length&&uv2.length!==mesh.vertices.length/vertexFloats*2)
      throw Error('Stale baked lighting for mesh '+id)
    uvOffsets.set(id,(length-header)/2)
    length+=uv2.length
  }
  const receivers=new Map<string,{chart:number,uv:number,hash:string,source?:Pick<Draw,'mesh'|'p'|'s'|'rotation'|'yaw'|'color'|'metallic'>}>()
  for(const {id,hash,receive,mesh,charts} of instances){
    // Positive offsets are one-based. Zero opts out and -1 selects probes.
    const chart=receive==='lightmap'?1+(length-header)/2:receive==='probe'?-1:0
    receivers.set(id,{chart,hash,uv:mesh?uvOffsets.get(mesh)??0:0})
    length+=charts.length*4
  }
  // WebGPU requires at least one element for the trailing array, rounded up to vec4 alignment.
  length=Math.max(length,header+4)
  if(length*4>device.limits.maxStorageBufferBindingSize||length/2>2**24)
    throw Error('Baked lighting exceeds the UV buffer limit')
  const buffer=device.createBuffer({label:'Lightmap coordinates',size:length*4,usage:GPUBufferUsage.STORAGE,mappedAtCreation:true})
  const data=new Float32Array(buffer.getMappedRange())
  if(probes){
    data.set(probes.origin)
    data.set(probes.step,4)
    data.set(probes.counts,8)
    data.set(probes.charts.flat(),12)
  }
  for(const [id,offset] of uvOffsets)data.set(meshes[id].uv2,header+offset*2)
  for(const {id,charts} of instances){
    const {chart}=receivers.get(id)!
    if(chart>0)data.set(charts.flat(),header+(chart-1)*2)
  }
  // The unused origin component selects the atlas channels even without a probe grid.
  const standalone=bake.occlusion==='r8'
  data[3]=standalone?1:bake.occlusion==='alpha'?2:0
  buffer.unmap()
  const atlas=device.createTexture({label:'Baked lighting',size:[width,height],format:standalone?'r8unorm':'rgba16float',
    usage:GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.COPY_DST})
  device.queue.writeTexture({texture:atlas},pixels,{bytesPerRow:width*(standalone?1:8)},[width,height])

  function liveLights(input:readonly LocalLight[]){
    const byId=new Map(input.map(l=>[l.id,l]))
    if(byId.size!==input.length)throw Error('Duplicate local light ID')
    for(const [id,hash] of Object.entries(lights)){
      const light=byId.get(id)
      if(!light||lightHash(light)!==hash)throw Error('Missing or stale baked light '+id)
      if(direct)byId.delete(id)
    }
    return Array.from(byId.values())
  }
  function pack(d:Draw,out:Float32Array,offset:number,id=d.id){
    const r=receivers.get(id)
    const prev=r?.source
    if(r?.hash&&(!prev||prev.color!==d.color||prev.metallic!==d.metallic||prev.mesh!==d.mesh||prev.yaw!==d.yaw||
      !sameVector(prev.p,d.p)||!sameVector(prev.s,d.s)||!sameVector(prev.rotation,d.rotation))){
      if(drawHash(id===d.id?d:{...d,id})!==r.hash)throw Error('Stale baked lighting for draw '+d.id)
      r.source={color:d.color,metallic:d.metallic,mesh:d.mesh,p:[...d.p],s:[...d.s],yaw:d.yaw,rotation:d.rotation&&[...d.rotation]}
    }
    out[offset]=r?.chart??(probes?-1:0)
    out[offset+1]=r?.uv??0
  }
  function checkScene<D extends Draw>(geometry:D[],scenery?:D[],key:(d:D)=>string=d=>d.id){
    const fixed=new Set(geometry.map(key))
    for(const d of scenery??[])fixed.add(key(d))
    for(const [id,r] of receivers)if(r.hash&&!fixed.has(id))
      throw Error('Missing fixed placement in baked scene '+id)
  }
  const coords={binding:50,resource:{buffer}}
  return {
    liveLights,pack,checkScene,coords,entries:[coords,{binding:51,resource:atlas.createView()}],
    bytes:buffer.size+pixels.byteLength,
    dispose(){atlas.destroy();buffer.destroy()}
  }
}
