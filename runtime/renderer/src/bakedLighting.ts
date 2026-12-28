import type {Draw,V} from './api.ts'
import type {Mesh} from './mesh.ts'
import {validateLights,type LocalLight} from './lights.ts'

/** UV scale and offset to the centers of the first and last texels. */
export type Chart=[number,number,number,number]
export type BakedInstance={
  id:string,hash:string,mesh?:string,receive:'lightmap'|'probe'|'none',charts:Chart[]
}
export type BakedLighting={
  width:number,height:number
  /** Optional authoring revision for inputs outside the renderer. */
  sourceRevision?:string
  instances:BakedInstance[],meshes:Record<string,{uv2:number[],hash:string}>
  lights:Record<string,string>,direct:boolean
  probes?:{origin:V,step:V,counts:V,charts:Chart[]}
} & (
  | {version:1,occlusion?:never,pixels:Uint16Array<ArrayBuffer>}
  | {version:2,occlusion:'alpha',pixels:Uint16Array<ArrayBuffer>}
  | {version:2,occlusion:'r8',pixels:Uint8Array<ArrayBuffer>}
)

// Revision fingerprints catch stale content. They aren't security checks.
function fingerprint(bytes:Uint8Array,h=2166136261){
  for(let i=0;i<bytes.length;i++)h=Math.imul(h^bytes[i],16777619)
  return h>>>0
}
const encoder=new TextEncoder()
function revision(data:unknown){
  return fingerprint(encoder.encode(JSON.stringify(data,(_,v)=>typeof v==='number'?Math.round(v*1e6):v))).toString(16)
}
export function drawHash(d:Draw){
  return revision([d.id,d.mesh,d.p,d.s,d.rotation??d.yaw??0,d.color,d.metallic??0])
}
export function lightHash(l:LocalLight){
  const {mobility,reflectionIntensity,...baked}=validateLights([l])[0]
  return revision(baked)
}
export function meshHash(m:Mesh){
  let h=0
  for(const a of [m.vertices,...m.lods.map(l=>l.indices)])
    h=fingerprint(new Uint8Array(a.buffer,a.byteOffset,a.byteLength),h)
  return h.toString(16)
}

const magic=0x314c4742 // BGL1, little endian
const header=16
const validId=(s:string)=>typeof s==='string'&&s.trim().length>0
const vector=(v:V)=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite)
function charts(list:Chart[],count:number){
  return Array.isArray(list)&&list.length===count&&list.every(c=>Array.isArray(c)&&c.length===4&&
    c.every(n=>Number.isFinite(n)&&n>=0)&&c[0]+c[2]<=1&&c[1]+c[3]<=1)
}
export function validateBakedLighting(b:BakedLighting){
  const size=(n:number)=>Number.isInteger(n)&&n>0&&n<=4096
  const fail=()=>{throw Error('Invalid Bungine baked lighting data')}
  const standalone=b.occlusion==='r8'
  if(!(b.version===1&&b.occlusion===undefined||b.version===2&&(standalone||b.occlusion==='alpha'))||
    !size(b.width)||!size(b.height)||typeof b.direct!=='boolean'||
    !(b.pixels instanceof (standalone?Uint8Array:Uint16Array))||b.pixels.length!==(standalone?1:4)*b.width*b.height||
    !Array.isArray(b.instances)||!b.meshes||!b.lights)fail()
  if(b.sourceRevision!==undefined&&!validId(b.sourceRevision))fail()
  if(standalone&&(b.direct||Object.keys(b.lights).length))fail()
  const p=b.probes
  if(p&&(!vector(p.origin)||!vector(p.step)||!p.step.every(x=>x>0)||!vector(p.counts)||
    !p.counts.every(x=>size(x)&&x>=2)||p.counts[0]>b.width||p.counts[1]*p.counts[2]>b.height||!charts(p.charts,6)))fail()
  const ids=new Set<string>()
  for(const i of b.instances){
    if(!validId(i.id)||ids.has(i.id)||typeof i.hash!=='string'||!['none','probe','lightmap'].includes(i.receive)||
      !charts(i.charts,i.receive==='lightmap'?i.mesh?1:6:0)||i.receive==='probe'&&!p||
      i.receive==='lightmap'&&(!i.hash||i.mesh&&(!Object.hasOwn(b.meshes,i.mesh)||!b.meshes[i.mesh].uv2.length)))fail()
    ids.add(i.id)
  }
  for(const [id,m] of Object.entries(b.meshes))
    if(!validId(id)||!validId(m.hash)||!Array.isArray(m.uv2)||m.uv2.length%2||
      !m.uv2.every(x=>Number.isFinite(x)&&x>=0&&x<=1))fail()
  for(const [id,h] of Object.entries(b.lights))if(!validId(id)||!validId(h))fail()
}

export function encodeBakedLighting(data:BakedLighting):Uint8Array<ArrayBuffer>{
  validateBakedLighting(data)
  const {pixels,...manifest}=data
  const json=encoder.encode(JSON.stringify(manifest))
  const offset=header+Math.ceil(json.length/4)*4
  const out=new Uint8Array(offset+pixels.byteLength)
  const h=new Uint32Array(out.buffer,0,4)
  h[0]=magic
  h[1]=json.length
  out.set(json,header)
  out.set(new Uint8Array(pixels.buffer,pixels.byteOffset,pixels.byteLength),offset)
  h[2]=fingerprint(out.subarray(header))
  return out
}

/** The atlas aliases the input buffer. Keep it immutable for the renderer's lifetime. */
export function decodeBakedLighting(buffer:ArrayBuffer):BakedLighting{
  if(buffer.byteLength<header)throw Error('Truncated Bungine bake')
  const [tag,len,checksum]=new Uint32Array(buffer,0,4)
  const offset=header+Math.ceil(len/4)*4
  if(tag!==magic||offset>=buffer.byteLength||checksum!==fingerprint(new Uint8Array(buffer,header)))
    throw Error('Unsupported or damaged Bungine bake')
  const data=JSON.parse(new TextDecoder().decode(new Uint8Array(buffer,header,len)))
  data.pixels=data.occlusion==='r8'?new Uint8Array(buffer,offset):new Uint16Array(buffer,offset)
  validateBakedLighting(data)
  return data
}
