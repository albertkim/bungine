import {loadClipPack,type ClipEntry,type ClipPackHeader} from '../../../runtime/animation/src/clips.ts'
import {normalizeRotation,type Skeleton} from '../../../runtime/animation/src/core.ts'
import {rigSignature} from '../../../runtime/animation/src/features.ts'

export {readGltfClips} from './gltf.ts'
export {clipFromPoses,cookClip,mirrorClip,type CookOptions,type MirrorOptions,type Contact,type GroundConstraint,type GroundFoot} from './cook.ts'
export * from './soma.ts'
export * from './audit.ts'
export type {ClipEntry}

export type ClipPackOptions={
  /** Write only these joints' rotation keys as signed normalized 16-bit XYZW. */
  quantizeRotations?:ReadonlySet<string>
}

/** Events and metadata must contain JSON data. Lossless unless explicitly quantized. */
export function buildClipPack(rig:Skeleton,entries:readonly ClipEntry[],{quantizeRotations}:ClipPackOptions={}):Uint8Array<ArrayBuffer>{
  for(const name of quantizeRotations??[])rig.index(name)
  const arrays:{data:ArrayLike<number>,precision:16|32|64}[]=[]
  let size=0
  function store(data:ArrayLike<number>,quantize=false){
    const precision=quantize?16:data instanceof Float32Array?32:64
    if(quantize){
      const normalized=Float32Array.from(data)
      for(let i=0;i<normalized.length;i+=4)normalizeRotation(normalized,i)
      data=normalized
    }
    size+=data.length*precision/8
    arrays.push({data,precision})
    return {length:data.length,precision} as const
  }
  const header:ClipPackHeader={rig:rigSignature(rig),entries:entries.map(({clip,metadata})=>{
    const {name,duration,events,tracks}=clip
    const grids=[...new Set(tracks.map(t=>t.times))]
    return {name,duration,events,metadata,grids:grids.map(g=>store(g)),
      tracks:tracks.map(({name,path,interpolation,times,values})=>({
        name,path,interpolation,grid:grids.indexOf(times),values:store(values,path==='rotation'&&quantizeRotations?.has(name))
      }))}
  })}
  const json=new TextEncoder().encode(JSON.stringify(header,(_,v)=>{
    if(typeof v==='number'&&!Number.isFinite(v))throw Error('Nonfinite clip metadata')
    return v
  }))
  let offset=8+json.length
  const bytes=new Uint8Array(offset+size),view=new DataView(bytes.buffer)
  view.setUint32(0,0x42435031)
  view.setUint32(4,json.length,true)
  bytes.set(json,8)
  for(const {data:a,precision} of arrays){
    if(precision===16)for(let i=0;i<a.length;i++,offset+=2)view.setInt16(offset,Math.round(a[i]*32767),true)
    else if(precision===32)for(let i=0;i<a.length;i++,offset+=4)view.setFloat32(offset,a[i],true)
    else for(let i=0;i<a.length;i++,offset+=8)view.setFloat64(offset,a[i],true)
  }
  loadClipPack(bytes,rig)
  return bytes
}
