import {createAnimator,type Clip,type Track} from './clip.ts'
import {normalizeRotation,type Skeleton} from './core.ts'
import {rigSignature} from './features.ts'

export type ClipEntry={clip:Clip,metadata?:Readonly<Record<string,unknown>>}

// BCP1 stores little-endian numeric arrays in order, sharing time grids within a clip.
// JSON contains only descriptors, events and application metadata.
type ArraySpec={length:number,precision:16|32|64}
type PackedTrack=Omit<Track,'times'|'values'>&{grid:number,values:ArraySpec}
export type ClipPackHeader={
  rig:string
  entries:(Omit<Clip,'tracks'>&{metadata?:ClipEntry['metadata'],grids:ArraySpec[],tracks:PackedTrack[]})[]
}

export function loadClipPack(bytes:Uint8Array,rig:Skeleton):ClipEntry[]{
  const view=new DataView(bytes.buffer,bytes.byteOffset,bytes.length)
  if(bytes.length<8||view.getUint32(0)!==0x42435031)throw Error('Expected BCP1 clip pack')
  const length=view.getUint32(4,true)
  let offset=8+length
  if(offset>bytes.length)throw Error('Truncated clip pack')
  const header:ClipPackHeader=JSON.parse(new TextDecoder('utf-8',{fatal:true}).decode(bytes.subarray(8,offset)))
  if(header?.rig!==rigSignature(rig))throw Error('Clip pack rig mismatch')
  if(!Array.isArray(header.entries)||!header.entries.length)throw Error('Missing clip entries')
  function read({length,precision}:ArraySpec,rotation=false){
    const stride=precision/8
    const supported=precision===32||precision===64||precision===16&&rotation&&length%4===0
    if(!supported||!Number.isSafeInteger(length)||length<=0||offset+stride*length>bytes.length)
      throw Error('Invalid packed clip array')
    if(precision===16){
      const out=new Float32Array(length)
      for(let i=0;i<length;i++,offset+=2)out[i]=view.getInt16(offset,true)/32767
      for(let i=0;i<length;i+=4)normalizeRotation(out,i)
      return out
    }
    const out=precision===32?new Float32Array(length):new Float64Array(length)
    for(let i=0;i<length;i++,offset+=stride)out[i]=precision===32?view.getFloat32(offset,true):view.getFloat64(offset,true)
    return out
  }
  const animator=createAnimator(rig),names=new Set<string>()
  const entries=header.entries.map(({name,duration,events,metadata,grids,tracks})=>{
    if(!name?.trim()||names.has(name))throw Error('Missing or duplicate clip name: '+name)
    names.add(name)
    if(metadata!==undefined&&(!metadata||typeof metadata!=='object'||Array.isArray(metadata)))throw Error('Invalid clip metadata')
    if(events!==undefined&&(!Array.isArray(events)||events.some(e=>!Number.isFinite(e?.time))))throw Error('Invalid clip events')
    const times=grids.map(g=>read(g))
    const clip:Clip={name,duration,events,tracks:tracks.map(({grid,name,path,interpolation,values})=>{
      if(!Number.isInteger(grid)||!times[grid])throw Error('Invalid clip time grid')
      return {name,path,interpolation,times:times[grid],values:read(values,path==='rotation')}
    })}
    animator.bind(clip)
    return {clip,metadata}
  })
  if(offset!==bytes.length)throw Error('Unexpected trailing clip data')
  return entries
}
