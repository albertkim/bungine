import type {Clip,Track} from '@bungine/renderer/animation'
import {rig} from './rig.ts'

export type Stride={clip:Clip,x:number,z:number,frames:number}
export const isLoop=(stride:Stride)=>stride.clip.name==='Ready'||stride.x!==0||stride.z!==0

// Each row contains hip XYZ, 30 local XYZW rotations, and two foot contacts.
// Fingers are posed against the current prop in the example.
export function unpack(bytes:Uint8Array):Stride[]{
  const length=new DataView(bytes.buffer,bytes.byteOffset).getUint32(0,true)
  const header:{name:string,frames:number,x:number,z:number,duration:number}[]=
    JSON.parse(new TextDecoder().decode(bytes.subarray(4,4+length)))
  const rows=new Float32Array(bytes.buffer,bytes.byteOffset+4+Math.ceil(length/4)*4)
  let offset=0
  return header.map(({name,frames,duration,x,z})=>{
    const times=Array.from({length:frames},(_,i)=>i===frames-1?duration:i*duration/(frames-1))
    const tracks:Track[]=[]
    function channel(name:string,path:Track['path'],start:number,width:number){
      const values=new Float32Array(frames*width)
      for(let i=0;i<frames;i++)for(let j=0;j<width;j++)values[i*width+j]=rows[offset+125*i+start+j]
      tracks.push({name,path,times,values})
    }
    channel('Hips','translation',0,3)
    for(let i=0;i<30;i++)channel(rig.names[i],'rotation',3+4*i,4)
    channel('leftPlant','curve',123,1)
    channel('rightPlant','curve',124,1)
    offset+=125*frames
    return {clip:{name,duration,tracks},x,z,frames}
  })
}
