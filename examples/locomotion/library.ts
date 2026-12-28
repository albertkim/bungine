import {loadClipPack} from '@bungine/renderer/animation/clips'
import type {Clip} from '@bungine/renderer/animation'
import {rig} from './rig.ts'

export type Stride={clip:Clip,x:number,z:number,frames:number}
export const isLoop=(stride:Stride)=>stride.clip.name==='Ready'||stride.x!==0||stride.z!==0

export function unpack(bytes:Uint8Array):Stride[]{
  return loadClipPack(bytes,rig).map(({clip,metadata})=>{
    const {x,z}=metadata??{}
    if(typeof x!=='number'||typeof z!=='number'||!Number.isFinite(x)||!Number.isFinite(z))throw Error('Invalid stride velocity')
    return {clip,x,z,frames:clip.tracks[0].times.length}
  })
}
