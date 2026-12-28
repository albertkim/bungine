import {loadClipPack} from '@bungine/renderer/animation/clips'
import type {Clip} from '@bungine/renderer/animation'
import type {Style} from './motor.ts'
import {rig} from './rig.ts'

export type Stride={style?:Style,clip:Clip,role:'idle'|'gait'|'action',x:number,z:number,frames:number}
export const isLoop=(stride:Stride)=>stride.role!=='action'

export function unpack(bytes:Uint8Array):Stride[]{
  return loadClipPack(bytes,rig).map(({clip,metadata})=>{
    const {role,x,z,style}=metadata??{}
    if(role!=='idle'&&role!=='gait'&&role!=='action')throw Error('Invalid motion role: '+clip.name)
    if(typeof x!=='number'||typeof z!=='number'||!Number.isFinite(x)||!Number.isFinite(z))throw Error('Invalid stride velocity')
    if((role==='gait')!==(x!==0||z!==0))throw Error('Velocity does not match role: '+clip.name)
    if(style!==undefined&&style!=='athletic'&&style!=='heels')throw Error('Unknown motion style')
    return {style,clip,role,x,z,frames:clip.tracks[0].times.length}
  })
}
