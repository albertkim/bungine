import {createAnimator,type Skeleton} from '@bungine/renderer/animation'
import {loadClipPack} from '@bungine/renderer/animation/clips'
import {loadMotionDatabase} from '@bungine/renderer/animation/matching'

export type Stance='standing'|'backpedal'|'crouch'
export const horizons=[.2,.4,.6]

export function loadLibrary(skeleton:Skeleton,bytes:Uint8Array,table:Uint8Array){
  const entries=loadClipPack(bytes,skeleton)
  const db=loadMotionDatabase(table,skeleton,entries.map(e=>e.clip),{indexed:true})
  const animator=createAnimator(skeleton)
  const clips=new Map(entries.map(({clip,metadata})=>{
    const {stance,family}=metadata??{}
    const tag:Stance|undefined=stance==='standing'||stance==='crouch'||stance==='backpedal'?stance:undefined
    if(!tag&&family!=='combat'&&family!=='traversal')throw Error('Invalid take '+clip.name)
    return [clip.name,{clip,stance:tag,family,bound:animator.bind(clip),ticks:Math.round(60*clip.duration)}]
  }))
  function required(name:string){
    const take=clips.get(name)
    if(!take)throw Error('Missing take '+name)
    return take
  }
  return {db,clips,required}
}
export type Library=ReturnType<typeof loadLibrary>
export type Take=ReturnType<Library['required']>
