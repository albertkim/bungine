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
    // A trajectory can look like a walk over 600 ms while the first
    // sample is still a standstill. Index local pace once for moving cuts.
    const path=clip.tracks.find(t=>t.name==='root'&&t.path==='translation')
    const speeds=tag&&path?Float32Array.from(path.times,(_,i)=>{
      const j=Math.min(path.times.length-1,i+3),k=Math.min(i,j-1)
      return Math.hypot(path.values[j*3]-path.values[k*3],path.values[j*3+2]-path.values[k*3+2])/
        (path.times[j]-path.times[k])
    }):undefined
    return [clip.name,{clip,stance:tag,family,bound:animator.bind(clip),speeds,ticks:Math.round(60*clip.duration)}]
  }))
  const standing=entries.find(e=>e.clip.name==='standing')?.metadata
  const strides=standing?.strides as {start:number,end:number,speed:number}[]|undefined
  if(!strides?.length)throw Error('Missing standing strides')
  const stops=standing?.stops as {time:number,speed:number}[]|undefined
  if(!stops?.length)throw Error('Missing standing brake windows')
  function required(name:string){
    const take=clips.get(name)
    if(!take)throw Error('Missing take '+name)
    return take
  }
  return {db,clips,required,stops,strides}
}
export type Library=ReturnType<typeof loadLibrary>
export type Take=ReturnType<Library['required']>
