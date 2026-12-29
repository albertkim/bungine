import {createAnimator,type Skeleton} from '@bungine/renderer/animation'
import {loadClipPack} from '@bungine/renderer/animation/clips'
import {loadMotionDatabase} from '@bungine/renderer/animation/matching'

export type Stance='standing'|'backpedal'|'crouch'
export type Role='idle'|'move'|'start'|'stop'|'cut'|'slope'|'transition'|'combo'
export const horizons=[.2,.4,.6]

export function loadLibrary(skeleton:Skeleton,bytes:Uint8Array,table:Uint8Array){
  const entries=loadClipPack(bytes,skeleton)
  const db=loadMotionDatabase(table,skeleton,entries.map(e=>e.clip),{indexed:true})
  const animator=createAnimator(skeleton)
  const clips=new Map(entries.map(({clip,metadata})=>{
    const {stance,family,role,speedTier}=metadata??{}
    const tag:Stance|undefined=stance==='standing'||stance==='crouch'||stance==='backpedal'?stance:undefined
    if(!tag&&family!=='combat'&&family!=='traversal')throw Error('Invalid take '+clip.name)
    const path=clip.tracks.find(t=>t.name==='root'&&t.path==='translation')
    const speeds=tag&&path?Float32Array.from(path.times,(_,i)=>{
      const j=Math.min(path.times.length-1,i+3),k=Math.min(i,j-1)
      return Math.hypot(path.values[j*3]-path.values[k*3],path.values[j*3+2]-path.values[k*3+2])/
        (path.times[j]-path.times[k])
    }):undefined
    return [clip.name,{
      clip,stance:tag,family,role:(role as Role|undefined)??'move',
      speedTier:(speedTier as string|undefined)??'any',
      bound:animator.bind(clip),speeds,ticks:Math.round(60*clip.duration)
    }]
  }))
  function required(name:string){
    const take=clips.get(name)
    if(!take)throw Error('Missing take '+name)
    return take
  }
  const idleTake=required('hub_idle')
  return {db,clips,required,idleTake}
}
export type Library=ReturnType<typeof loadLibrary>
export type Take=ReturnType<Library['required']>
