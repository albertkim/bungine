import {blend as blendPose,checkOutput,copyPose,createPose,layer,type BoneMask,type Pose,type Skeleton} from './core.ts'
import {createInertializer} from './inertialization.ts'

export type MixerChannelSpec={
  mask?:BoneMask
  transition?:'inertial'|'crossfade'|'none'
  duration?:number
  space?:'local'|'model'
  additiveFrom?:Pose
  curves?:boolean
}

export type MixerApplyOptions={
  weight?:number
  space?:'local'|'model'
  curves?:boolean
  mask?:BoneMask
  additiveFrom?:Pose
}

export type PoseMixer<K extends string=string>={
  /** Trigger a smooth transition on one channel toward `target` (inertialized or crossfaded). */
  transition(channel:K,target:Pose,options?:{duration?:number}):void
  /** Advance one channel by `dt` and compose it onto `pose` in place (returns `pose`). */
  apply(channel:K,pose:Pose,target:Pose,dt:number,options?:MixerApplyOptions):Pose
  /** Sample one channel's smoothed output directly into `out` without layering onto another pose. */
  sample(channel:K,target:Pose,dt:number,out?:Pose):Pose
  /** Reset one channel or all channels. */
  reset(channel?:K):void
}

type ChannelRuntime={
  spec:MixerChannelSpec
  inertial?:ReturnType<typeof createInertializer>
  from:Pose
  out:Pose
  fadeTime:number
  fadeDuration:number
}

/** Unified, declarative pose blend and transition layer with independent per-channel histories.
 * Centralizes inertialization, crossfades, masked layering, and additive overlays under one API
 * while leaving clip selection and gameplay state machines owned by the game. */
export function createPoseMixer<K extends string>(
  skeleton:Skeleton,
  specs:Record<K,MixerChannelSpec>
):PoseMixer<K>{
  const channels=new Map<K,ChannelRuntime>()
  for(const key of Object.keys(specs) as K[]){
    const spec=specs[key]
    const kind=spec.transition??'inertial'
    channels.set(key,{
      spec,
      inertial:kind==='inertial'?createInertializer(skeleton,{duration:spec.duration??.18}):undefined,
      from:createPose(skeleton),
      out:createPose(skeleton),
      fadeTime:0,
      fadeDuration:0,
    })
  }

  function get(channel:K){
    const ch=channels.get(channel)
    if(!ch)throw Error(`Unknown mixer channel: ${channel}`)
    return ch
  }

  function transition(channel:K,target:Pose,options?:{duration?:number}){
    checkOutput(skeleton,target)
    const ch=get(channel)
    const duration=options?.duration??ch.spec.duration??.18
    if(ch.inertial){
      ch.inertial.transition(target,duration)
    }else if(ch.spec.transition==='crossfade'){
      copyPose(ch.out,ch.from)
      ch.fadeTime=0
      ch.fadeDuration=Math.max(0,duration)
    }
  }

  function sample(channel:K,target:Pose,dt:number,out?:Pose):Pose{
    checkOutput(skeleton,target)
    const ch=get(channel)
    const dest=out??ch.out
    if(ch.inertial){
      ch.inertial.update(target,dt,ch.out)
    }else if(ch.spec.transition==='crossfade'&&ch.fadeDuration>0){
      ch.fadeTime=Math.min(ch.fadeDuration,ch.fadeTime+dt)
      const alpha=ch.fadeTime/ch.fadeDuration
      const smooth=alpha*alpha*(3-2*alpha)
      blendPose(ch.from,target,smooth,ch.out)
      if(ch.fadeTime>=ch.fadeDuration)ch.fadeDuration=0
    }else{
      copyPose(target,ch.out)
    }
    if(dest!==ch.out)copyPose(ch.out,dest)
    return dest
  }

  function apply(channel:K,pose:Pose,target:Pose,dt:number,options?:MixerApplyOptions):Pose{
    checkOutput(skeleton,pose)
    const ch=get(channel)
    const sampled=sample(channel,target,dt)
    const weight=options?.weight??1
    if(weight<=0)return pose
    const mask=options?.mask??ch.spec.mask
    const space=options?.space??ch.spec.space??'local'
    const curves=options?.curves??ch.spec.curves
    const additiveFrom=options?.additiveFrom??ch.spec.additiveFrom
    if(!mask&&!additiveFrom&&weight>=1&&space==='local'){
      copyPose(sampled,pose)
      if(curves===true)pose.curves.set(target.curves)
      return pose
    }
    return layer(pose,sampled,{mask,weight,space,additiveFrom,curves},pose)
  }

  function reset(channel?:K){
    if(channel!==undefined){
      const ch=get(channel)
      ch.inertial?.reset()
      ch.fadeTime=ch.fadeDuration=0
      return
    }
    for(const ch of channels.values()){
      ch.inertial?.reset()
      ch.fadeTime=ch.fadeDuration=0
    }
  }

  return {transition,apply,sample,reset}
}
