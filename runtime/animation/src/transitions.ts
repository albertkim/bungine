import {blend,copyPose,createPose,type Pose,type Skeleton} from './core.ts'
import type {Clip,createAnimator} from './clip.ts'

/** Inclusive window in normalized phase [0, 1]. Widths are distances from the marker. */
export function inPhaseWindow(phase:number,marker:number,before:number,after=before){
  const delta=phase-marker
  // Keep endpoints inclusive when subtracting phases across the seam.
  const early=before+Number.EPSILON,late=after+Number.EPSILON
  return delta>=-early&&delta<=late||delta+1<=late||delta-1>=-early
}

/** Resolve curve names once. Ties favour the last equally strong contact. */
export function createContactPhase(skeleton:Skeleton,markers:readonly {curve:string,phase:number}[]){
  if(!markers.length)throw Error('Expected at least one contact marker')
  const channels=markers.map(({curve,phase})=>{
    const index=skeleton.curves.indexOf(curve)
    if(index<0)throw Error('Unknown curve '+curve)
    if(!(phase>=0&&phase<=1))throw Error('Expected normalized contact phase')
    return {index,phase}
  })
  return (pose:Pose)=>{
    if(pose.skeleton!==skeleton)throw Error('Contact pose belongs to a different skeleton')
    let best=channels[0]
    for(let i=1;i<channels.length;i++){
      const next=channels[i]
      if(pose.curves[next.index]>=pose.curves[best.index])best=next
    }
    return best.phase
  }
}

/** Advance clocks, optionally cut at a selected time, then sample once per tick.
 * Synchronized entries share a cycle rate while preserving their initial phase offset. */
export function createCrossfade<T extends {clip:Clip}>(
  player:ReturnType<typeof createAnimator>,initial:T,
  {loop,synchronized}:{loop:(entry:T)=>boolean,synchronized?:(entry:T)=>boolean}
){
  const current=createPose(player.skeleton),outgoing=createPose(player.skeleton)
  let entry=initial,time=0,from=initial,fromTime=0,progress=1,frozen=false
  function reset(){
    entry=from=initial
    time=fromTime=0
    progress=1
    frozen=false
    player.sample(entry.clip,0,current)
  }
  reset()

  function cut(next:T,at:number,immediate=false){
    // Interruptions fade from the last composite pose, avoiding a chain of players.
    frozen=!immediate&&progress<1
    if(frozen)copyPose(current,outgoing)
    from=entry
    fromTime=time
    entry=next
    time=at
    progress=immediate?1:0
  }

  function advance(dt:number,rate:(entry:T)=>number){
    let step=dt*rate(entry)
    if(progress<1&&!frozen){
      const sourceStep=dt*rate(from)
      if(synchronized?.(from)&&synchronized(entry)){
        step+=(sourceStep*entry.clip.duration/from.clip.duration-step)*(1-progress)
        fromTime+=step*from.clip.duration/entry.clip.duration
      }else fromTime+=sourceStep
    }
    time+=step
    if(loop(entry)){
      time%=entry.clip.duration
      if(time<0)time+=entry.clip.duration
    }
  }

  function sample(dt:number,duration:number){
    player.sample(entry.clip,time,current,{loop:loop(entry)})
    if(progress<1){
      if(!frozen)player.sample(from.clip,fromTime,outgoing,{loop:loop(from)})
      progress=duration>0?Math.min(1,progress+dt/duration):1
      blend(outgoing,current,progress*progress*(3-2*progress),current)
    }
    return current
  }
  return {current,get entry(){return entry},get time(){return time},get progress(){return progress},
    reset,cut,advance,sample}
}
