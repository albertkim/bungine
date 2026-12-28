import {blend,copyPose,createPose,type Pose,type Skeleton} from './core.ts'
import type {Clip,createAnimator} from './clip.ts'
import {wrap} from './root.ts'

type GaitEvent=(name:string,kind:'strike'|'lift',phase:number)=>void

/** Offsets mark strikes in cycle units. Each limb reports progress through its current stance or swing.
 * Reset samples silently. Advance reports crossings in (previous, next], breaking ties in schedule order. */
export function createGaitClock(schedule:readonly {name:string,offset:number,stance:number}[]){
  if(!schedule.length)throw Error('Expected at least one limb')
  const crossings:{name:string,kind:'strike'|'lift',at:number}[]=[]
  function add(name:string,kind:'strike'|'lift',at:number){
    // A wrapped lift can differ from a simultaneous strike by a rounding error.
    const tie=crossings.find(event=>Math.abs(event.at-at)<=Number.EPSILON)
    const time=tie?.at??at
    crossings.push({name,kind,at:time})
    return time
  }
  const steps=schedule.map(({name,offset,stance})=>{
    if(!name.trim()||!(offset>=0&&offset<1&&stance>0&&stance<1))throw Error('Invalid gait limb '+name)
    if(crossings.some(event=>event.name===name))throw Error('Duplicate gait limb '+name)
    const strike=add(name,'strike',offset),lift=add(name,'lift',wrap(offset+stance,1))
    return {strike,lift,stance}
  })
  crossings.sort((a,b)=>a.at-b.at)
  const limbs=schedule.map(({name})=>({name,contact:false,phase:0,progress:0}))
  let phase=0,error=0,boundary=0
  function sample(next:number){
    // cycle rejects nonfinite and unsafe loop counts before any state changes.
    const local=wrap(next,1),epsilon=Number.EPSILON*Math.max(1,Math.abs(next))
    // Use exactly the same rounded boundary for sampling and event delivery.
    boundary=next+epsilon
    phase=next
    const cycle=Math.floor(boundary)
    for(let i=0;i<steps.length;i++){
      const {strike,lift,stance}=steps[i],limb=limbs[i]
      const struck=cycle+strike<=boundary,lifted=cycle+lift<=boundary
      limb.contact=strike<lift?struck&&!lifted:struck||!lifted
      let t=local-strike
      if(t<0)t++
      if(limb.contact&&t>=stance)t=0
      if(!limb.contact&&t<stance)t=stance
      limb.phase=t
      limb.progress=limb.contact?t/stance:(t-stance)/(1-stance)
    }
  }
  function reset(at=0){
    sample(at)
    error=0
  }
  function advance(cycles:number,onEvent?:GaitEvent){
    if(!(cycles>=0&&Number.isFinite(cycles)))throw Error('Expected finite nonnegative cycles')
    if(!cycles)return
    // Carry lost low bits so repeated fractional steps still reach the seam.
    const from=boundary,previous=phase,step=cycles-error,next=previous+step
    sample(next)
    error=(next-previous)-step
    if(!onEvent)return
    const to=boundary
    for(let c=Math.floor(from);c<=to&&c<Number.MAX_SAFE_INTEGER;c++){
      for(let i=0;i<crossings.length;i++){
        const {name,kind,at}=crossings[i],time=c+at
        if(time>from&&time<=to)onEvent(name,kind,Math.min(time,next))
      }
    }
  }
  function advanceDistance(distance:number,strideLength:number,onEvent?:GaitEvent){
    if(!(distance>=0&&Number.isFinite(distance)))throw Error('Expected finite nonnegative distance')
    if(!(strideLength>0&&Number.isFinite(strideLength)))throw Error('Expected finite positive stride length')
    advance(distance/strideLength,onEvent)
  }
  reset()
  return {get phase(){return phase},limbs:limbs as readonly Readonly<typeof limbs[number]>[],reset,advance,advanceDistance}
}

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
