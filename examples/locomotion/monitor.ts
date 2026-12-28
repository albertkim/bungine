import {createPoseMonitor,type Diagnostic} from '@bungine/renderer/animation/diagnostics'
import type {Vec3} from '@bungine/renderer/animation'
import {dt,ground,type Motor,type Style} from './motor.ts'
import {rig,sides} from './rig.ts'
import type {createPlayback} from './playback.ts'
import type {ObserveReach} from './posture.ts'
import {sole,heelSole} from './feet.ts'

// Both the live inspector and the offline replay observe the final, constrained pose.
export function createLabMonitor(emit?:((issue:Diagnostic)=>void),style:Style='athletic'){
  const planted=new Set<string>(),targets=new Map<string,Vec3>()
  let previousCuts:number|undefined
  let spikes=0,rapid=0,invalid=0,limits=0
  const maxima={slide:0,drift:0,penetration:0,residual:0,overflow:0}
  const readings:Record<string,number>={}
  function record(kind:keyof typeof maxima,bone:string,value:number){
    maxima[kind]=Math.max(maxima[kind],value)
    const key='Contacts / '+bone+' '+kind+' (mm)'
    readings[key]=Math.max(readings[key]??0,value*1000)
  }
  const monitor=createPoseMonitor(rig,issue=>{
    if(issue.kind==='joint-speed')spikes++
    if(issue.kind==='rapid-cut')rapid++
    if(issue.kind==='invalid')invalid++
    if(issue.kind==='joint-limit')limits++
    emit?.(issue)
  },{
    floor:ground,
    contacts:sides.flatMap(side=>[
      ...(style==='heels'?heelSole:sole).map(([toe,y,z])=>({bone:side+(toe?'ToeBase':'Foot'),offset:[0,y,z] as Vec3})),
      {bone:side+'Hand'}
    ]),
    measure(kind,bone,value){if(kind!=='joint-speed')record(kind,bone,value)}
  })
  const observe:ObserveReach=(bone,solve)=>{
    // solve.target is the requested wrist after subtracting the socket's palm offset.
    targets.set(bone,solve.target)
    record('overflow',bone,solve.overflow)
    record('residual',bone,solve.residual)
  }
  function begin(){
    targets.clear()
    planted.clear()
    for(const key in readings)delete readings[key]
    return observe
  }
  function sample(playback:ReturnType<typeof createPlayback>,m:Motor){
    const {x,y,z,yaw}=m,c=Math.cos(yaw),s=Math.sin(yaw)
    for(const [bone,[a,b,d]] of targets)targets.set(bone,[x+c*a+s*d,y+b,z-s*a+c*d])
    // Ignore the underlying gait during flight. The toe stays put during heel lift.
    if(m.grounded)for(const [i,side] of sides.entries()){
      if(playback.planted(i)&&playback.pose.curves[i]>=.8)planted.add(side+'ToeBase')
    }
    const cuts=playback.stats().Cuts
    monitor.sample(playback.pose,dt,{position:[x,y,z],rotation:[0,Math.sin(yaw/2),0,Math.cos(yaw/2)],
      planted,targets,cut:previousCuts!==undefined&&cuts!==previousCuts})
    previousCuts=cuts
    return readings
  }
  function reset(){
    monitor.reset()
    previousCuts=undefined
    spikes=rapid=invalid=limits=0
    for(const key of Object.keys(maxima) as (keyof typeof maxima)[])maxima[key]=0
    begin()
  }
  const mm=(x:number)=>Math.round(x*1000)
  return {begin,sample,reset,stats:()=>({
    'Speed spikes':spikes,'Rapid cuts':rapid,'Invalid poses':invalid,'Limit errors':limits,
    'Peak slide (mm)':mm(maxima.slide),'Wrist drift (mm)':mm(maxima.drift),
    'Floor depth (mm)':mm(maxima.penetration),'IK error (mm)':mm(maxima.residual),'Overreach (mm)':mm(maxima.overflow)
  })}
}
