import {createAnimator,type Clip} from './clip.ts'
import {copyPose,createPose,type Pose,type Skeleton} from './core.ts'
import {forwardKinematics,type Vec3} from './rig.ts'
import {rotate} from './math.ts'
import {inspectJointLimits} from './limits.ts'
import {createMotionAnalysis,type MotionAnalysisFrame,type MotionAnalysisOptions} from './analysis.ts'
export * from './analysis.ts'
export * from './coordination.ts'

export type Diagnostic={
  kind:'joint-limit'|'invalid'|'joint-speed'|'slide'|'penetration'|'drift'|'loop-angle'|'loop-distance'|'rapid-cut'
  bone:string
  axis?:string
  frame:number
  value:number
  limit:number
}
export type DiagnosticOptions={
  contacts?:readonly {bone:string,curve?:string,offset?:Vec3}[]
  floor?:number|((x:number,z:number)=>number)
  /** Continuous measurements, including samples below the warning threshold. */
  measure?:(kind:'joint-speed'|'slide'|'drift'|'penetration',bone:string,value:number)=>void
  maxSpeed?:number
  maxSlide?:number
  maxPenetration?:number
  minCutInterval?:number
}
export type DiagnosticFrame={
  /** Model-to-world transform, necessary for in-place clips on a moving actor. */
  position?:Vec3
  rotation?:readonly [number,number,number,number]
  /** Expected contact point in world space, e.g. on a moving platform. */
  targets?:ReadonlyMap<string,Vec3>
  /** Explicit stance overrides clip curves when the controller owns contact. */
  planted?:ReadonlySet<string>
  cut?:boolean
}
function angle(a:Float32Array,b:Float32Array,i:number){
  let same=0,opposite=0
  for(let j=i;j<i+4;j++){
    same+=(a[j]-b[j])**2
    opposite+=(a[j]+b[j])**2
  }
  return 4*Math.asin(Math.min(1,Math.sqrt(Math.min(same,opposite))*.5))
}
function tolerance(n:number){
  if(!Number.isFinite(n)||n<0)throw Error('Expected a finite nonnegative diagnostic threshold')
  return n
}

/** One pose stream. Emits findings synchronously and retains no frame history beyond the previous rotation and each anchor. */
export function createPoseMonitor(rig:Skeleton,emit:(issue:Diagnostic)=>void,options:DiagnosticOptions={}){
  const {floor,maxSpeed=24,maxSlide=.02,maxPenetration=.01,minCutInterval=.1}=options
  for(const v of [maxSpeed,maxSlide,maxPenetration,minCutInterval])tolerance(v)
  if(floor!==undefined&&typeof floor!=='function'&&!Number.isFinite(floor))throw Error('Invalid floor height')
  const probes=(options.contacts??[]).map(({bone,curve,offset=[0,0,0]})=>{
    const channel=curve===undefined?-1:rig.curves.indexOf(curve)
    if((curve!==undefined&&channel<0)||offset.length!==3||!offset.every(Number.isFinite))throw Error('Invalid contact probe: '+bone)
    return {bone,index:rig.index(bone),channel,offset:Float32Array.from(offset),anchor:new Float32Array(3),active:false}
  })
  const model=createPose(rig),previous=new Float32Array(rig.names.length*4)
  const point=new Float32Array(3),rotation=new Float32Array(4)
  let frame=0,hasPrevious=false,sinceCut=Infinity
  function reset(){
    frame=0;hasPrevious=false;sinceCut=Infinity
    for(const p of probes)p.active=false
  }
  function check(kind:'joint-speed'|'slide'|'drift'|'penetration',bone:string,value:number,limit:number){
    options.measure?.(kind,bone,value)
    if(value>limit)emit({kind,bone,frame,value,limit})
  }
  function sample(pose:Pose,dt:number,world:DiagnosticFrame={}){
    if(pose.skeleton!==rig||!(dt>0&&Number.isFinite(dt)))throw Error('Invalid diagnostic sample')
    const q=pose.rotations,t=pose.translations,s=pose.scales
    let invalid=false
    for(let j=0;j<rig.names.length;j++){
      const i=j*4,k=j*3,n=Math.hypot(q[i],q[i+1],q[i+2],q[i+3])
      if(!(Math.abs(n-1)<.001&&Number.isFinite(t[k]+t[k+1]+t[k+2])&&Number.isFinite(s[k])&&s[k]>0&&s[k]===s[k+1]&&s[k]===s[k+2])){
        invalid=true
        emit({kind:'invalid',bone:rig.names[j],frame,value:n,limit:1})
      }else if(hasPrevious)check('joint-speed',rig.names[j],angle(q,previous,i)/dt,maxSpeed)
    }
    for(let i=0;i<pose.curves.length;i++)if(!Number.isFinite(pose.curves[i])){
      invalid=true
      emit({kind:'invalid',bone:rig.curves[i],frame,value:pose.curves[i],limit:0})
    }
    if(invalid){
      hasPrevious=false
      for(const p of probes)p.active=false
      frame++;return
    }
    sinceCut+=dt
    if(world.cut){
      if(sinceCut<minCutInterval)emit({kind:'rapid-cut',bone:rig.names[0],frame,value:sinceCut,limit:minCutInterval})
      sinceCut=0
    }
    inspectJointLimits(pose,(bone,value,limit,axis)=>emit({kind:'joint-limit',bone,frame,value,limit,axis}))
    previous.set(q);hasPrevious=true
    if(probes.length)forwardKinematics(pose,model)
    if(world.rotation)rotation.set(world.rotation)
    for(const p of probes){
      const k=p.index*3
      rotate(point,0,model.rotations,p.index*4,p.offset,0)
      for(let i=0;i<3;i++)point[i]=model.translations[k+i]+model.scales[k]*point[i]
      if(world.rotation)rotate(point,0,rotation,0,point,0)
      if(world.position)for(let i=0;i<3;i++)point[i]+=world.position[i]
      if(floor!==undefined){
        const y=typeof floor==='function'?floor(point[0],point[2]):floor
        if(!Number.isFinite(y))throw Error('Invalid sampled floor height')
        check('penetration',p.bone,Math.max(0,y-point[1]),maxPenetration)
      }
      const active=world.targets?.has(p.bone)||(world.planted?.has(p.bone)??(p.channel>=0&&pose.curves[p.channel]>.5))
      if(active){
        if(!p.active)p.anchor.set(point)
        const target=world.targets?.get(p.bone),ref=target??p.anchor
        check(target?'drift':'slide',p.bone,Math.hypot(point[0]-ref[0],point[1]-ref[1],point[2]-ref[2]),maxSlide)
      }
      p.active=active
    }
    frame++
  }
  return {reset,sample}
}

function* clipSamples(rig:Skeleton,clip:Clip,fps=60){
  if(!(fps>0&&Number.isFinite(fps)))throw Error('Invalid sample rate')
  const bound=createAnimator(rig).bind(clip)
  const count=Math.max(1,Math.ceil(clip.duration*fps)),dt=clip.duration/count
  if(!Number.isSafeInteger(count))throw Error('Invalid diagnostic sample count')
  const pose=createPose(rig)
  for(let i=0;i<=count;i++){
    const time=i===count?clip.duration:i*dt
    bound.sample(time,pose,{loop:false})
    yield {frame:i,time,dt,pose}
  }
}

/** Stream measurements at evenly spaced samples, including both clip endpoints. */
export function* analyzeClipMotion(rig:Skeleton,clip:Clip,options:MotionAnalysisOptions & {
  fps?:number,placement?:(time:number)=>MotionAnalysisFrame
}){
  const analysis=createMotionAnalysis(rig,options)
  for(const {frame,time,dt,pose} of clipSamples(rig,clip,options.fps)){
    yield {frame,time,...analysis.sample(pose,dt,options.placement?.(time))}
  }
}

export function analyzeClip(rig:Skeleton,clip:Clip,options:DiagnosticOptions & {
  fps?:number,loop?:boolean,root?:string,maxLoopAngle?:number,maxLoopDistance?:number,
  placement?:(time:number)=>DiagnosticFrame
}={}):Diagnostic[]{
  const {loop=false,root,maxLoopAngle=.05,maxLoopDistance=.01}=options
  tolerance(maxLoopAngle);tolerance(maxLoopDistance)
  const result:Diagnostic[]=[],monitor=createPoseMonitor(rig,d=>result.push(d),options)
  const first=loop?createPose(rig):null
  for(const {frame,time,dt,pose} of clipSamples(rig,clip,options.fps)){
    monitor.sample(pose,dt,options.placement?.(time))
    if(first&&frame===0)copyPose(pose,first)
    if(first&&time===clip.duration)rig.names.forEach((bone,i)=>{
      if(bone===root)return
      const value=angle(first.rotations,pose.rotations,4*i)
      if(value>maxLoopAngle)result.push({kind:'loop-angle',frame,bone,value,limit:maxLoopAngle})
      const a=first.translations,b=pose.translations,k=i*3
      const distance=Math.hypot(a[k]-b[k],a[k+1]-b[k+1],a[k+2]-b[k+2])
      if(distance>maxLoopDistance)result.push({kind:'loop-distance',frame,bone,value:distance,limit:maxLoopDistance})
    })
  }
  return result
}
