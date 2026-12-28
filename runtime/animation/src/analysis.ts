import {copyPose,createPose,type Pose,type Skeleton} from './core.ts'
import {multiply,rotate} from './math.ts'
import {forwardKinematics,type Vec3} from './rig.ts'

type Rotation=readonly [number,number,number,number]
type GroundGroup={name:string,probes:readonly {bone:string,offset:Vec3}[]}
export type MotionAnalysisOptions={
  bones:readonly string[]
  root:string
  contacts?:readonly GroundGroup[]
  floor?:number|((x:number,z:number)=>number)
  maxAngularAcceleration?:number
  maxRootAcceleration?:number
  contactHeight?:number
  maxContactSpeed?:number
  maxSkimDistance?:number
  supportGrace?:number
}
export type MotionAnalysisFrame={
  position?:Vec3
  rotation?:Rotation
  expectSupport?:boolean
  /** Declared group names, recorded independently of observed support. */
  planted?:ReadonlySet<string>
}
export type MotionStage={
  contacts:MotionContact[]
  unsupported:number
  joints:Record<string,{
    position:Vec3
    rotation:Rotation
    worldRotation:Rotation
    angularVelocity:Vec3|null
    angularAcceleration:Vec3|null
  }>
  rootAcceleration:Vec3|null
}
export type MotionContact={
  name:string
  clearance:number
  skim:number
  speed:number
  supported:boolean
  planted?:boolean
  probes:{position:Vec3,clearance:number,speed:number}[]
}
export type MotionEvent={name:string,kind:'touchdown'|'liftoff'}
export type MotionIssue={
  kind:'angular-acceleration'|'root-acceleration'|'skim'|'unsupported'
  bone:string
  value:number
  limit:number
  unit:'rad/s²'|'m/s²'|'m'|'s'
  stage?:string
  stages?:Record<string,number>
}
export type MotionAnalysisSample={
  stages:Record<string,MotionStage>
  contacts:MotionContact[]
  events:MotionEvent[]
  issues:MotionIssue[]
}

function rate(a:Vec3,b:Vec3,dt:number):Vec3{
  return [(b[0]-a[0])/dt,(b[1]-a[1])/dt,(b[2]-a[2])/dt]
}

function contactGroup(rig:Skeleton,{name,probes}:GroundGroup,
  height:number,maxSpeed:number){
  if(!name.trim()||!probes.length)throw Error('Expected a named group with ground probes')
  const points=probes.map(({bone,offset})=>{
    if(offset.length!==3||!offset.every(Number.isFinite))throw Error('Invalid ground probe: '+bone)
    return {index:rig.index(bone),offset:Float32Array.from(offset)}
  })
  return function measure(previous:MotionContact|undefined,point:(index:number,offset:Float32Array)=>Vec3,floor:(x:number,z:number)=>number,
    dt:number,world:MotionAnalysisFrame):MotionContact{
    let clearance=Infinity,speed=Infinity,nearestSpeed=0,travel=Infinity
    const probes=points.map(({index,offset},i)=>{
      const position=point(index,offset),[x,y,z]=position,gap=y-floor(x,z)
      if(!Number.isFinite(gap))throw Error('Invalid ground clearance: '+name)
      const last=previous?.probes[i]
      const step=last?Math.hypot(x-last.position[0],z-last.position[2]):0
      const horizontal=step/dt
      if(gap<clearance){clearance=gap;nearestSpeed=horizontal}
      if(Math.abs(gap)<=height){
        speed=Math.min(speed,horizontal)
        // Count only travel by the same probe inside the ground band on both ticks.
        if(last&&Math.abs(last.clearance)<=height)travel=Math.min(travel,step)
      }
      return {position,clearance:gap,speed:horizontal}
    })
    const supported=speed<=maxSpeed
    const skim=!supported&&travel<Infinity?(previous?.skim??0)+travel:0
    return {name,clearance,skim,speed:speed===Infinity?nearestSpeed:speed,supported,planted:world.planted?.has(name),probes}
  }
}

/** Capture each intermediate pose before it is overwritten. sample closes the tick in a common world frame.
 * Treat the returned measurements as immutable. The next tick uses them to estimate derivatives.
 */
export function createMotionAnalysis(rig:Skeleton,options:MotionAnalysisOptions){
  const {root,contacts=[],floor=0,maxAngularAcceleration=400,maxRootAcceleration=30,
    contactHeight=.04,maxContactSpeed=.55,maxSkimDistance=.04,supportGrace=.08}=options
  for(const limit of [maxAngularAcceleration,maxRootAcceleration,contactHeight,maxContactSpeed,maxSkimDistance,supportGrace]){
    if(!(Number.isFinite(limit)&&limit>=0))throw Error('Expected a finite nonnegative motion threshold')
  }
  if(new Set(contacts.map(c=>c.name)).size!==contacts.length)throw Error('Duplicate contact group')
  const ground=typeof floor==='function'?floor:()=>floor
  const groups=contacts.map(c=>contactGroup(rig,c,contactHeight,maxContactSpeed))
  const bones=Array.from(new Set([root,...options.bones]),name=>({name,index:rig.index(name)}))
  const model=createPose(rig),v=new Float32Array(3),orientation=new Float32Array(4)
  const from=new Float32Array(4),delta=new Float32Array(4)
  const worldQ=new Float32Array(4)
  const pending=new Map<string,Pose>()
  const buffers:Pose[]=[]
  type History={stage:MotionStage,velocity:Vec3|null}
  let previous=new Map<string,History>(),lastDt=0,stable=false
  function reset(){
    previous.clear()
    pending.clear()
    stable=false
    lastDt=0
  }
  function stage(name:string,pose:Pose){
    if(!name.trim()||name==='final'||pending.has(name))throw Error('Invalid or duplicate motion stage: '+name)
    pending.set(name,copyPose(pose,buffers[pending.size]??=createPose(rig)))
  }
  function sample(pose:Pose,dt:number,world:MotionAnalysisFrame={}):MotionAnalysisSample{
    if(pose.skeleton!==rig||!(dt>0&&Number.isFinite(dt)))throw Error('Invalid motion sample')
    const {position=[0,0,0],rotation}=world
    if(position.length!==3||!position.every(Number.isFinite))throw Error('Invalid world position')
    if(rotation){
      if(rotation.length!==4||!(Math.abs(Math.hypot(...rotation)-1)<.001))throw Error('Invalid world rotation')
      orientation.set(rotation)
    }
    function point(index:number,offset?:Float32Array):Vec3{
      const i=3*index
      if(offset){
        rotate(v,0,model.rotations,index*4,offset,0)
        for(let j=0;j<3;j++)v[j]=model.translations[i+j]+model.scales[i]*v[j]
      }else for(let j=0;j<3;j++)v[j]=model.translations[i+j]
      if(rotation)rotate(v,0,orientation,0,v,0)
      return [v[0]+position[0],v[1]+position[1],v[2]+position[2]]
    }
    const out:MotionAnalysisSample={stages:Object.create(null),contacts:[],events:[],issues:[]}
    const current=new Map<string,History>()
    // Adjacent interval velocities are centred half an interval from the shared pose.
    const elapsed=(lastDt+dt)/2
    pending.set('final',pose)
    for(const [label,input] of pending){
      forwardKinematics(input,model)
      const last=previous.get(label),q=input.rotations
      const joints:MotionStage['joints']=Object.create(null)
      for(const {name,index} of bones){
        const i=4*index,prior=last?.stage.joints[name]
        let angularVelocity:Vec3|null=null,angularAcceleration:Vec3|null=null
        if(prior){
          from.set(prior.rotation)
          multiply(delta,0,from,0,q,i,true)
          // The shorter arc is ambiguous at a half turn within Float32 precision.
          // Continue the previous spin there, breaking ties identically for q and -q.
          const [x,y,z,w]=delta,s=Math.hypot(x,y,z)
          const spin=prior.angularVelocity
          const axis=spin&&x*spin[0]+y*spin[1]+z*spin[2]
          const sign=Math.sign(Math.abs(w)>1e-7?w:axis||x||y||z)
          const scale=s?2*sign*Math.atan2(s,Math.abs(w))/(s*dt):0
          angularVelocity=[x*scale,y*scale,z*scale]
          if(prior.angularVelocity)angularAcceleration=rate(prior.angularVelocity,angularVelocity,elapsed)
        }
        if(rotation)multiply(worldQ,0,orientation,0,model.rotations,i)
        const w=rotation?worldQ:model.rotations,k=rotation?0:i
        joints[name]={position:point(index),rotation:[q[i],q[i+1],q[i+2],q[i+3]],
          worldRotation:[w[k],w[k+1],w[k+2],w[k+3]],angularVelocity,angularAcceleration}
      }
      const velocity=last?rate(last.stage.joints[root].position,joints[root].position,dt):null
      const rootAcceleration=last?.velocity&&velocity?rate(last.velocity,velocity,elapsed):null
      const measured=groups.map((measure,i)=>measure(last?.stage.contacts[i],point,ground,dt,world))
      const unsupported=world.expectSupport&&groups.length&&!measured.some(c=>c.supported)
        ?(last?.stage.unsupported??0)+dt:0
      const stage={joints,rootAcceleration,contacts:measured,unsupported}
      out.stages[label]=stage
      current.set(label,{stage,velocity})
    }
    pending.clear()
    // A disappearing pass can move a discontinuity into the next pass's output.
    // Keep the measurements, but don't attribute it across a changing pipeline.
    const labels=Array.from(current.keys())
    const sameStages=previous.size===current.size&&Array.from(previous.keys()).every((name,i)=>labels[i]===name)
    const comparable=stable&&sameStages&&current.size>1
    stable=sameStages
    const priorContacts=previous.get('final')?.stage.contacts
    previous=current
    lastDt=dt
    function check(bone:string,kind:MotionIssue['kind'],unit:MotionIssue['unit'],limit:number,
      read:(stage:MotionStage)=>number|null){
      const value=read(out.stages.final)
      if(value===null||value<=limit)return
      const stages:Record<string,number>=Object.create(null)
      let prior=0,increase=0,source:string|undefined
      let complete=comparable
      for(const [label,{stage}] of current){
        const magnitude=read(stage)
        if(magnitude===null){complete=false;continue}
        if(magnitude-prior>increase){increase=magnitude-prior;source=label}
        stages[label]=prior=magnitude
      }
      out.issues.push({kind,bone,value,limit,unit,stage:complete?source:undefined,stages})
    }
    const magnitude=(v:Vec3|null)=>v&&Math.hypot(...v)
    for(const {name} of bones)check(name,'angular-acceleration','rad/s²',maxAngularAcceleration,
      s=>magnitude(s.joints[name].angularAcceleration))
    check(root,'root-acceleration','m/s²',maxRootAcceleration,s=>magnitude(s.rootAcceleration))
    out.contacts=out.stages.final.contacts
    for(const [i,{name,supported}] of out.contacts.entries()){
      if(priorContacts&&supported!==priorContacts[i].supported)out.events.push({name,kind:supported?'touchdown':'liftoff'})
      check(name,'skim','m',maxSkimDistance,s=>s.contacts[i].skim)
    }
    check(root,'unsupported','s',supportGrace,s=>s.unsupported)
    return out
  }
  return {stage,sample,reset}
}
