import {createPose,copyPose,type Pose,type Skeleton} from './core.ts'
import type {Clip} from './clip.ts'
import {forwardKinematics} from './rig.ts'
import type {Group} from './scoring.ts'

export type MotionSchema={
  /** Dedicated motion root. Restore its rest translation and rotation before comparing limbs. */
  root?:string
  positions?:readonly string[]
  velocities?:readonly string[]
  curves?:readonly string[]
  horizons?:readonly number[]
  facing?:boolean
  /** Weight vertical displacement in metres separately from the XZ trajectory. */
  elevation?:boolean
}
export type TrajectoryPoint={horizon:number,position:ArrayLike<number>,facing?:ArrayLike<number>}
export type MotionInput={pose:Pose,previous?:Pose,dt?:number,trajectory?:readonly TrajectoryPoint[]}
export type MotionHeader={
  schema:MotionSchema
  rig:string
  clips:{name:string,signature:string,loop:boolean,steps:number}[]
}

// Content revisions detect stale cooks. Feed array values directly so typed and plain tracks agree.
function revision(){
  let hash=2166136261
  const view=new DataView(new ArrayBuffer(8))
  function add(word:number){hash=Math.imul(hash^word,16777619)}
  function label(value:string){
    add(value.length)
    for(let i=0;i<value.length;i++)add(value.charCodeAt(i))
  }
  function numbers(values:ArrayLike<number>){
    add(values.length)
    for(let i=0;i<values.length;i++){
      view.setFloat64(0,values[i],true)
      add(view.getUint32(0,true))
      add(view.getUint32(4,true))
    }
  }
  return {label,numbers,id:()=>(hash>>>0).toString(16)}
}
export function rigSignature(s:Skeleton){
  const r=revision()
  s.names.forEach(r.label)
  s.curves.forEach(r.label)
  for(const a of [s.parents,s.rest.translations,s.rest.rotations,s.rest.scales,s.rest.curves])r.numbers(a)
  return r.id()
}
export function clipSignature(clip:Clip){
  const r=revision()
  r.label(clip.name)
  r.numbers([clip.duration])
  for(const t of clip.tracks){
    r.label(t.name)
    r.label(t.path)
    r.label(t.interpolation??'linear')
    r.numbers(t.times)
    r.numbers(t.values)
  }
  return r.id()
}

export function motionRange(schema:MotionSchema,duration:number,loop:boolean,steps:number){
  if(!Number.isSafeInteger(steps)||steps<=0||!Number.isFinite(duration)||duration<=0)throw Error('Invalid motion sampling interval')
  const step=duration/steps
  const first=!loop&&schema.velocities?.length?1:0
  const horizon=schema.horizons?.at(-1)??0
  const tolerance=4*Number.EPSILON*duration
  const end=Math.min(duration,duration-horizon+tolerance)
  const last=loop?steps-1:Math.min(steps,Math.floor((duration-horizon+tolerance)/step))
  const count=last-first+1
  if(count<=0||!(step>0))throw Error('Clip too short for motion features')
  const timeAt=(i:number)=>i===steps?duration:i*step
  return {step,first,count,timeAt,contains:(time:number)=>time>=timeAt(first)&&time<=end}
}

function names(list:readonly string[]){
  if(!Array.isArray(list)||new Set(list).size!==list.length||list.some(n=>typeof n!=='string'||!n.trim()))
    throw Error('Expected unique motion channel names')
  return list
}

/** The cooker and live query use the same ordering, reference frame and backward difference. */
export function compileFeatures(skeleton:Skeleton,schema:MotionSchema){
  const {positions=[],velocities=[],curves=[],horizons=[],facing=false,elevation=false}=schema
  const root=schema.root===undefined?-1:skeleton.index(schema.root)
  if(root>=0&&skeleton.parents[root]!==-1)throw Error('Motion root must be parentless')
  if(!Array.isArray(horizons)||horizons.some((h,i)=>!Number.isFinite(h)||h<=(horizons[i-1]??0))||
     typeof facing!=='boolean'||typeof elevation!=='boolean'||((facing||elevation)&&!horizons.length))
    throw Error('Expected increasing positive trajectory horizons')
  const pos=names(positions).map(n=>3*skeleton.index(n))
  const vel=names(velocities).map(n=>3*skeleton.index(n))
  const channels=names(curves).map(name=>{
    const index=skeleton.curves.indexOf(name)
    if(index<0)throw Error('Unknown motion curve '+name)
    return index
  })
  const groups:Group[]=[]
  let stride=0
  function group(name:string,size:number,raw=false){
    const start=stride
    stride+=size
    if(size)groups.push({name,start,end:stride,raw})
    return start
  }
  const path=group('trajectory',(elevation?2:3)*horizons.length)
  const rise=group('elevation',elevation?horizons.length:0,true)
  const heading=group('facing',facing?2*horizons.length:0)
  const scalar=group('curves',channels.length,true)
  const position=group('positions',3*pos.length)
  const velocity=group('velocities',3*vel.length)
  if(!stride)throw Error('Empty motion schema')
  const current=createPose(skeleton),past=vel.length?createPose(skeleton):undefined
  function model(p:Pose,out:Pose){
    if(root<0)return forwardKinematics(p,out).translations
    copyPose(p,out)
    for(let i=0;i<3;i++)out.translations[3*root+i]=skeleton.rest.translations[3*root+i]
    for(let i=0;i<4;i++)out.rotations[4*root+i]=skeleton.rest.rotations[4*root+i]
    return forwardKinematics(out,out).translations
  }
  function pack({pose,previous,dt,trajectory}:MotionInput,out:Float32Array,offset:number){
    if(pose.skeleton!==skeleton||previous&&previous.skeleton!==skeleton)throw Error('Motion rig mismatch')
    if((trajectory?.length??0)!==horizons.length)throw Error('Trajectory length mismatch')
    for(let i=0;i<horizons.length;i++){
      const point=trajectory![i]
      if(point.horizon!==horizons[i]||point.position.length!==3)throw Error('Expected XYZ at horizon '+horizons[i])
      if(elevation){
        out[offset+path+2*i]=point.position[0]
        out[offset+path+2*i+1]=point.position[2]
        out[offset+rise+i]=point.position[1]
      }else out.set(point.position,offset+path+3*i)
      if(facing){
        const f=point.facing
        if(!f||f.length!==2)throw Error('Expected XZ facing')
        const n=Math.hypot(f[0],f[1])
        if(!(n>1e-8)||!Number.isFinite(n))throw Error('Invalid facing direction')
        out[offset+heading+2*i]=f[0]/n
        out[offset+heading+2*i+1]=f[1]/n
      }
    }
    for(let i=0;i<channels.length;i++)out[offset+scalar+i]=pose.curves[channels[i]]
    if(pos.length||past){
      const a=model(pose,current)
      for(let i=0;i<pos.length;i++)for(let k=0;k<3;k++)out[offset+position+i*3+k]=a[pos[i]+k]
      if(past){
        if(!previous||dt===undefined||!Number.isFinite(dt)||dt<=0)throw Error('Expected previous pose and positive dt')
        const b=model(previous,past)
        for(let i=0;i<vel.length;i++)for(let k=0;k<3;k++)out[offset+velocity+i*3+k]=(a[vel[i]+k]-b[vel[i]+k])/dt
      }
    }
    for(let i=offset;i<offset+stride;i++)if(!Number.isFinite(out[i]))throw Error('Nonfinite motion feature')
  }
  return {stride,groups,pack}
}
