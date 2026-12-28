import {createAnimator,type Clip,type Track} from '../../../runtime/animation/src/clip.ts'
import {createPose,type Pose,type Skeleton} from '../../../runtime/animation/src/core.ts'
import {createRetargeter,forwardKinematics,type Vec3} from '../../../runtime/animation/src/rig.ts'
import {rotate} from '../../../runtime/animation/src/math.ts'

type Pairs=readonly (readonly [string,string])[]
export type MirrorOptions={bones?:Pairs,curves?:Pairs,events?:Pairs}
export type Contact={
  bone:string
  curve:string
  offset?:Vec3
  /** Maximum world-space height and speed in metres and metres per second. */
  height?:number
  speed?:number
}
export type CookOptions={
  rate?:number
  target?:Skeleton
  /** Explicit source-to-target pairs can promote a nested joint to the motion root. */
  mapping?:Readonly<Record<string,string>>
  rootScale?:number
  mirror?:MirrorOptions
  contacts?:readonly Contact[]
}

function swaps(pairs:Pairs=[]){
  const map=new Map<string,string>()
  for(const [a,b] of pairs){
    if(a===b||map.has(a)||map.has(b))throw Error('Conflicting mirror pair '+a+', '+b)
    map.set(a,b)
    map.set(b,a)
  }
  return (name:string)=>map.get(name)??name
}

/** Reflect local channels across X=0 on a symmetric rig with mirrored local axes. */
export function mirrorClip(rig:Skeleton,clip:Clip,options:MirrorOptions={}):Clip{
  const bone=swaps(options.bones),curve=swaps(options.curves),event=swaps(options.events)
  createAnimator(rig).bind(clip)
  for(const pair of options.bones??[])for(const name of pair){
    const parent=rig.parents[rig.index(name)],other=rig.parents[rig.index(bone(name))]
    if((parent<0?-1:rig.index(bone(rig.names[parent])))!==other)throw Error('Asymmetric mirror hierarchy at '+name)
  }
  for(const pair of options.curves??[])for(const name of pair)if(!rig.curves.includes(name))throw Error('Unknown mirror curve '+name)
  const tracks=clip.tracks.map(track=>{
    const {name,path,values}=track
    if(path==='curve')return {...track,name:curve(name)}
    const out=values instanceof Float32Array?values.slice():Float64Array.from(values)
    if(path==='translation')for(let i=0;i<out.length;i+=3)out[i]*=-1
    if(path==='rotation')for(let i=0;i<out.length;i+=4){
      out[i+1]*=-1
      out[i+2]*=-1
    }
    return {...track,name:bone(name),values:out}
  })
  return {...clip,tracks,events:clip.events?.map(e=>({...e,name:event(e.name)}))}
}

function contacts(rig:Skeleton,samples:Pose[],times:Float64Array,settings:readonly Contact[]):Track[]{
  const world=samples.map(p=>forwardKinematics(p))
  return settings.map(({bone,curve,offset=[0,0,0],height=.045,speed=.55})=>{
    const index=rig.index(bone),local=Float32Array.from(offset)
    if(local.length!==3||!local.every(Number.isFinite)||!Number.isFinite(height)||!Number.isFinite(speed)||speed<0)
      throw Error('Invalid contact settings for '+bone)
    const points=world.map(p=>{
      const point=new Float32Array(3)
      rotate(point,0,p.rotations,index*4,local,0)
      for(let i=0;i<3;i++)point[i]=point[i]*p.scales[index*3]+p.translations[index*3+i]
      return point
    })
    function slow(i:number){
      const u=points[i],v=points[i+1]
      return Math.hypot(v[0]-u[0],v[1]-u[1],v[2]-u[2])<=speed*(times[i+1]-times[i])
    }
    const values=Float32Array.from(times,(_,i)=>Number(points[i][1]<=height&&
      (i===0||slow(i-1))&&(i===times.length-1||slow(i))))
    return {name:curve,path:'curve',times,values}
  })
}

// Scene or armature nodes may sit above a glTF character's motion root.
// Promote only explicit pairs and retain the ancestors' scale and orientation.
function transferTo(source:Skeleton,target:Skeleton,mapping:CookOptions['mapping']={},rootScale=1){
  const apply=createRetargeter(source,target,{mapping,rootScale})
  const nested:{from:number,to:number}[]=[]
  for(const [to,name] of target.names.entries()){
    if(target.parents[to]!==-1)continue
    const pair=Object.entries(mapping).find(([,dst])=>dst===name)
    if(!pair&&Object.hasOwn(mapping,name))continue
    const from=source.names.indexOf(pair?pair[0]:name)
    if(from<0||source.parents[from]===-1)continue
    if(!pair)throw Error('Explicitly map the nested source joint to motion root '+name)
    nested.push({from,to})
  }
  if(!nested.length)return apply
  const rest=forwardKinematics(source.rest),world=createPose(source)
  return (pose:Pose)=>{
    const out=apply(pose)
    forwardKinematics(pose,world)
    for(const {from,to} of nested)for(let i=0;i<3;i++){
      const k=from*3+i
      out.translations[to*3+i]+=rootScale*(world.translations[k]-rest.translations[k])
    }
    return out
  }
}

/** Sample both endpoints at a uniform rate. Target rigs use the runtime's
 * rest-relative retargeter. Contact curves replace named channels after mirroring. */
export function cookClip(source:Skeleton,clip:Clip,options:CookOptions={}):Clip{
  const {target=source,rate=60,mapping,rootScale,mirror,contacts:plants=[]}=options
  const bound=createAnimator(source).bind(clip),steps=Math.ceil(clip.duration*rate)
  if(!Number.isSafeInteger(steps)||steps<1)throw Error('Invalid clip sample rate')
  const times=Float64Array.from({length:steps+1},(_,i)=>i===steps?clip.duration:i*clip.duration/steps)
  const transfer=source!==target||mapping?transferTo(source,target,mapping,rootScale):null
  const scratch=createPose(source)
  const samples=Array.from(times,t=>transfer?transfer(bound.sample(t,scratch)):bound.sample(t))
  if(!transfer&&rootScale!==undefined){
    if(!Number.isFinite(rootScale)||rootScale<0)throw new RangeError('Invalid root scale')
    const rest=source.rest.translations
    source.parents.forEach((parent,i)=>{
      if(parent!==-1)return
      for(const p of samples)for(let k=i*3;k<i*3+3;k++)
        p.translations[k]=rest[k]+rootScale*(p.translations[k]-rest[k])
    })
  }
  const tracks:Track[]=[]
  function channel(path:Track['path'],field:'translations'|'rotations'|'scales'|'curves',index:number,width:number){
    const offset=index*width,name=(path==='curve'?target.curves:target.names)[index]
    if(!samples.some(p=>p[field].subarray(offset,offset+width).some((v,i)=>v!==target.rest[field][offset+i])))return
    const values=new Float32Array(times.length*width)
    samples.forEach((p,i)=>values.set(p[field].subarray(offset,offset+width),i*width))
    const interpolation=!transfer||path==='curve'?clip.tracks.find(t=>t.name===name&&t.path===path)?.interpolation:'linear'
    tracks.push({name,path,times,values,interpolation})
  }
  target.names.forEach((_,i)=>{
    channel('translation','translations',i,3)
    channel('rotation','rotations',i,4)
    channel('scale','scales',i,3)
  })
  target.curves.forEach((_,i)=>channel('curve','curves',i,1))
  let result:Clip={...clip,tracks}
  if(mirror)result=mirrorClip(target,result,mirror)
  if(plants.length){
    const animator=createAnimator(target).bind(result)
    const poses=mirror?Array.from(times,t=>animator.sample(t)):samples
    const keep=result.tracks.filter(t=>t.path!=='curve'||!plants.some(p=>p.curve===t.name))
    result={...result,tracks:[...keep,...contacts(target,poses,times,plants)]}
  }
  createAnimator(target).bind(result)
  return result
}
