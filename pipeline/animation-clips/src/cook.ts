import {Quaternion,Vector3} from 'three'
import {applyJointLimits} from '../../../runtime/animation/src/limits.ts'
import {createAnimator,type Clip,type Track} from '../../../runtime/animation/src/clip.ts'
import {createPose,type Pose,type Skeleton} from '../../../runtime/animation/src/core.ts'
import {createRetargeter,forwardKinematics,solveTwoBoneIK,type Vec3} from '../../../runtime/animation/src/rig.ts'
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
  const tracks=poseTracks(target,samples,times,clip.tracks,!!transfer)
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

type Probe={bone:string,offset:Vec3,label?:string}
export type GroundFoot={
  name:string,curve:string,hip:string,knee:string,ankle:string,toe:string
  /** Heel, ball, toe in the respective bone's local coordinates. */
  probes:readonly [Probe,Probe,Probe]
}
export type GroundConstraint={pelvis:string,feet:readonly [GroundFoot,GroundFoot]}

/** Native samples include both endpoints. Optional Y=0 ground constraints refine only changed intervals. */
export function clipFromPoses(skeleton:Skeleton,name:string,poses:readonly Pose[],fps:number,
  {events,ground}:Pick<Clip,'events'> & {ground?:GroundConstraint}={}):Clip{
  if(poses.length<2||!(fps>0&&Number.isFinite(fps)))throw Error('Expected two or more poses and a positive finite fps')
  if(poses.some(p=>p.skeleton!==skeleton))throw Error('Mismatched pose skeleton')
  const times=Float64Array.from(poses,(_,i)=>i/fps)
  const clip={name,duration:times[times.length-1],tracks:poseTracks(skeleton,poses,times),events}
  const player=createAnimator(skeleton).bind(clip)
  if(ground)clip.tracks=refineGround(skeleton,ground,poses,fps,player.sample,clip.tracks)
  return clip
}

function poseTracks(target:Skeleton,samples:readonly Pose[],times:Float64Array,source?:readonly Track[],transfer=false){
  const tracks:Track[]=[]
  function channel(path:Track['path'],field:'translations'|'rotations'|'scales'|'curves',index:number,width:number){
    const offset=index*width,name=(path==='curve'?target.curves:target.names)[index]
    const rest=target.rest[field].subarray(offset,offset+width)
    if(!samples.some(p=>{
      const key=p[field].subarray(offset,offset+width)
      return key.some((v,i)=>v!==rest[i])&&(path!=='rotation'||key.some((v,i)=>v!==-rest[i]))
    }))return
    const values=new Float32Array(times.length*width)
    samples.forEach((p,i)=>values.set(p[field].subarray(offset,offset+width),i*width))
    const interpolation=transfer&&path!=='curve'?'linear':source?.find(t=>t.name===name&&t.path===path)?.interpolation
    tracks.push({name,path,times,values,interpolation})
  }
  target.names.forEach((_,i)=>{
    channel('translation','translations',i,3)
    channel('rotation','rotations',i,4)
    channel('scale','scales',i,3)
  })
  target.curves.forEach((_,i)=>channel('curve','curves',i,1))
  return tracks
}

const pos=(p:Pose,j:number)=>new Vector3().fromArray(p.translations,j*3)
const rot=(p:Pose,j:number)=>new Quaternion().fromArray(p.rotations,j*4).normalize()

export function bindGround(skeleton:Skeleton,{pelvis,feet}:GroundConstraint){
  const legs=feet.map(foot=>{
    const {curve,probes}=foot
    const channel=skeleton.curves.indexOf(curve)
    if(channel<0)throw Error('Unknown contact curve '+curve)
    const [hip,knee,ankle,toe]=[foot.hip,foot.knee,foot.ankle,foot.toe].map(name=>skeleton.index(name))
    const points=probes.map(p=>({bone:skeleton.index(p.bone),v:new Vector3(...p.offset)}))
    const sole=(pose:Pose)=>points.map(({bone,v})=>v.clone().applyQuaternion(rot(pose,bone)).add(pos(pose,bone)))
    const length=pos(skeleton.rest,knee).length()+pos(skeleton.rest,ankle).length()
    return {hip,knee,ankle,toe,sole,length,curve,channel}
  })
  if(legs[0].channel===legs[1].channel)throw Error('Expected distinct contact curves')
  const y=3*skeleton.index(pelvis)+1
  // Recheck the articulated sole after limit projection. Local IK can exhaust its reach.
  function clearFloor(pose:Pose,model:Pose,floor?:(x:number,z:number)=>number){
    const lowest=Math.min(...legs.flatMap(l=>l.sole(model).map(v=>v.y-(floor?floor(v.x,v.z):0))))
    if(lowest<0)pose.translations[y]+=.00035-lowest
    return lowest<0
  }
  return {legs,clearFloor}
}

type FootSample={sole:Vector3[],plant:boolean,foot:Quaternion,tip:Quaternion,ankle:Vector3}

function contactEdges(start:FootSample[],end:FootSample[]){
  // Only interpolate the contact ramp where the native state changes. Holding
  // for half a frame regardless of speed can snap a landing knee straight.
  let exchange=start.every((a,i)=>a.plant!==end[i].plant)
    && start[0].plant!==start[1].plant
  let transfer=.5
  if(exchange){
    const departing=start[0].plant?0:1
    const lift=Math.min(...end[departing].sole.map(x=>x.y))
    const drop=Math.min(...start[1-departing].sole.map(x=>x.y))
    // Fast crossovers can contain flight entirely between two model keys.
    if(lift>.025&&drop>.025)exchange=false
    if(lift>.035&&drop<.006)transfer=.25
    if(drop>.035&&lift<.006)transfer=.75
  }
  return start.map((a,i)=>{
    const b=end[i]
    if(a.plant===b.plant)return null
    const [stance,free]=a.plant?[a,b]:[b,a]
    const h=Math.min(...stance.sole.map(x=>x.y))
    const j=stance.sole.findIndex(x=>x.y===h)
    const distance=stance.sole[j].distanceTo(free.sole[j])
    const rise=Math.max(0,Math.min(...free.sole.map(x=>x.y))-h)
    // Estimate release/arrival from measured sole travel. Preserve continuous
    // support when the weight passes directly from one foot to the other.
    const reach=Math.min(.45,.006/Math.max(.0001,rise),.009/Math.max(.0001,distance))
    if(exchange)return transfer+(a.plant ? .035 : -.035)
    return a.plant?reach:1-reach
  })
}

type GroundLeg=ReturnType<typeof bindGround>['legs'][number]

function rollToReach(origin:Vector3,length:number,target:Vector3,orientation:Quaternion,sole:Vector3[],angularStep:number){
  const reach=target.distanceTo(origin)
  if(reach<=length-.001)return
  // Carry toe-off (or heel strike) around the fixed shoe contact point.
  const axis=new Vector3(1,0,0).applyQuaternion(orientation)
  const anchor=sole[0].y<=sole[2].y?sole[0]:sole[2]
  const direction=anchor===sole[0]?-1:1
  const d=target.clone().sub(anchor)
  const around=(angle:number)=>d.clone().applyAxisAngle(axis,angle*direction).add(anchor)
  // Limit subframe roll to the observed angular pace around the transition.
  let hi=direction<0 ? .075 : Math.min(.145,.066+.34*angularStep),lo=0
  for(let pass=0;pass<9;pass++){
    const angle=(hi+lo)/2
    if(around(angle).distanceTo(origin)>length-.001)lo=angle
    else hi=angle
  }
  const test=around(hi)
  if(test.distanceTo(origin)<reach){
    target.copy(test)
    orientation.premultiply(new Quaternion().setFromAxisAngle(axis,direction*hi))
  }
}

// Reapply the desired world orientation after each IK pass. A projected ankle
// may need a different knee pole, then a small correction at the lowest probe.
function placeShoe(p:Pose,model:Pose,{hip,knee,ankle,sole}:GroundLeg,pole:Vector3,
  target:Vector3,orientation:Quaternion,held?:FootSample){
  for(let pass=0;pass<4;pass++){
    solveTwoBoneIK(p,[hip,knee,ankle],target.toArray(),{pole:pole.toArray(),limits:true})
    forwardKinematics(p,model)
    rot(model,knee).invert().multiply(orientation).normalize().toArray(p.rotations,4*ankle)
    applyJointLimits(p,{bones:[ankle],soft:false})
    forwardKinematics(p,model)
    const contact=sole(model)
    const y=Math.min(...contact.map(v=>v.y))
    if(held&&pass<2){
      const achieved=rot(model,ankle)
      const error=orientation.clone().multiply(achieved.invert())
      const axis=target.clone().sub(pos(model,hip)).normalize()
      const twist=2*Math.atan2(error.x*axis.x+error.y*axis.y+error.z*axis.z,error.w)
      if(Math.abs(twist)>.001){
        pole.sub(pos(model,hip)).applyAxisAngle(axis,twist).add(pos(model,hip))
        continue
      }
    }
    if(held && pass<3){
      const anchor=contact.findIndex(v=>v.y===y)
      const e=held.sole[anchor].clone().sub(contact[anchor])
      e.y=Math.min(.00145,held.sole[anchor].y)-y
      if(e.length()>.001){
        target.addScaledVector(e,.68)
        continue
      }
    }
    if(y>.00015)break
    target.y+=.00062-y
  }
}

function refineShoe(p:Pose,model:Pose,leg:GroundLeg,a:FootSample,b:FootSample,t:number,held:boolean){
  const {hip,knee,ankle,toe,length}=leg
  const actual=leg.sole(model)
  const low=Math.min(...actual.map(v=>v.y))
  const pole=pos(model,knee),target=pos(model,ankle),orientation=rot(model,ankle)
  if(held){
    // At a contact edge keep the nearest plant until the measured release.
    const stance=a.plant?a:b
    const origin=pos(model,hip)
    const axis=target.clone().sub(origin).normalize()
    const lateral=new Vector3(1,0,0).applyQuaternion(rot(model,hip))
    pole.copy(origin).add(axis.cross(lateral))
    orientation.copy(stance.foot)
    stance.tip.toArray(p.rotations,4*toe)
    target.copy(stance.ankle)
    rollToReach(origin,length,target,orientation,stance.sole,a.foot.angleTo(b.foot))
    placeShoe(p,model,leg,pole,target,orientation,stance)
    return
  }
  if(a.plant&&b.plant){
    // Interpolate the active probe in world space, favouring the ball at a swivel.
    const sole=a.sole.map((v,j)=>v.clone().lerp(b.sole[j],t))
    const h=Math.min(...sole.map(v=>v.y))
    const j=sole[1].y<h+.0005?1:sole.findIndex(v=>v.y===h)
    const delta=sole[j].sub(actual[j])
    delta.y=Math.min(h,.00145)-low
    if(delta.length()<.00016)return
    target.add(delta)
  }else{
    if(low>.0006)return
    target.y+=.0006-low
  }
  placeShoe(p,model,leg,pole,target,orientation)
}

// Interpolating local rotations bends the sole trajectory into the floor.
// Reconstruct it in world space and insert subkeys only where projection matters.
function refineGround(skeleton:Skeleton,ground:GroundConstraint,poses:readonly Pose[],fps:number,
  sample:(time:number)=>Pose,tracks:Track[]){
  const {legs,clearFloor}=bindGround(skeleton,ground)
  const native=poses.map(p=>{
    const world=forwardKinematics(p)
    return legs.map(({sole,ankle,toe,channel})=>({
      sole:sole(world),plant:p.curves[channel]>.5,foot:rot(world,ankle),tip:rot(p,toe),ankle:pos(world,ankle)
    }))
  })
  const corrected=new Map<string,Set<number>>()
  function mark(id:string,frame:number){
    if(!corrected.has(id))corrected.set(id,new Set())
    corrected.get(id)!.add(frame)
  }
  const result:Pose[]=[]
  const dense=8 // 30 Hz native samples give 60, 120 and 240 Hz reconstruction.
  for(let f=0;f<poses.length-1;f++){
    result.push(poses[f])
    const edges=contactEdges(native[f],native[f+1])
    for(let sub=1;sub<dense;sub++){
      const t=sub/dense
      const p=sample((f+t)/fps)
      const before=p.rotations.slice()
      applyJointLimits(p,{soft:false})
      const model=forwardKinematics(p)
      for(const [i,leg] of legs.entries()){
        const {channel,curve}=leg
        const a=native[f][i],b=native[f+1][i]
        const edge=edges[i]
        if(edge!==null){
          const x=poses[f].curves[channel],y=poses[f+1].curves[channel]
          p.curves[channel]=t<=edge?x+(.5-x)*t/edge:.5+(y-.5)*(t-edge)/(1-edge)
          mark('curve:'+curve,f)
        }
        const held=edge!==null && p.curves[channel]>.5
        refineShoe(p,model,leg,a,b,t,held)
      }
      if(clearFloor(p,model))mark('translation:'+ground.pelvis,f)
      for(let j=0;j<before.length;j++){
        if(Math.abs(before[j]-p.rotations[j])>1e-8)mark('rotation:'+skeleton.names[j>>2],f)
      }
      result.push(p)
    }
  }
  result.push(poses[poses.length-1])
  const allTimes=Float64Array.from(result,(_,i)=>i/dense/fps)
  // Equal grids share storage in the pack. The original pose objects supply every native key.
  const grids=new Map<string,Float64Array>()
  const originals=new Map(tracks.map(track=>[track.path+':'+track.name,track]))
  for(const track of poseTracks(skeleton,result,allTimes)){
    const id=track.path+':'+track.name
    const active=corrected.get(id)
    if(!active)continue
    const indices=Array.from(allTimes.keys()).filter(i=>i%dense===0||active.has(Math.floor(i/dense)))
    const key=indices.join(',')
    let times=grids.get(key)
    if(!times){
      times=Float64Array.from(indices,i=>allTimes[i])
      grids.set(key,times)
    }
    const width=track.values.length/allTimes.length
    const values=new Float32Array(width*indices.length)
    indices.forEach((i,j)=>{
      for(let k=0;k<width;k++)values[width*j+k]=track.values[width*i+k]
    })
    originals.set(id,{...track,times,values})
  }
  return [...originals.values()]
}
