import {Euler,Quaternion,Vector3} from 'three'
import {bindGround,type GroundConstraint,type GroundFoot} from './cook.ts'
import {createPose,type Pose,type Skeleton} from '../../../runtime/animation/src/core.ts'
import {composeBone,forwardKinematics,solveTwoBoneIK,type Vec3} from '../../../runtime/animation/src/rig.ts'
import {applyJointLimits} from '../../../runtime/animation/src/limits.ts'

type SwingOffset={side:Side,frame:number,radius:number,offset:Vec3}
type Trace={
  recipe:{segments:readonly Record<string,unknown>[]}
  cleanup:{contact_options:Record<string,unknown>,path_options:Record<string,unknown>,post:unknown[],
    swingOffsets?:Record<string,SwingOffset[]>}
  rawContacts:[number,number,number,number][]
}
export type SomaTake=Trace & {
  first:number,last:number,loop:boolean,allowAirborne:boolean,snapStartStance:boolean,snapEndStance:boolean
  cycleDelta:Vec3|null
  root:Vec3[],path:Vec3[],rotations:number[][][],contacts:[number,number][]
}
export type SomaSource={
  version:3,model:string,provider:string,sha256:Record<string,string>
  fps:number,names:string[],rest:Vec3[],stance:[Vec3,Vec3],somaAnkleGround:number,somaRestHipsY:number
  takes:Record<string,SomaTake>
}
type Limb={
  clavicle:string,shoulder:string,elbow:string,wrist:string,hip:string,knee:string,ankle:string,toe:string
  fingers?:Partial<Record<'thumb'|'index'|'middle'|'ring'|'little',readonly string[]>>
}
export type SomaRigSpec={
  skeleton:Skeleton
  bones:{root:string,pelvis:string,spine:string,chest:string,neck:string,head:string,left:Limb,right:Limb}
  contactCurves:readonly [string,string]
  /** Sole probes in the ankle's rest frame. Angles in radians. */
  footwear:{heel:Vec3,ball:Vec3,toe:Vec3,rollScale:number,maxDorsiflexion:number,maxToeFlex?:number,pivotHeelLift?:number}
  clavicleDrop?:number
  handAxis?:Vec3
}

type Side='left'|'right'
type Context={source:SomaSource,take:SomaTake,spec:SomaRigSpec}
export type SomaFootprint={raw:Vector3,foot:Quaternion,plant:boolean,ground:number}
export type SomaStyleProfile={
  travelScale?:number,stanceWidthOffset?:number,carriagePitch?:number,hipSway?:number
  /** Keep scaled source elevation, optionally fitting soles to a target height field. */
  ground?:'flat'|'preserve'|((x:number,z:number,frame:number)=>number)
  footwear?:Partial<SomaRigSpec['footwear']>
  /** Free-foot clearance edits in metres, centred on a take-relative frame. */
  swingOffsets?:readonly SwingOffset[]
  modifyFootprints?:(samples:SomaFootprint[],ctx:Context & {side:Side})=>void
  modifyPose?:(pose:Pose,ctx:Context & {frame:number})=>void
}

const sides=['left','right'] as const
const {min,max,abs}=Math
const rot=(x:number,y=0,z=0)=>new Quaternion().setFromEuler(new Euler(x,y,z,'YXZ'))
const vec=(v:Vec3)=>new Vector3(...v)
const pos=(pose:Pose,bone:number)=>new Vector3().fromArray(pose.translations,3*bone)
const orientation=(pose:Pose,bone:number)=>new Quaternion().fromArray(pose.rotations,4*bone).normalize()
const smooth=(t:number)=>t*t*(3-2*t)
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))

/** The retargeter, subkey solver and audit use the same articulated shoe probes. */
export function somaGround({skeleton,bones,contactCurves,footwear}:SomaRigSpec):GroundConstraint{
  function foot(name:Side,curve:string):GroundFoot{
    const {hip,knee,ankle,toe}=bones[name]
    const hinge=pos(skeleton.rest,skeleton.index(toe))
    const probe=(label:'ball'|'toe')=>({bone:toe,label,offset:vec(footwear[label]).sub(hinge).toArray()})
    return {name,curve,hip,knee,ankle,toe,probes:[
      {bone:ankle,label:'heel',offset:footwear.heel},probe('ball'),probe('toe')
    ]}
  }
  return {pelvis:bones.pelvis,feet:[foot('left',contactCurves[0]),foot('right',contactCurves[1])]}
}

/** Transfer world-space SOMA rotation deltas and solve the legs against the target sole. */
export function retargetSoma(source:SomaSource,take:SomaTake,spec:SomaRigSpec,style:SomaStyleProfile={}):Pose[]{
  const {skeleton,bones}=spec
  const {first,last,path,contacts}=take
  const {travelScale=1,hipSway=1,stanceWidthOffset=0,carriagePitch=0}=style
  const surface=style.ground??'flat'
  const footwear={...spec.footwear,...style.footwear}
  const ctx={source,take,spec}
  if(source.version!==3||!(source.fps>0)||first<0||last<=first||last>=path.length||
     [contacts,take.root,take.rotations].some(a=>a.length!==path.length))throw Error('Invalid SOMA take')
  if(!take.recipe?.segments?.length||!take.cleanup?.contact_options||!take.cleanup.path_options||
    take.rawContacts?.length!==path.length||take.rawContacts.some(row=>row.length!==4||!row.every(Number.isFinite)))
    throw Error('Invalid SOMA v3 trace')
  const ground=bindGround(skeleton,somaGround({...spec,footwear}))
  const channels=ground.legs.map(l=>l.channel)
  if(!take.allowAirborne&&contacts.slice(first,last+1).some(pair=>pair.every(w=>w<=.5)))
    throw Error('Unsupported frame in a grounded take')

  const index=(name:string)=>{
    const i=source.names.indexOf(name)
    if(i<0)throw Error('Missing SOMA joint '+name)
    return i
  }
  const rest=(name:string)=>vec(source.rest[index(name)])
  const vector=(a:string,b:string)=>rest(b).sub(rest(a))
  const id=(name:string)=>skeleton.index(name)
  const root=id(bones.root),pelvis=id(bones.pelvis),bind=forwardKinematics(skeleton.rest)
  if(skeleton.parents[root]!==-1||skeleton.parents[pelvis]!==root)throw Error('Expected motion root directly above pelvis')
  const hipOffset=rest('thighL').lerp(rest('thighR'),.5)
  const datum=pos(bind,pelvis).y-pos(bind,root).y
  const limbs=sides.map((side,i)=>{
    const limb=bones[side],suffix=i?'R':'L',sign=i?-1:1
    const hip=id(limb.hip),knee=id(limb.knee),ankle=id(limb.ankle),toe=id(limb.toe)
    const leg=pos(bind,hip).distanceTo(pos(bind,knee))+pos(bind,knee).distanceTo(pos(bind,ankle))
    const upper=vector('thigh'+suffix,'shin'+suffix),lower=vector('shin'+suffix,'foot'+suffix)
    const scale=leg/(upper.length()+lower.length())
    const axis=(a:string,b:string)=>pos(bind,id(b)).sub(pos(bind,id(a))).normalize()
    const align=(target:Vector3,a:string,b:string)=>new Quaternion().setFromUnitVectors(target,vector(a+suffix,b+suffix).normalize())
    const middle=limb.fingers?.middle?.[0]
    const hand=spec.handAxis?vec(spec.handAxis).normalize():middle?axis(limb.wrist,middle):axis(limb.elbow,limb.wrist)
    const drop=spec.clavicleDrop??Math.asin(-axis(limb.clavicle,limb.shoulder).y)
    return {side,suffix,sign,limb,hip,knee,ankle,toe,leg,upper,lower,scale,drop,
      arm:align(axis(limb.shoulder,limb.elbow),'upperArm','forearm'),
      forearm:align(axis(limb.elbow,limb.wrist),'forearm','hand'),hand:align(hand,'hand','middle')}
  })
  const legScale=(limbs[0].scale+limbs[1].scale)/2
  const frames=path.map(([x,z,yaw],f)=>{
    const q=(name:string)=>new Quaternion().fromArray(take.rotations[f][index(name)]).normalize()
    const origin=new Vector3(x,0,z),travel=origin.clone().multiplyScalar(travelScale)
    const base=vec(take.root[f]),hips=base.clone().add(hipOffset.clone().applyQuaternion(q('pelvis')))
    const offset=hips.clone().sub(origin).multiplyScalar(legScale).applyQuaternion(rot(0,-yaw))
    offset.x*=hipSway
    offset.y=datum+(hips.y-source.somaRestHipsY)*legScale
    if(surface!=='flat'){
      // Transfer vertical travel out of the pelvis exactly once. A source
      // jump still has a trajectory even when neither foot is in contact.
      travel.y=offset.y-datum
      offset.y=datum
    }
    const legs=limbs.map(({suffix,sign,scale,upper,lower},i)=>{
      const thigh=q('thigh'+suffix),foot=q('foot'+suffix)
      const hip=base.clone().add(rest('thigh'+suffix).applyQuaternion(q('pelvis')))
      const knee=hip.clone().add(upper.clone().applyQuaternion(thigh))
      const ankle=knee.clone().add(lower.clone().applyQuaternion(q('shin'+suffix)))
      const line=ankle.clone().sub(hip).normalize()
      const pole=knee.sub(hip)
      pole.addScaledVector(line,-pole.dot(line))
      if(pole.lengthSq()<1e-5)pole.set(0,0,1).applyQuaternion(thigh)
      const ground=ankle.y+min(new Vector3(0,-.07,-.04).applyQuaternion(foot).y,
        new Vector3(0,-.069,.142).applyQuaternion(foot).y)
      const raw=ankle.clone().sub(origin).multiplyScalar(scale).add(travel)
      raw.add(new Vector3(sign*stanceWidthOffset,0,0).applyQuaternion(rot(0,yaw)))
      raw.y=-footwear.heel[1]+(ankle.y-source.somaAnkleGround)*scale
      return {raw,ground:ground*scale,pole:pole.normalize(),foot,plant:contacts[f][i]>.5}
    })
    return {q,travel,yaw,offset,legs}
  })
  const paths=limbs.map(({side,sign,toe,scale,suffix},i)=>{
    const samples=frames.map(frame=>frame.legs[i])
    for(const edit of style.swingOffsets??[]){
      if(edit.side!==side)continue
      const {frame,radius,offset:[dx,dy,dz]}=edit
      if(!Number.isInteger(frame)||!Number.isInteger(radius)||radius<1)throw Error('Invalid swing offset')
      for(let j=1-radius;j<radius;j++){
        const sample=samples[first+frame+j]
        if(!sample||sample.plant)throw Error('Swing offset requires a free shoe')
        const weight=.5+.5*Math.cos(Math.PI*j/radius)
        sample.ground+=weight*dy
        sample.raw.addScaledVector(new Vector3(dx,0,dz),weight)
      }
    }
    style.modifyFootprints?.(samples,{...ctx,side})
    const shin=index('shin'+suffix)
    const angles=shoeAngles(samples,footwear,take,f=>new Quaternion().fromArray(take.rotations[f][shin]),surface)
    const [x,z,yaw]=source.stance[i]
    const stance=new Vector3(x*scale+sign*stanceWidthOffset,0,z*scale)
    return shoePath(samples,angles,footwear,pos(skeleton.rest,toe),take,source.fps,surface,boundary=>{
      const frame=frames[boundary]
      return {anchor:stance.clone().applyQuaternion(rot(0,frame.yaw)).add(frame.travel),yaw:yaw+frame.yaw}
    })
  })

  const model=createPose(skeleton)
  const poses:Pose[]=[]
  for(let f=first;f<=last;f++){
    const {q,travel,yaw,offset,legs}=frames[f]
    const pose=createPose(skeleton)
    pose.translations.set(travel.toArray(),3*root)
    pose.translations.set(offset.toArray(),3*pelvis)
    channels.forEach((c,i)=>pose.curves[c]=contacts[f][i])
    const targets=new Map<number,Quaternion>()
    const world=(name:string,r:Quaternion)=>targets.set(id(name),r.multiply(orientation(bind,id(name))))
    targets.set(root,rot(0,yaw))
    world(bones.pelvis,q('pelvis'))
    world(bones.spine,q('spine2').multiply(rot(carriagePitch)))
    world(bones.chest,q('chest').multiply(rot(carriagePitch)))
    world(bones.neck,q('neck2'))
    world(bones.head,q('head'))
    for(const {limb,suffix,sign,drop,arm,forearm,hand} of limbs){
      world(limb.clavicle,q('clavicle'+suffix).multiply(rot(0,0,sign*drop)))
      world(limb.shoulder,q('upperArm'+suffix).multiply(arm))
      world(limb.elbow,q('forearm'+suffix).multiply(forearm))
      world(limb.wrist,q('hand'+suffix).multiply(hand))
      // SOMA supplies two finger landmarks. Keep each chain's distal joints at rest.
      for(const [finger,chain] of Object.entries(limb.fingers??{})){
        if(chain.length)world(chain[0],q((finger==='thumb'?'thumb':'middle')+suffix).multiply(hand))
      }
    }
    // The skeleton guarantees parent-first order. Unmapped helpers keep their local rest rotations.
    const rotations:Quaternion[]=[]
    skeleton.parents.forEach((parent,j)=>{
      const target=targets.get(j)
      if(target){
        const local=parent<0?target:rotations[parent].clone().invert().multiply(target)
        pose.rotations.set(local.toArray(),4*j)
        rotations.push(target)
      }else{
        const local=orientation(pose,j)
        rotations.push(parent<0?local:local.premultiply(rotations[parent]))
      }
    })
    style.modifyPose?.(pose,{...ctx,frame:f})
    applyJointLimits(pose,{soft:false})
    forwardKinematics(pose,model)
    let drop=0
    for(const [i,{hip,leg}] of limbs.entries()){
      if(!legs[i].plant)continue
      const d=pos(model,hip).sub(paths[i][f].point)
      drop=max(drop,d.y-Math.sqrt(max(0,(leg-.0006)**2-d.x*d.x-d.z*d.z)))
    }
    pose.translations[3*pelvis+1]-=drop
    for(const [i,{hip,knee,ankle,toe,leg}] of limbs.entries()){
      const {point,foot,toePitch}=paths[i][f]
      const origin=pos(model,hip)
      origin.y-=drop
      if(!legs[i].plant){
        // Soften extension within the final centimetre without moving the ballistic pelvis.
        const d=point.clone().sub(origin),length=d.length(),start=leg-.01
        if(length>start)point.copy(origin).addScaledVector(d,(leg-.01*Math.exp((start-length)/.01))/length)
      }
      const pole=origin.add(legs[i].pole)
      solveTwoBoneIK(pose,[hip,knee,ankle],point.toArray(),{pole:pole.toArray(),limits:true})
      composeBone(pose,model,hip)
      composeBone(pose,model,knee)
      const local=orientation(model,knee).invert().multiply(foot).multiply(orientation(bind,ankle))
      pose.rotations.set(local.toArray(),4*ankle)
      pose.rotations.set(orientation(skeleton.rest,toe).multiply(rot(toePitch)).toArray(),4*toe)
    }
    applyJointLimits(pose,{soft:false})
    if(surface!=='preserve')ground.clearFloor(pose,forwardKinematics(pose,model),
      typeof surface==='function'?(x,z)=>surface(x,z,f):undefined)
    poses.push(pose)
  }
  return poses
}

// The transverse axis stays horizontal through a vertical kick. Euler yaw can
// flip by half a turn there when the transfer drops the source foot's roll.
function shoeAngles(samples:SomaFootprint[],shoe:SomaRigSpec['footwear'],take:SomaTake,shin:(frame:number)=>Quaternion,
  surface:SomaStyleProfile['ground']){
  const restricted=shoe.rollScale<1
  let previous=0
  const angles=samples.map(({foot,plant},f)=>{
    const right=new Vector3(1,0,0).applyQuaternion(foot)
    const ahead=new Vector3(0,0,1).applyQuaternion(foot)
    const yaw=previous+=wrap(Math.atan2(-right.z,right.x)-previous)
    let pitch=Math.atan2(-ahead.y,ahead.z*Math.cos(yaw)+ahead.x*Math.sin(yaw))
    if(pitch>1.12)pitch=1.12+.4*Math.tanh((pitch-1.12)/.4)
    // Start rolling a flexible sole over the ball before the loaded shin
    // reaches the dorsiflexion stop. Raised heels already attenuate this roll.
    if(plant&&!restricted){
      const up=new Vector3(0,1,0).applyQuaternion(shin(f))
      const bend=Math.atan2(up.x*Math.sin(yaw)+up.z*Math.cos(yaw),up.y)
      pitch=max(pitch,bend-shoe.maxDorsiflexion-.015)
    }
    return {pitch,yaw}
  })
  // A small excursion is a stationary stance. For a full pivot keep the
  // middle 80% of the swivel and move the slower tails out of contact.
  for(let a=0;a<samples.length;){
    if(!samples[a].plant){a++;continue}
    let b=a+1
    while(b<samples.length&&samples[b].plant)b++
    const yaw=angles.slice(a,b).map(s=>s.yaw)
    const lo=min(...yaw),hi=max(...yaw)
    if(hi-lo>.206){
      const fromStart=take.snapStartStance&&a<=take.first&&b>take.first
      const toEnd=take.snapEndStance&&a<=take.last&&b>take.last
      const mid=fromStart?angles[take.first].yaw:toEnd?angles[take.last].yaw:yaw[Math.floor(yaw.length/2)]
      const start=fromStart?mid:yaw[0],end=toEnd?mid:yaw[yaw.length-1]
      const direction=Math.sign(yaw[yaw.length-1]-yaw[0]),motion=abs(end-start)
      const fixed=max(hi-mid,mid-lo)<.34||motion<.26
      let j=0,k=yaw.length-1
      while(j<k&&direction*(yaw[j+1]-start)<.1*motion)j++
      while(k>j&&direction*(end-yaw[k-1])<.1*motion)k--
      const duration=max(3,min(k-j,Math.round(motion/.059)))
      const open=max(0,Math.round((j+k-duration)/2))
      for(let f=a;f<b;f++){
        const s=angles[f]
        s.yaw=fixed?mid:start+(end-start)*min(1,max(0,(f-a-open)/duration))
        if(fixed)continue
        s.pitch=max(s.pitch,0)
        if(restricted){
          s.pitch=min(s.pitch,(shoe.maxToeFlex??1.22)+.025)
          if(surface==='flat')samples[f].ground=0
        }
      }
    }
    a=b
  }
  return angles
}

function shoePath(samples:SomaFootprint[],angles:ReturnType<typeof shoeAngles>,shoe:SomaRigSpec['footwear'],hinge:Vector3,take:SomaTake,fps:number,
  surface:NonNullable<SomaStyleProfile['ground']>,
  snap:(frame:number)=>{anchor:Vector3,yaw:number}){
  const {rollScale,maxDorsiflexion,maxToeFlex=1.22,pivotHeelLift=.14}=shoe
  const heel=vec(shoe.heel),ball=vec(shoe.ball),tip=vec(shoe.toe)
  const margin=(pitch:number)=>.00055+.0009*smooth(min(1,abs(pitch)/.13))
  const shoes=samples.map(({raw,plant,ground},i)=>{
    const {pitch:angle,yaw}=angles[i]
    const lift=plant&&surface==='flat'?min(.15,max(0,ground)/max(.01,hinge.z))*smooth(min(1,max(0,angle/.25))):0
    const pitch=max(-maxDorsiflexion,(max(0,angle-.018)+min(0,angle+.025)+lift)*rollScale)
    return {point:raw.clone(),pitch,yaw,foot:rot(pitch,yaw),toePitch:-min(maxToeFlex,max(0,pitch))}
  })
  type Shoe=typeof shoes[number]
  const probe=(s:Shoe,p:Vector3)=>p.clone().sub(hinge).applyQuaternion(rot(s.toePitch)).add(hinge).applyQuaternion(s.foot)
  function support(s:Shoe,f:number){
    const points=[heel.clone().applyQuaternion(s.foot),probe(s,ball),probe(s,tip)]
    if(typeof surface==='function')return max(...points.map(p=>surface(s.point.x+p.x,s.point.z+p.z,f)-p.y))
    return (surface==='preserve'?samples[f].ground:0)-min(...points.map(p=>p.y))
  }

  for(let a=0;a<samples.length;){
    if(!samples[a].plant){a++;continue}
    let b=a,total=0,yaw=0,lo=Infinity,hi=-Infinity
    const anchor=new Vector3()
    while(b<samples.length&&samples[b].plant){
      const s=shoes[b],weight=1/(1+(s.pitch/.05)**2)
      anchor.addScaledVector(samples[b].raw,weight)
      yaw+=s.yaw*weight
      lo=min(lo,s.yaw)
      hi=max(hi,s.yaw)
      total+=weight
      b++
    }
    anchor.divideScalar(total)
    yaw/=total
    const turn=hi-lo>Math.PI/15
    const filtered=(f:number)=>{
      const prev=shoes[max(a,f-1)],next=shoes[min(b-1,f+1)]
      return f===a||f===b-1?shoes[f].yaw:(prev.yaw+2*shoes[f].yaw+next.yaw)/4
    }
    const at=(i:number)=>a<=i&&i<b&&take.contacts[i].every(v=>v>.5)
    const boundary=take.snapStartStance&&at(take.first)?take.first:take.snapEndStance&&at(take.last)?take.last:null
    let bias=0
    if(boundary!==null){
      const target=snap(boundary)
      anchor.copy(target.anchor)
      yaw=target.yaw
      bias=wrap(yaw-filtered(boundary))
    }
    // During a swivel the ball remains fixed in world space even as the ankle circles it.
    const pivot=anchor.clone().add(ball.clone().applyQuaternion(rot(0,yaw)))
    for(let f=a;f<b;f++){
      const s=shoes[f],angle=turn?filtered(f)+bias:yaw
      if(turn){
        const before=max(a,f-1),after=min(b-1,f+1)
        const speed=abs(filtered(after)-filtered(before))*fps/(after-before)
        const swivel=smooth(min(1,speed/1.5))
        s.pitch=max(s.pitch,pivotHeelLift*swivel)
        s.toePitch=-min(maxToeFlex,s.pitch+.08*swivel)
      }
      s.foot.copy(rot(s.pitch,angle))
      if(s.pitch<0&&!turn){
        s.point.copy(anchor).add(heel.clone().applyQuaternion(rot(0,yaw))).sub(heel.clone().applyQuaternion(s.foot))
      }else s.point.copy(pivot).sub(probe(s,ball))
      s.point.y=margin(s.pitch)+support(s,f)
    }
    a=b
  }

  // Carry both stance corrections through a swing, or the only available one at an open end.
  const shift=(i:number)=>shoes[i].point.clone().sub(samples[i].raw)
  for(let a=0;a<samples.length;){
    if(samples[a].plant){a++;continue}
    let b=a+1
    while(b<samples.length&&!samples[b].plant)b++
    const start=a>0?shift(a-1):null,end=b<samples.length?shift(b):null
    for(let f=a;f<b;f++){
      const t=(f-a+1)/(b-a+1),s=shoes[f]
      if(start&&end)s.point.add(start.clone().lerp(end,smooth(t)))
      else if(start||end)s.point.add((start??end)!)
      if(start)s.toePitch*=1-smooth(min(1,2*t))
      const clearance=surface==='flat'?max(0,samples[f].ground,.022*Math.sin(Math.PI*t)**2):0
      s.point.y=max(s.point.y,margin(s.pitch)+clearance+support(s,f))
    }
    a=b
  }
  return shoes
}
