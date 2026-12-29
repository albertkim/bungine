import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {blend,copyPose,createAnimator,createInertializer,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {createContactLock} from '@bungine/renderer/animation/contacts'
import {createLimbSolver,pelvisOffset,pivotContact,softenReach,transportPole} from '@bungine/renderer/animation/ik'
import {sampleRootGround,sampleFootSurface,swingHeight,treadCentre,riserOverlap,resolveCapsule} from './course.ts'
import type {createRig} from './rig.ts'
import type {loadLibrary,Take} from './library.ts'

type Rig=ReturnType<typeof createRig>
export type Gait=Exclude<Take['gait'],'idle'>
export type MoveInput={x:number,z:number,gait:Gait,facingYaw?:number,jump?:boolean}
const dt=1/60,blendSeconds=.2,degree=Math.PI/180
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)
const heading=([x,y,z,w]:Float32Array)=>Math.atan2(2*(w*y+x*z),1-2*(x*x+y*y))
const pace={idle:0,walk:1.45,run:2.93,sprint:5.26}
const sector=(angle:number)=>Math.abs(angle)>=135*degree?180:Math.abs(angle)>=65*degree?90:0

// Integral of a critically damped world velocity, starting at the measured
// velocity with zero acceleration. The table stores displacements and facing
// relative to the root at the query instant, not its future orientation.
function predict(vx:number,vz:number,yaw:number,goal:number,angle:number){
  const gx=goal*Math.sin(yaw+angle),gz=goal*Math.cos(yaw+angle)
  const rate=vx*gx+vz*gz<vx*vx+vz*vz?17:10
  const c=Math.cos(yaw),s=Math.sin(yaw)
  return [.2,.4,.6].map(horizon=>{
    const t=rate*horizon,decay=Math.exp(-t)
    const integral=(2-(2+t)*decay)/rate
    const dx=gx*horizon+(vx-gx)*integral,dz=gz*horizon+(vz-gz)*integral
    const turn=angle*(1-(1+t)*decay)
    return {horizon,position:[c*dx-s*dz,0,s*dx+c*dz],facing:[Math.sin(turn),Math.cos(turn)]}
  })
}

export function createController(rig:Rig,{takes,db}:ReturnType<typeof loadLibrary>){
  const {skeleton}=rig
  const ground=createGrounding(rig)
  const animator=createAnimator(skeleton),blend=createInertializer(skeleton,{duration:blendSeconds})
  const pose=createPose(skeleton),previous=createPose(skeleton),target=createPose(skeleton)
  const clips=new Map(takes.map(t=>{
    const bound=animator.bind(t.clip)
    const ticks=Math.round(t.clip.duration/dt)
    let closure=ticks,apex=0
    if(t.family==='stop'){
      while(closure>0&&bound.sample((closure-1)*dt,target).curves.every(v=>v>.5))closure--
    }
    if(t.family==='cut'||t.family==='pivot'){
      // Locate the change of direction in the decoded root track. Each take
      // has a different run-in and a long tail of steady exit strides.
      while(apex<ticks&&Math.abs(heading(bound.rootMotion('root',0,apex*dt).rotation))<Math.abs(t.angle)/2)apex++
    }
    return [t.clip.name,{...t,bound,ticks,closure,apex}]
  }))
  function required(name:string){
    const clip=clips.get(name)
    if(!clip)throw Error('Missing locomotion clip '+name)
    return clip
  }
  const idle=required('idle')
  type Bound=typeof idle
  const aim=['chest','neck','head'].map(name=>4*skeleton.index(name))
  const euler=new Euler(),joint=new Quaternion(),adjustment=new Quaternion()
  const limits={soft:false,scratch:new Float32Array(12)}
  let take=idle,tick=0,age=0,speed=0,vx=0,vz=0
  let x=0,y=0,z=0,yaw=0,look=0,bank=0,turnRate=0,steer=0
  let vy=0,slopeLean=0,groundingWeight=1,stride=1,airborne=false
  let lateral=0,lastHeading=0,lastGait:Gait='run',moving=false
  function sample(){
    return take.bound.sample(tick*dt,target,{loop:take.loop,inPlace:'root'})
  }
  function update(seconds:number,angle:number,spin:number){
    blend.update(sample(),seconds,pose)
    pose.curves.set(target.curves)
    const response=1-Math.exp(-seconds*10)
    look+=(clamp(angle*.38,.46)-look)*response
    bank+=(clamp(-spin*speed*.018,.125)-bank)*response
    for(const [i,j] of aim.entries()){
      const twist=look*(i===0?.23:i===1?.42:.35)
      const lean=bank*(i===0?1:-.28)
      joint.fromArray(pose.rotations,j).multiply(adjustment.setFromEuler(euler.set(i===0?slopeLean:0,twist,lean,'YXZ')))
        .toArray(pose.rotations,j)
    }
    applyJointLimits(pose,limits)
    ground.update(pose,x,y,z,yaw,seconds,groundingWeight,stride)
  }
  function reset(startX=0,startZ=0,heading=0){
    take=idle
    tick=age=speed=vx=vy=vz=look=bank=slopeLean=turnRate=steer=lateral=lastHeading=0
    x=startX;z=startZ;yaw=heading
    y=sampleRootGround(x,z,Infinity).height
    groundingWeight=stride=1
    airborne=false
    moving=false
    ground.reset()
    blend.reset()
    update(0,0,0)
    copyPose(pose,previous)
  }
  reset()

  function match(goal:number,angle:number,allow:(t:Bound,time:number)=>boolean){
    const trajectory=predict(vx,vz,yaw,goal,angle)
    const result=db.search({pose,previous,dt,trajectory},{
      eligible:(clip,time)=>allow(required(clip.name),time),
      continuation:{clipId:take.clip.name,time:tick*dt},transitionCost:.32,
      weights:{positions:1.4,velocities:.8,curves:1.8,trajectory:.7,facing:.32}
    })
    if(!result)throw Error('No eligible locomotion sample after '+take.clip.name)
    if(!result.continued&&!(take.loop&&result.clip===take.clip))return {name:result.clip.name,time:result.time}
  }

  function decide(input:MoveInput,strength:number,angle:number,change:number){
    const {family,gait,closure}=take
    const goal=pace[input.gait]*strength
    const settled=take===idle||family==='turn'||(family==='stop'&&tick>=closure&&speed<.08)
    if(!strength){
      if(family==='turn'&&tick<take.ticks-42)return
      if(settled){
        if(input.facingYaw!==undefined&&Math.abs(angle)>=55*degree){
          const turn=Math.sign(angle)*(Math.abs(angle)>=135*degree?180:90)
          return match(0,angle,(t,time)=>t.family==='turn'&&Math.round(t.angle/degree)===turn&&time<=.2)
        }
        if(take!==idle)return match(0,0,t=>t===idle)
        return
      }
      if(family==='stop')return
      const braking=speed>3.9?'sprint':speed>1.65?'run':'walk'
      const leadOut=pose.curves.some(v=>v<.5)?blendSeconds:0
      return match(0,0,(t,time)=>t.family==='stop'&&t.gait===braking&&time+leadOut<t.closure*dt)
    }
    const launch=()=>{
      const direction=sector(angle)
      const first=input.gait==='walk'?'walk':'run'
      return match(pace[first]*strength,angle,(t,time)=>t.family==='start'&&t.gait===first&&
        Math.round(Math.abs(t.angle)/degree)===direction&&(direction!==90||t.angle*angle>0)&&time<=.26)
    }
    if(settled)return launch()
    // A second command can cancel a committed manoeuvre even before the
    // actor's body has caught up with the first command.
    const corner=family==='pivot'||family==='cut'
    const redirected=Math.abs(change)>=65*degree
    const changed=input.gait!==lastGait
    if(corner&&!redirected&&tick<take.ticks-42&&(tick<take.apex+26||speed<pace[gait]*strength*.86))return
    if(family==='start'&&!redirected&&!changed&&speed<pace[gait]*strength*(gait==='walk'?.76:.91)&&tick<take.ticks-42)return
    // Near the planted pause, a new lateral command can launch off the
    // supporting foot. A full reversal still needs the planted pivot.
    if(speed<.65&&(family==='stop'||(family==='start'&&(changed||redirected))||
      (family==='pivot'&&redirected&&sector(angle)!==180)))return launch()
    const direction=corner&&Math.abs(change)>=135*degree&&Math.abs(angle)>90*degree?180:sector(angle)
    const current=family==='transition'||family==='pivot'||family==='stop'
      ?speed>4.05?'sprint':speed>2.1?'run':'walk'
      :gait
    if(direction&&(!corner||redirected)){
      const action=direction===180?'pivot':'cut'
      // Keep the approach to a fast planted reversal. A walk already
      // rounding a corner can join the turn closer to its apex.
      const approach=direction===180&&current!=='walk'?32:14
      const rounding=current==='walk'&&(family==='cut'||family==='arc')
      return match(goal,angle,(t,time)=>t.family===action&&t.gait===current&&
        (direction===180||t.angle*angle>0)&&time<=(t.apex-approach)*dt&&
        (!rounding||time>=(t.apex-31)*dt))
    }
    if(family==='transition'&&!changed&&!redirected&&tick<take.ticks-42&&Math.abs(speed-pace[gait]*strength)>.18*strength)return
    if(take.loop&&!changed&&!redirected&&age<9)return
    const from=family==='transition'&&changed&&gait!=='run'?current:gait
    if(from!==input.gait&&family!=='stop'){
      const next=from==='run'?input.gait:'run'
      return match(pace[next]*strength,angle,(t,time)=>t.family==='transition'&&t.gait===next&&
        t.clip.name.startsWith(from)&&time>=.3&&time<=.92)
    }
    if(family==='stop'&&input.gait==='sprint'&&speed>=pace.run*.85){
      return match(goal,angle,(t,time)=>t.clip.name==='runToSprint'&&time<1.6)
    }
    if(family==='stop'&&speed<pace[input.gait]*.85){
      const first=input.gait==='walk'?'walk':'run'
      return match(goal,angle,(t,time)=>t.family==='start'&&t.gait===first&&Math.abs(t.angle)<.1&&
        time>=.38&&time<=1.12)
    }
    const curve=Math.abs(turnRate)>.24?turnRate:Math.abs(angle)>.24?angle:0
    return match(goal,angle,t=>t.loop&&t.gait===input.gait&&
      (t.family==='arc'?t.angle*curve>0:Math.abs(turnRate)<.24))
  }

  // The two demo rigs share the source take and time, but solve their own
  // bodies and contacts. Either rig can also drive the matcher independently.
  type Cut={name:string,time:number}
  function step(input:MoveInput,shared?:{cut?:Cut}){
    const strength=Math.min(1,Math.hypot(input.x,input.z))
    const desired=strength?Math.atan2(input.x,input.z):input.facingYaw??yaw
    const angle=wrap(desired-yaw),change=moving&&strength?wrap(desired-lastHeading):0
    turnRate+=.22*((Math.abs(change)<.12?change/dt:0)-turnRate)
    const cut=shared?shared.cut:decide(input,strength,angle,change)
    if(cut){
      take=required(cut.name)
      tick=Math.round(cut.time/dt)
      age=0
      blend.transition(sample())
    }
    // Directional launches take a real step around the stance foot. Once
    // clear, converge on the requested line over the next few strides.
    if(!moving||!strength||Math.abs(change)>.001)lateral=0
    lastHeading=desired
    lastGait=input.gait
    moving=strength>0
    copyPose(pose,previous)
    const {family,bound,loop}=take
    const {translation,rotation}=bound.rootMotion('root',tick*dt,(tick+1)*dt,loop)
    const spin=heading(rotation)
    const turn=family==='pivot'||family==='cut'||family==='turn'||(family==='start'&&Math.abs(take.angle)>.5)
    const remaining=turn?heading(bound.rootMotion('root',tick*dt,take.clip.duration).rotation):0
    // Reserve the authored turn. Only the residual is steered, when one
    // foot can swing. No extra swivel during double support or flight.
    const support=(target.curves[0]>.5)!==(target.curves[1]>.5)
    const error=wrap(angle-remaining)
    const arc=family==='arc'?take.angle/take.clip.duration:0
    const lead=family==='arc'?clamp(turnRate-arc,2)*1.5:0
    const rate=clamp(error*8+lead,4)*MathUtils.smoothstep(speed,0,.9)
    steer+=(rate-steer)*.32
    const correction=moving&&support&&(family!=='pivot'||tick>take.apex+12)?steer*dt:0
    const dyaw=take===idle?0:spin+correction
    const distance=Math.hypot(translation[0],translation[2])
    let velocity=distance/dt
    if(family==='stop'){
      // Braking starts on the release tick, including on a rising key or
      // when an interrupted launch was slower than any stop entry.
      velocity=Math.min(velocity,Math.max(0,speed-dt*.75))
    }else if(moving){
      velocity*=strength
      if(family!=='pivot'&&family!=='cut')velocity=speed+clamp(velocity-speed,dt*12)
    }
    let travel=yaw+Math.atan2(translation[0],translation[2])
    if(moving&&!turn&&family!=='arc'){
      // Remove the forward clips' lateral bias without rotating planted
      // shoes. Limit the correction while the torso catches a new heading.
      travel+=clamp(wrap(desired-travel),.32)-clamp(lateral*1.6,.24)
    }
    if(moving&&(family==='start'||Math.abs(lateral)>.0001)&&Math.abs(change)<.001)
      lateral+=velocity*dt*Math.sin(travel-desired)
    const dx=Math.sin(travel),dz=Math.cos(travel)
    const here=sampleRootGround(x,z,y)
    // Shorten the approach as well as the step. Keep cadence and the
    // matcher's gait speed independent of the available tread depth.
    const stairs=here.kind==='stairs'||sampleRootGround(x+.58*dx,z+.58*dz,y).kind==='stairs'
    stride+=((stairs?(velocity<2?.36:.52):1)-stride)*.24
    vx=velocity*dx
    vz=velocity*dz
    const next=resolveCapsule(x+vx*dt*stride,y,z+vz*dt*stride,.28,1.78)
    x=next.x;z=next.z
    const surface=sampleRootGround(x,z,y)
    if(input.jump&&!airborne){vy=3.1;airborne=true}
    if(y-surface.height>.09)airborne=true
    if(airborne){
      vy-=9.81*dt
      y+=vy*dt
      if(y<=surface.height){airborne=false;vy=0}
    }
    if(!airborne)y=surface.height
    groundingWeight=MathUtils.clamp(groundingWeight+(airborne?-10:12)*dt,0,1)
    const [nx,,nz]=surface.normal
    const incline=-(nx*Math.sin(yaw)+nz*Math.cos(yaw))
    slopeLean+=((airborne?0:incline*.23*Math.min(1,velocity))-slopeLean)*.15
    speed=velocity
    yaw+=dyaw
    tick++
    age++
    if(loop&&tick===take.ticks)tick=0
    const ahead=moving||family==='turn'?wrap(desired-yaw):0
    update(dt,Math.abs(ahead)>2.5&&turn?Math.sign(take.angle)*Math.abs(ahead):ahead,dyaw/dt)
    return {cut}
  }
  return {
    step,reset,pose,
    get x(){return x},get y(){return y},get z(){return z},get yaw(){return yaw},get speed(){return speed*stride},
    get groundingWeight(){return groundingWeight},
    get take(){return take},get time(){return tick*dt},
  }
}

// Keep the reach buffer below the extension reserve in the sampled gait.
const softZone=.0005
const up=new Vector3(0,1,0)
const pitchAxis=new Vector3(1,0,0)
const position=(pose:Pose,bone:number)=>new Vector3().fromArray(pose.translations,3*bone)

// In the shoe's sagittal plane, solve the hip-pivot-ankle triangle for
// the roll that preserves the sampled hip-to-ankle distance (knee bend).
function contactPitch(hip:Vector3,pivot:Vector3,arm:Vector3,reach:number){
  const x=hip.x-pivot.x,y=hip.y-pivot.y,z=hip.z-pivot.z
  const cosine=(x*x+y*y+z*z+arm.lengthSq()-reach*reach)/(2*Math.hypot(y,z)*arm.length())
  return Math.atan2(z,y)-Math.atan2(arm.z,arm.y)-Math.acos(Math.min(1,Math.max(-1,cosine)))
}

function createGrounding({skeleton,heel,ball,toe,maxToeFlex,maxDorsiflexion}:Rig){
  const model=createPose(skeleton),ungrounded=createPose(skeleton),solve=createLimbSolver(skeleton)
  const toeTip=new Vector3(...toe),heelPoint=new Vector3(...heel)
  const pelvis=skeleton.index('pelvis')
  const feet=['left','right'].map(side=>{
    const hip=skeleton.index(side+'Hip'),knee=skeleton.index(side+'Knee')
    const ankle=skeleton.index(side+'Ankle'),tip=skeleton.index(side+'Toe')
    const hinge=position(skeleton.rest,tip)
    const length=position(skeleton.rest,knee).length()+position(skeleton.rest,ankle).length()
    const lock=createContactLock({confidence:[.5,.6],engageRate:60,releaseRate:10,
      reach:[.72,.87],turn:[.4,.7],compliance:{maxCorrection:.35,maxTwist:.4}})
    const forefoot=[ball,toe].map(offset=>new Vector3(...offset).sub(hinge))
    const release={offset:new Vector3(),turn:new Quaternion(),bend:new Quaternion(),weight:0}
    const support={hip:new Vector3().toArray(),target:new Vector3().toArray(),weight:0,reach:length-softZone}
    return {hip,knee,ankle,tip,hinge,length,lock,forefoot,release,support,chain:[hip,knee,ankle] as const,
      tilt:0,bank:0,level:-Infinity,progress:0,
      options:{pole:new Vector3().toArray(),orientation:new Quaternion().toArray(),limits:true}}
  })
  const supports=feet.map(f=>f.support)
  type Foot=typeof feet[number]
  const root=new Vector3(),start=new Vector3(),mid=new Vector3(),end=new Vector3()
  const point=new Vector3(),origin=new Vector3(),target=new Vector3(),planted=new Vector3()
  const roll=new Vector3(),lever=new Vector3(),localHip=new Vector3(),arm=new Vector3(),v=new Vector3()
  const orientation=new Quaternion(),toeRotation=new Quaternion(),rotation=new Quaternion()
  const q=new Quaternion(),angles=new Euler()
  let drop=0,c=1,s=0
  function reset(){
    for(const foot of feet){
      foot.lock.reset()
      foot.release.weight=foot.tilt=foot.bank=0
      foot.level=-Infinity
    }
    drop=0
  }

  // Sample under each articulated probe, including the free shoe. At the
  // probe's XZ the signed plane distance is dy * normal.y. Divide by
  // normal.y for the vertical ankle correction, never by the root normal.
  function gap(p:Vector3,offset:Vector3,anticipate:number){
    const px=root.x+c*(p.x+offset.x)+s*(p.z+offset.z)
    const pz=root.z-s*(p.x+offset.x)+c*(p.z+offset.z)
    const surface=sampleFootSurface(px,pz,root.y)
    let h=surface.height
    if(anticipate)h+=anticipate*(swingHeight(px,pz,root.y,h)-h)
    return p.y+offset.y-(h-root.y)
  }
  function clearance(foot:Foot,p:Vector3,anticipate=0){
    const {hinge,forefoot}=foot
    let low=gap(p,v.copy(heelPoint).applyQuaternion(orientation),anticipate)
    for(const offset of forefoot){
      v.copy(offset).applyQuaternion(toeRotation).add(hinge).applyQuaternion(orientation)
      low=Math.min(low,gap(p,v,anticipate))
    }
    return low
  }
  function solvedGap(pose:Pose,foot:Foot){
    end.fromArray(model.translations,3*foot.ankle)
    orientation.fromArray(model.rotations,4*foot.ankle)
    toeRotation.fromArray(pose.rotations,4*foot.tip)
    return clearance(foot,end)
  }
  function behindRiser(foot:Foot,p:Vector3,level:number){
    function overlap(offset:Vector3){
      const px=root.x+c*(p.x+offset.x)+s*(p.z+offset.z)
      const pz=root.z-s*(p.x+offset.x)+c*(p.z+offset.z)
      return riserOverlap(px,level+offset.y,pz)
    }
    let shift=overlap(v.copy(heelPoint).applyQuaternion(orientation))
    for(const offset of foot.forefoot){
      v.copy(offset).applyQuaternion(toeRotation).add(foot.hinge).applyQuaternion(orientation)
      shift=Math.max(shift,overlap(v))
    }
    p.x+=s*shift
    p.z-=c*shift
  }

  function update(pose:Pose,x:number,y:number,z:number,yaw:number,seconds:number,weight:number,stride:number){
    if(!weight){reset();return}
    if(weight<1)copyPose(pose,ungrounded)
    forwardKinematics(pose,model)
    root.set(x,y,z)
    c=Math.cos(yaw);s=Math.sin(yaw)
    const flight=pose.curves.every(v=>v<.5)
    for(let i=0;i<feet.length;i++){
      const foot=feet[i]
      const {hip,knee,ankle,tip,hinge,lock,forefoot,release,support,options}=foot
      if(flight)lock.reset()
      start.fromArray(model.translations,3*hip)
      mid.fromArray(model.translations,3*knee)
      end.fromArray(model.translations,3*ankle)
      orientation.fromArray(model.rotations,4*ankle)
      const {x:angle,y:heading}=angles.setFromQuaternion(orientation,'YXZ')
      toeRotation.fromArray(pose.rotations,4*tip)
      const flex=-2*Math.atan(toeRotation.x/toeRotation.w)
      const pitch=Math.min(angle,Math.max(0,flex))
      const margin=.0006+.0009*Math.min(1,Math.abs(pitch)/.13)
      // Preserve the swing height from the cooked gait. The lock owns
      // horizontal travel only, the surface solver owns vertical reach.
      let lift=end.y+v.copy(heelPoint).applyQuaternion(orientation).y
      for(const offset of forefoot){
        lift=Math.min(lift,end.y+v.copy(offset).applyQuaternion(toeRotation).add(hinge).applyQuaternion(orientation).y)
      }
      const pivot=pitch<0?heelPoint:hinge
      roll.copy(pivot).applyAxisAngle(pitchAxis,pitch).sub(pivot).applyAxisAngle(up,heading)
      target.copy(end)
      target.z=start.z+(target.z-start.z)*stride
      point.copy(target).add(roll).applyAxisAngle(up,yaw).add(root).setY(y)
      origin.copy(start).applyAxisAngle(up,yaw).add(root).setY(y)
      const middle=(heel[2]+toe[2])*.5*Math.cos(yaw+heading)
      const centre=point.z+middle
      const shift=treadCentre(point.x,centre)-centre
      if(!lock.state.planted)point.z+=shift
      const signal=!lock.state.planted&&lift>.012?0:pose.curves[i]
      const {anchor,weight:lockWeight,swivelDelta,planted:active}=lock.update(point.toArray(),origin.toArray(),yaw+heading,
        signal,seconds,[0,0,ball[2]])
      const contact=active?lockWeight:0
      support.weight=contact
      if(contact){
        rotation.setFromAxisAngle(up,heading+swivelDelta)
        planted.fromArray(anchor).sub(root).applyAxisAngle(up,-yaw)
        const swivel=MathUtils.smoothstep(Math.abs(swivelDelta),.16,.32)
        const curl=Math.max(.08*swivel,pitch>0?MathUtils.clamp(flex-pitch,0,.08):0)
        if(curl>0){
          lever.set(0,0,ball[2])
          planted.add(v.copy(lever).applyQuaternion(rotation))
          rotation.setFromAxisAngle(up,heading+swivelDelta*(1-MathUtils.smoothstep(curl,0,.07)))
          planted.sub(lever.applyQuaternion(rotation))
        }
        planted.y=margin-heel[1]
        // Roll about the planted ball as the hip passes the footprint.
        const trail=MathUtils.smoothstep(start.z-planted.z,toe[2],toe[2]+ball[2])
        if(pitch>0||trail>0||swivel>0){
          localHip.copy(start).sub(planted).applyQuaternion(q.copy(rotation).invert())
          const reach=start.distanceTo(end)
          arm.copy(hinge).negate()
          const bend=Math.min(maxToeFlex,Math.max(.14*swivel,pitch+(contactPitch(localHip,hinge,arm,reach)-pitch)*trail))
          if(bend===maxToeFlex){
            support.weight=0
            arm.applyAxisAngle(pitchAxis,bend).sub(forefoot[1])
            const tipPitch=trail*Math.max(0,contactPitch(localHip,toeTip,arm,reach))
            planted.sub(v.copy(toeTip).applyAxisAngle(pitchAxis,tipPitch).sub(toeTip).applyQuaternion(rotation))
            rotation.multiply(q.setFromAxisAngle(pitchAxis,tipPitch))
          }
          const rolled=pivotContact(pose,ankle,tip,planted.toArray(),rotation.toArray(),[1,0,0],bend,{restWeight:1})
          if(curl>0)q.setFromAxisAngle(pitchAxis,-Math.min(maxToeFlex,bend+curl)).toArray(pose.rotations,4*tip)
          planted.fromArray(rolled.position)
          rotation.fromArray(rolled.rotation)
        }else{
          planted.sub(roll.applyAxisAngle(up,swivelDelta))
          rotation.multiply(q.setFromAxisAngle(pitchAxis,pitch))
          pose.rotations.set(skeleton.rest.rotations.subarray(4*tip,4*tip+4),4*tip)
        }
        q.fromArray(pose.rotations,4*tip)
        release.weight=contact
        release.offset.copy(planted).sub(target)
        release.turn.copy(orientation).invert().multiply(rotation)
        release.bend.copy(toeRotation).invert().multiply(q)
        toeRotation.slerp(q,contact).toArray(pose.rotations,4*tip)
        orientation.slerp(rotation,contact)
        target.lerp(planted,contact)
      }else if(release.weight){
        release.weight=Math.max(0,release.weight-10*seconds)
        const fade=MathUtils.smoothstep(release.weight,0,1)
        target.addScaledVector(release.offset,fade)
        orientation.multiply(q.identity().slerp(release.turn,fade))
        toeRotation.multiply(q.identity().slerp(release.bend,fade)).toArray(pose.rotations,4*tip)
        applyJointLimits(pose,{bones:[tip],soft:false})
        toeRotation.fromArray(pose.rotations,4*tip)
      }
      // Ease the free shoe towards the next footprint. Limit its travel
      // across the riser while rolling off the previous tread.
      if(!contact&&stride<.99&&Number.isFinite(foot.level)){
        const approach=shift*MathUtils.smoothstep(target.z-start.z,-.04,.1)
        const pz=z-s*target.x+c*target.z
        const pace=MathUtils.lerp(2.5,5,MathUtils.smoothstep(stride,.36,.52))
        const dz=foot.progress+clamp(pz+approach-foot.progress,pace*seconds)-pz
        target.x-=s*dz
        target.z+=c*dz
      }
      // Transform the slope into the shoe's heading frame. A pump at its
      // pitch stop bears on the forefoot instead of driving the heel down.
      const surface=sampleFootSurface(x+c*target.x+s*target.z,z-s*target.x+c*target.z,y)
      const [nx,ny,nz]=surface.normal
      const a=yaw+angles.setFromQuaternion(orientation,'YXZ').y
      const k=1-Math.exp(-26*seconds)
      foot.tilt+=(Math.atan2(nx*Math.sin(a)+nz*Math.cos(a),ny)-foot.tilt)*k
      foot.bank+=(Math.asin(nz*Math.sin(a)-nx*Math.cos(a))-foot.bank)*k
      if(Math.abs(foot.tilt)+Math.abs(foot.bank)>1e-5){
        angles.x=Math.max(-maxDorsiflexion,angles.x+foot.tilt)
        angles.z=clamp(angles.z+foot.bank,.42)
        orientation.setFromEuler(angles)
      }
      const anticipate=contact?0:MathUtils.smoothstep(lift,.002,.054)
      const surfaceGap=clearance(foot,target,anticipate)
      const floor=target.y+margin-surfaceGap
      const swing=Math.max(0,lift-margin,target.y-end.y+lift-margin)
      target.y=floor+(1-contact)*swing
      if(!contact&&stride<.99&&Number.isFinite(foot.level)){
        const limit=foot.level+3.4*seconds
        if(target.y+y>limit){
          // Keep the toe behind the vertical face until the swing has
          // cleared it. Raising to the whole tread in one tick would pop.
          behindRiser(foot,target,limit)
          target.y=Math.max(limit-y,target.y+margin-clearance(foot,target))
        }
      }
      target.y=Math.max(target.y,foot.level-y-(contact?4.5:3.4)*seconds)
      // A free shoe must not chase the bottom of a drop.
      if(surface.height<y-.45)target.y=Math.max(target.y,end.y)
      else if(surface.height<y){
        // Start lowering during the approach to a downhill plant, while
        // the supporting knee can still absorb the change in height.
        support.weight=Math.max(support.weight,MathUtils.smoothstep(y-surface.height,0,.06)*
          (1-MathUtils.smoothstep(lift,.015,.15)))
      }
      start.toArray(support.hip)
      target.toArray(support.target)
      const pole=transportPole(support.hip,mid.toArray(),end.toArray(),support.target,[start.x,start.y,start.z+1])
      options.pole[0]=pole[0];options.pole[1]=pole[1];options.pole[2]=pole[2]
      orientation.toArray(options.orientation)
    }
    const lower=pelvisOffset(supports,drop,seconds,{maxDrop:.38,response:65})
    drop=Math.min(lower,drop*Math.exp(-12*seconds))
    pose.translations[3*pelvis+1]+=drop
    for(const {support,length,chain,options} of feet){
      support.hip[1]+=drop
      solve(pose,chain,softenReach(support.hip,support.target,length,softZone),options)
    }
    if(weight<1)blend(ungrounded,pose,weight,pose)
    // Limit projection can change the support point. Correct the affected
    // leg first so the other foot stays down, including on a descent.
    forwardKinematics(pose,model)
    let low=0
    for(const foot of feet){
      let d=solvedGap(pose,foot)
      if(d<-.001){
        if(stride<.99&&!foot.lock.state.planted&&d<-.04){
          end.y=Math.max(end.y,foot.level-y+3.4*seconds)
          behindRiser(foot,end,y+end.y)
          d=clearance(foot,end)
        }
        end.y+=Math.max(0,.0006-d)
        solve(pose,foot.chain,end.toArray(),foot.options)
        forwardKinematics(pose,model)
        d=solvedGap(pose,foot)
      }
      foot.level=y+end.y
      foot.progress=z-s*end.x+c*end.z
      low=Math.min(low,d)
    }
    if(low<0)pose.translations[3*pelvis+1]+=.00035-low
  }
  return {reset,update}
}
