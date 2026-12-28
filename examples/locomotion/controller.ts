import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {copyPose,createAnimator,createInertializer,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {createContactLock} from '@bungine/renderer/animation/contacts'
import {createLimbSolver,pelvisOffset,pivotContact,softenReach,supportContact,transportPole} from '@bungine/renderer/animation/ik'
import type {createRig} from './rig.ts'
import type {loadLibrary,Take} from './library.ts'

type Rig=ReturnType<typeof createRig>
export type Gait=Exclude<Take['gait'],'idle'>
export type MoveInput={x:number,z:number,gait:Gait,facingYaw?:number}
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
  let take=idle,tick=0,age=0,speed=0,vx=0,vz=0
  let x=0,y=0,z=0,yaw=0,look=0,bank=0,turnRate=0,steer=0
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
      new Quaternion().fromArray(pose.rotations,j).multiply(new Quaternion().setFromEuler(new Euler(0,twist,lean,'YXZ')))
        .toArray(pose.rotations,j)
    }
    applyJointLimits(pose,{soft:false})
    ground.update(pose,x,z,yaw,seconds)
  }
  function reset(){
    take=idle
    tick=age=speed=vx=vz=x=y=z=yaw=look=bank=turnRate=steer=lateral=lastHeading=0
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
    vx=velocity*Math.sin(travel)
    vz=velocity*Math.cos(travel)
    x+=vx*dt
    y+=translation[1]
    z+=vz*dt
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
    get x(){return x},get y(){return y},get z(){return z},get yaw(){return yaw},get speed(){return speed},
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
  const h=hip.clone().sub(pivot)
  const cosine=(h.lengthSq()+arm.lengthSq()-reach*reach)/(2*Math.hypot(h.y,h.z)*arm.length())
  return Math.atan2(h.z,h.y)-Math.atan2(arm.z,arm.y)-Math.acos(Math.min(1,Math.max(-1,cosine)))
}

function createGrounding({skeleton,heel,ball,toe,maxToeFlex}:Rig){
  const model=createPose(skeleton),solve=createLimbSolver(skeleton)
  const toeTip=new Vector3(...toe)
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
    return {hip,knee,ankle,tip,hinge,length,lock,forefoot,release}
  })
  const probes=feet.flatMap(({ankle,tip,forefoot})=>[
    {bone:ankle,offset:heel},...forefoot.map(p=>({bone:tip,offset:p.toArray()}))
  ])
  let drop=0
  function reset(){
    for(const {lock,release} of feet){lock.reset();release.weight=0}
    drop=0
  }
  function update(pose:Pose,x:number,z:number,yaw:number,seconds:number){
    forwardKinematics(pose,model)
    const root=new Vector3(x,0,z)
    const flight=pose.curves.every(v=>v<.5)
    if(flight)for(const foot of feet)foot.lock.reset()
    const supports=feet.map(({hip,knee,ankle,tip,hinge,length,lock,forefoot,release},i)=>{
      const start=position(model,hip),mid=position(model,knee),end=position(model,ankle)
      const orientation=new Quaternion().fromArray(model.rotations,4*ankle)
      const {x:angle,y:heading}=new Euler().setFromQuaternion(orientation,'YXZ')
      const toeRotation=new Quaternion().fromArray(pose.rotations,4*tip)
      // Ignore residual pitch at heel strike until the toe starts flexing.
      const flex=-2*Math.atan(toeRotation.x/toeRotation.w)
      const pitch=Math.min(angle,Math.max(0,flex))
      const clearance=.0006+.0009*Math.min(1,Math.abs(pitch)/.13)
      // Undo the shoe roll to measure the footprint. The lever keeps the
      // ball stationary if the ankle turns past its permitted swivel.
      const pivot=pitch<0?new Vector3(...heel):hinge
      const roll=pivot.clone().applyAxisAngle(pitchAxis,pitch).sub(pivot).applyAxisAngle(up,heading)
      const point=end.clone().add(roll).setY(0).applyAxisAngle(up,yaw).add(root)
      const origin=start.clone().setY(0).applyAxisAngle(up,yaw).add(root)
      // On a cut the incoming foot can already be planted while the
      // inertialized swing is still in the air. Catch it at actual touchdown.
      const height=(p:Vector3)=>p.clone().applyQuaternion(toeRotation).add(hinge).applyQuaternion(orientation).y
      const bottom=()=>Math.min(new Vector3(...heel).applyQuaternion(orientation).y,height(forefoot[0]),height(forefoot[1]))
      const signal=!lock.state.planted&&end.y+bottom()>.012?0:pose.curves[i]
      const {anchor,weight,swivelDelta,planted:active}=lock.update(point.toArray(),origin.toArray(),yaw+heading,
        signal,seconds,[0,0,ball[2]])
      const target=end.clone()
      const contact=active?weight:0
      let support=contact
      if(contact){
        const rotation=new Quaternion().setFromAxisAngle(up,heading+swivelDelta)
        const planted=new Vector3(...anchor).sub(root).applyAxisAngle(up,-yaw)
        // A deliberate swivel lifts BOTH ends of the shoe. Preserve the
        // cooked extra toe flex and let the ankle circle the planted ball.
        const swivel=MathUtils.smoothstep(Math.abs(swivelDelta),.16,.32)
        const curl=Math.max(.08*swivel,pitch>0?MathUtils.clamp(flex-pitch,0,.08):0)
        if(curl>0){
          const lever=new Vector3(0,0,ball[2])
          planted.add(lever.clone().applyQuaternion(rotation))
          rotation.setFromAxisAngle(up,heading+swivelDelta*(1-MathUtils.smoothstep(curl,0,.07)))
          planted.sub(lever.applyQuaternion(rotation))
        }
        planted.y=clearance-heel[1]
        // A stop can leave the stance foot behind the next start's footprint.
        // Roll onto the ball as the hip passes it, keeping the knee bend.
        const trail=MathUtils.smoothstep(start.z-planted.z,toe[2],toe[2]+ball[2])
        if(pitch>0||trail>0||swivel>0){
          const localHip=start.clone().sub(planted).applyQuaternion(rotation.clone().invert())
          const reach=start.distanceTo(end)
          const arm=hinge.clone().negate()
          const lift=contactPitch(localHip,hinge,arm,reach)
          const bend=Math.min(maxToeFlex,Math.max(.14*swivel,pitch+(lift-pitch)*trail))
          if(bend===maxToeFlex){
            // Once the hinge stops, roll the entire shoe about the toe tip.
            // This contact no longer supports the pelvis.
            support=0
            arm.applyAxisAngle(pitchAxis,bend).sub(forefoot[1])
            const tipPitch=trail*Math.max(0,contactPitch(localHip,toeTip,arm,reach))
            planted.sub(toeTip.clone().applyAxisAngle(pitchAxis,tipPitch).sub(toeTip).applyQuaternion(rotation))
            rotation.multiply(new Quaternion().setFromAxisAngle(pitchAxis,tipPitch))
          }
          const rolled=pivotContact(pose,ankle,tip,planted.toArray(),rotation.toArray(),
            [1,0,0],bend,{restWeight:1})
          if(curl>0)new Quaternion().setFromAxisAngle(pitchAxis,-Math.min(maxToeFlex,bend+curl))
            .toArray(pose.rotations,4*tip)
          planted.fromArray(rolled.position)
          rotation.fromArray(rolled.rotation)
        }else{
          planted.sub(roll.applyAxisAngle(up,swivelDelta))
          rotation.multiply(new Quaternion().setFromAxisAngle(pitchAxis,pitch))
          pose.rotations.set(skeleton.rest.rotations.subarray(4*tip,4*tip+4),4*tip)
        }
        const toeGoal=new Quaternion().fromArray(pose.rotations,4*tip)
        release.weight=weight
        release.offset.copy(planted).sub(end)
        release.turn.copy(orientation).invert().multiply(rotation)
        release.bend.copy(toeRotation).invert().multiply(toeGoal)
        toeRotation.slerp(toeGoal,weight).toArray(pose.rotations,4*tip)
        orientation.slerp(rotation,weight)
        target.lerp(planted,weight)
      }else if(release.weight){
        // The lock is gone in flight. Carry its last pose correction in
        // local swing space only, so the knee can unfold over several ticks.
        release.weight=Math.max(0,release.weight-10*seconds)
        const fade=MathUtils.smoothstep(release.weight,0,1)
        target.addScaledVector(release.offset,fade)
        orientation.multiply(new Quaternion().slerp(release.turn,fade))
        toeRotation.multiply(new Quaternion().slerp(release.bend,fade)).toArray(pose.rotations,4*tip)
        applyJointLimits(pose,{bones:[tip],soft:false})
        toeRotation.fromArray(pose.rotations,4*tip)
      }
      // Test the articulated sole even in swing. Keep the same clearance
      // for the heel edges that the clips reserve during roll.
      const floor=clearance-bottom()
      target.y=Math.max(floor,target.y+(floor-target.y)*contact)
      const originHip=start.toArray(),goal=target.toArray()
      const pole=transportPole(originHip,mid.toArray(),end.toArray(),goal,[start.x,start.y,start.z+1])
      return {hip:originHip,target:goal,weight:support,reach:length-softZone,length,
        chain:[hip,knee,ankle] as const,pole,orientation:orientation.toArray()}
    })
    // Meet the shorter reach promptly, then ease back up after toe-off.
    const lower=pelvisOffset(supports,drop,seconds,{maxDrop:.08,response:240})
    drop=flight?0:Math.min(lower,drop*Math.exp(-12*seconds))
    pose.translations[3*pelvis+1]+=drop
    for(const {hip,target,length,chain,pole,orientation} of supports){
      hip[1]+=drop
      const goal=softenReach(hip,target,length,softZone)
      solve(pose,chain,goal,{pole,orientation,limits:true})
    }
    // An ankle at its dorsiflexion limit can rotate the toe back through
    // the plane. Recheck the projected pose, including airborne shoes.
    const lowest=supportContact(forwardKinematics(pose,model),probes).distance
    if(lowest<0)pose.translations[3*pelvis+1]+=.00035-lowest
  }
  return {reset,update}
}
