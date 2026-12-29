import {Euler,Matrix4,MathUtils,Quaternion,Vector3} from 'three'
import {boneMask,layer,lookAt,type Vec3,blend as blendPose,copyPose,createAnimator,createInertializer,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {createContactLock} from '@bungine/renderer/animation/contacts'
import {createLimbSolver,pelvisOffset,pivotContact,softenReach,transportPole} from '@bungine/renderer/animation/ik'
import {createMotionWarp,warpStride} from '@bungine/renderer/animation/warping'
import {createInteraction} from '@bungine/renderer/animation/interactions'
import {foregrip,grip,inHand,onTable,palm,reach,type Weapon} from './props.ts'
import {pedestal,capsuleRadius,probeLedge,sampleRootGround,sampleFootSurface,resolveCapsule} from './course.ts'
import type {createRig} from './rig.ts'
import type {loadLibrary,Take} from './library.ts'

type Rig=ReturnType<typeof createRig>
export type Gait=Exclude<Take['gait'],'idle'>
export type MoveInput={x:number,z:number,gait:Gait,facingYaw?:number,jump?:boolean,
  aim?:boolean,pitch?:number,equip?:Weapon|'unarmed',interact?:boolean,fire?:boolean}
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
    const strikes:{tick:number,foot:number}[]=[]
    if((t.loop&&t.gait!=='idle')||(t.gait==='walk'&&t.family==='start')||t.clip.name==='stopWalkLeft'){
      const down=bound.sample(t.loop?(ticks-1)*dt:0,target).curves.map(v=>Number(v>.5))
      for(let i=0;i<ticks;i++){
        bound.sample(i*dt,target).curves.forEach((v,foot)=>{
          if(v>.5&&!down[foot])strikes.push({tick:i,foot})
          down[foot]=Number(v>.5)
        })
      }
    }
    return [t.clip.name,{...t,bound,ticks,closure,apex,strikes}]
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
  let vy=0,slopeLean=0,groundingWeight=1,stride=1,responsiveness=0
  let lateral=0,lastHeading=0,lastGait:Gait='run',moving=false

  const ready=required('combatReady'),slash=required('katanaSlash')
  const upperBodyMask=boneMask(skeleton,{spine:1})
  const upperBlend=createInertializer(skeleton,{duration:.16})
  const upper=createPose(skeleton),over=createPose(skeleton),scratch=createPose(skeleton)
  const neutral=required('carbineAimNeutral').bound.sample(0)
  const upAim=required('carbineAimUp').bound.sample(0),downAim=required('carbineAimDown').bound.sample(0)
  const leftHand=createInteraction(skeleton,['leftShoulder','leftElbow','leftWrist'])
  const rightHand=createInteraction(skeleton,['rightShoulder','rightElbow','rightWrist'])
  const armMask=boneMask(skeleton,{rightShoulder:1})
  const spineIndex=4*skeleton.index('spine'),chestIndex=4*skeleton.index('chest')
  const spine=new Quaternion(),chest=new Quaternion(),mid=new Quaternion()
  let weapon:Weapon|'unarmed'='unarmed',lastWeapon:Weapon='katana'
  let pickup:{id:Weapon,tick:number}|undefined
  let aiming=false,aimingLastTick=false,aimYaw=0,aimPitch=0,warp=0,turning=false,stanceYaw=0
  let recoil=Infinity,upperWeight=0,shoulder=0,offset=0
  let upperTake:Bound|undefined

  function equip(id:typeof weapon){
    weapon=id
    if(id!=='unarmed')lastWeapon=id
    recoil=Infinity
  }

  function nearTable(){
    return y<.2&&Math.abs(x-pedestal.x)<pedestal.width/2+.66&&
      Math.abs(z-pedestal.z-pedestal.depth/2)<pedestal.depth/2+.83
  }

  function command(input:MoveInput){
    aimingLastTick=aiming
    aiming=!!input.aim
    aimYaw=input.facingYaw??(aiming&&aimingLastTick?aimYaw:yaw)
    aimPitch=clamp(input.pitch??0,35*degree)
    recoil++
    if(input.equip){
      if(take===slash&&input.equip!==weapon)tick=slash.ticks
      pickup=undefined
      equip(input.equip)
    }
    if((take===slash&&tick<slash.ticks)||take.family==='traversal')return
    if(!input.equip&&input.interact&&!pickup){
      if(nearTable()){
        const front=z<=pedestal.z+pedestal.depth/2
        const id=weapon==='katana'?'carbine':weapon==='carbine'?'katana':front?'katana':'carbine'
        pickup={id,tick:0}
        recoil=Infinity
      }else equip(weapon==='unarmed'?lastWeapon:'unarmed')
    }
    if(pickup){
      pickup.tick++
      if(pickup.tick===16)equip(pickup.id)
      if(pickup.tick===33)pickup=undefined
    }else if(input.fire&&weapon==='carbine'&&recoil>=7)recoil=0
  }

  // Split the pelvis-to-target twist across two joints, preserving the exact
  // model rotation of the chest. The spine alone has a 30 degree twist stop.
  function distributeTwist(){
    spine.fromArray(pose.rotations,spineIndex)
    chest.fromArray(pose.rotations,chestIndex).premultiply(spine)
    // The spine can take 0.52 rad and the chest 0.61 rad.
    const angle=wrap(2*Math.atan2(spine.y,spine.w))
    mid.setFromAxisAngle(up,-.54*angle).multiply(spine)
    mid.toArray(pose.rotations,spineIndex)
    chest.premultiply(mid.invert()).toArray(pose.rotations,chestIndex)
  }

  function composeUpper(seconds:number){
    const active=take!==slash&&take.family!=='traversal'
    const reaching=pickup&&pickup.tick<=18
    const next=!active?undefined:reaching?required('tablePickup'):
      weapon==='carbine'?required('carbineAimNeutral'):
      weapon==='katana'?required(aiming||nearTable()?'katanaGuard':'katanaCarry'):aiming?ready:undefined
    // Stage 2. Record the full body on either side of a cut, so a dash can
    // return straight to a moving guard without restarting the legs.
    if(!next){
      if(upperTake&&active){
        upperBlend.transition(pose,.14)
        upperWeight=1
      }
      upperTake=undefined
      upperBlend.update(pose,seconds,upper)
      upperWeight=active?Math.max(0,upperWeight-seconds/.14):0
      if(upperWeight)layer(pose,upper,{weight:upperWeight,mask:upperBodyMask,space:'model',curves:false},pose)
      shoulder=offset=0
      return
    }
    next.bound.sample(pickup&&reaching?pickup.tick*dt:0,over)
    if(next!==upperTake){
      upperBlend.transition(over,reaching?.105:pickup?.235:.16)
      upperTake=next
    }
    upperBlend.update(over,seconds,upper)
    upperWeight=Math.min(1,upperWeight+seconds*12)
    // Ease out of a sideways guard without snapping the stock to the hips.
    offset=aiming&&!pickup?wrap(aimYaw-yaw):offset*Math.exp(-seconds*19)
    adjustment.setFromAxisAngle(up,offset).toArray(upper.rotations,0)
    layer(pose,upper,{weight:upperWeight,mask:upperBodyMask,space:'model',curves:false},pose)

    // Stage 3. Keep a single reference for both signed pitch and the recoil
    // delta. Pitch is positive looking up, whereas local +X looks down.
    const armed=weapon==='carbine'&&!reaching
    shoulder+=clamp(Number(armed&&aiming)-shoulder,seconds*7)
    if(armed){
      const pitch=MathUtils.lerp(-23*degree,aimPitch,shoulder)
      const weight=Math.abs(pitch)/(35*degree)*upperWeight
      layer(pose,pitch>0?upAim:downAim,{additiveFrom:neutral,weight,mask:upperBodyMask},pose)
      if(recoil<=14){
        required('carbineRecoil').bound.sample(recoil*dt,over)
        layer(pose,over,{additiveFrom:neutral,mask:upperBodyMask},pose)
      }
    }
    distributeTwist()
    if(aiming&&!pickup){
      const gaze:Vec3=[Math.sin(offset)*20,1.57+Math.tan(aimPitch)*20,Math.cos(offset)*20]
      lookAt(pose,'neck',gaze,{weight:.43*upperWeight,scratch})
      lookAt(pose,'head',gaze,{weight:upperWeight,scratch})
    }

    // Stage 4. Reach in model space, then derive the secondary socket from
    // the actual primary hand. The terrain pass moves both hands together.
    if(pickup&&pickup.tick>=6&&pickup.tick<26){
      const table=onTable(pickup.id)
      const p=new Vector3(...table.position).sub(new Vector3(x,y,z)).applyAxisAngle(up,-yaw)
      // An approach from the side, a moving pickup or a swap across the
      // pedestal can put the socket behind the shoulder. Keep the reach
      // inside the common arm span and snap the prop to the hand there.
      const front=pickup.id==='katana',facing=front?0:Math.PI
      p.x=MathUtils.clamp(p.x,-.30,front?-.10:-.19)
      p.z=MathUtils.clamp(p.z,.35,.48)
      const lift=Math.max(0,pickup.tick-16)
      p.y+=Math.min(.28,.046*lift)
      p.z-=Math.min(.14,.021*lift)
      const q=new Quaternion().setFromAxisAngle(up,-facing-clamp(wrap(yaw-facing),.12))
        .multiply(new Quaternion(...table.rotation))
        .multiply(adjustment.setFromAxisAngle(up,-lift*.036))
        .multiply(grip[pickup.id].clone().invert())
      const weight=Math.min(1,(pickup.tick-6)/9,(26-pickup.tick)/7)
      copyPose(pose,over)
      reach(over,'right',p,q,palm,front?new Vector3(-1.5,1.2,-.65):new Vector3(-.3,.1,-.65))
      applyJointLimits(over,limits)
      // Preserve the projected wrist at its natural stop, then close any
      // remaining palm gap before the rigid snap at peak extension.
      const wrist=4*skeleton.index('rightWrist')
      for(let i=0;i<2;i++){
        q.fromArray(forwardKinematics(over,scratch).rotations,wrist)
        rightHand.solve(over,{position:p.toArray(),rotation:q.toArray()},
          {position:[0,0,0],rotation:[0,0,0,1],palm},{limits:true})
      }
      layer(pose,over,{weight,mask:armMask},pose)
    }
    if(armed){
      const prop=inHand(forwardKinematics(pose,scratch),'carbine')
      leftHand.solve(pose,prop,foregrip,{limits:true,weight:pickup?(pickup.tick-18)/15:upperWeight})
    }
  }

  function sample(){
    take.bound.sample(tick*dt,target,{loop:take.loop,inPlace:'root'})
    return target
  }
  function update(seconds:number,angle:number,spin:number){
    sample()
    if(take===heavy&&!inFlight&&impact<1){
      light.bound.sample(tick*dt,impactPose,{inPlace:'root'})
      blendPose(impactPose,target,impact,target)
    }else if(impact>.15&&take===light){
      heavy.bound.sample(tick*dt,impactPose,{inPlace:'root'})
      blendPose(target,impactPose,impact,target)
    }
    blend.update(target,seconds,pose)
    pose.curves.set(target.curves)
    const response=1-Math.exp(-seconds*10)
    look+=(clamp(angle*.38,.46)-look)*response
    bank+=(clamp(-spin*speed*.018,.125)-bank)*response
    for(const [i,j] of aim.entries()){
      const twist=look*(i===0?.23:i===1?.42:.35)
      const lean=bank*(i===0?1:-.28)
      joint.fromArray(pose.rotations,j).multiply(adjustment.setFromEuler(euler.set(i===0?slopeLean:i===2?slopeLean*.35:0,twist,lean,'YXZ')))
        .toArray(pose.rotations,j)
    }
    composeUpper(seconds)
    applyJointLimits(pose,limits)
    // During the landing blend, adapt to terrain relative to the incoming
    // floor. Including the remaining flight height here pulls the legs
    // straight and lowers the pelvis before contact.
    const groundY=inFlight&&groundingWeight?sampleRootGround(x,z,y).height:y
    // A new side step must not inherit a world anchor from the old stance.
    const aimingOnFoot=aiming&&take!==slash&&take.family!=='traversal'
    const lockScale=aimingOnFoot?Number(age>9):MathUtils.clamp(1-responsiveness*(.32+.65*MathUtils.smoothstep(Math.abs(steer),1.2,6)),.08,1)
    ground.update(pose,x,groundY,z,yaw,seconds,groundingWeight,
      {stride,grade:take.grade,lockScale,vx,vz,warp,aiming:aimingOnFoot})
  }
  function reset(startX=0,startZ=0,heading=0){
    take=idle
    tick=age=speed=vx=vy=vz=look=bank=slopeLean=turnRate=steer=lateral=lastHeading=0
    x=startX;z=startZ;yaw=heading
    y=sampleRootGround(x,z,Infinity).height
    groundingWeight=stride=1
    inFlight=false;obstacle=undefined;impact=0
    moving=turning=aiming=aimingLastTick=false
    stanceYaw=yaw
    weapon='unarmed';lastWeapon='katana';pickup=upperTake=undefined
    aimPitch=upperWeight=shoulder=offset=warp=0;aimYaw=yaw;recoil=Infinity
    upperBlend.reset()
    ground.reset()
    blend.reset()
    update(0,0,0)
    copyPose(pose,previous)
  }

  function match(goal:number,angle:number,allow:(t:Bound,time:number)=>boolean){
    const trajectory=predict(vx,vz,yaw,goal,angle)
    const result=db.search({pose,previous,dt,trajectory},{
      eligible:(clip,time)=>allow(required(clip.name),time),
      continuation:['traversal','slope','combat','strafe'].includes(take.family)?undefined:{clipId:take.clip.name,time:tick*dt},
      transitionCost:MathUtils.lerp(.32,.08,responsiveness),
      weights:{positions:1.4,velocities:.8,curves:1.8,trajectory:.7,facing:.32}
    })
    if(!result)throw Error('No eligible locomotion sample after '+take.clip.name)
    if(!result.continued&&!(take.loop&&result.clip===take.clip))return {name:result.clip.name,time:result.time}
  }

  // Preserve the loaded leg and its progress to the next strike. The
  // slopes have different step lengths, cadence and double-support times.
  function walkPhase(next:Bound){
    const {strikes,ticks}=take
    let i=strikes.length-1
    while(i>0&&strikes[i].tick>tick)i--
    if(strikes[i].tick>tick)i=strikes.length-1
    const from=strikes[i],to=strikes[(i+1)%strikes.length]
    const progress=((tick-from.tick+ticks)%ticks)/((to.tick-from.tick+ticks)%ticks)
    const j=next.strikes.findIndex(s=>s.foot===from.foot)
    const start=next.strikes[j].tick,end=next.strikes[(j+1)%next.strikes.length].tick
    const at=start+progress*((end-start+next.ticks)%next.ticks)
    return {name:next.clip.name,time:Math.round(at)%next.ticks*dt}
  }

  function decide(input:MoveInput,strength:number,angle:number,change:number){
    const {family,gait,closure}=take
    const r=responsiveness
    const goal=pace[input.gait]*strength
    const settled=take===idle||family==='turn'||(family==='stop'&&(tick>=closure||r>=.5)&&speed<MathUtils.lerp(.08,.48,r))
    if(!strength){
      if(family==='turn'&&tick<take.ticks-42&&r<.5)return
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
      const leadOut=pose.curves.some(v=>v<.5)?MathUtils.lerp(blendSeconds,.08,r):0
      return match(0,0,(t,time)=>t.family==='stop'&&t.gait===braking&&time+leadOut<t.closure*dt)
    }
    const launch=()=>{
      if(r>=.65)return match(goal,0,t=>t.loop&&t.gait===input.gait)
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
    const holdApex=Math.round(MathUtils.lerp(26,0,r))
    if(corner&&!redirected&&r<.65&&tick<take.ticks-42&&(tick<take.apex+holdApex||speed<pace[gait]*strength*.86))return
    if(family==='start'&&!redirected&&!changed&&speed<pace[gait]*strength*(gait==='walk'?.76:.91)*(1-.72*r)&&tick<take.ticks-42)return
    // Near the planted pause, a new lateral command can launch off the
    // supporting foot. A full reversal still needs the planted pivot.
    if(speed<.65&&(family==='stop'||(family==='start'&&(changed||redirected))||
      (family==='pivot'&&redirected&&sector(angle)!==180)))return launch()
    const direction=corner&&Math.abs(change)>=135*degree&&Math.abs(angle)>90*degree?180:sector(angle)
    const current=family==='transition'||family==='pivot'||family==='stop'
      ?speed>4.05?'sprint':speed>2.1?'run':'walk'
      :gait
    if(direction&&(!corner||redirected)){
      if(r>=.55)return match(goal,0,t=>t.loop&&t.gait===input.gait)
      const action=direction===180?'pivot':'cut'
      // Keep the approach to a fast planted reversal. A walk already
      // rounding a corner can join the turn closer to its apex.
      const approach=direction===180&&current!=='walk'?32:14
      const rounding=current==='walk'&&(family==='cut'||family==='arc')
      return match(goal,angle,(t,time)=>t.family===action&&t.gait===current&&
        (direction===180||t.angle*angle>0)&&time<=(t.apex-approach)*dt&&
        (!rounding||time>=(t.apex-31)*dt))
    }
    if(family==='transition'&&!changed&&!redirected&&r<.55&&tick<take.ticks-42&&Math.abs(speed-pace[gait]*strength)>.18*strength)return
    if(input.gait==='walk'&&gait==='walk'&&(take.loop||family==='start'&&tick>=take.strikes[0].tick)){
      const surface=sampleRootGround(x,z,y)
      const [nx,,nz]=surface.normal
      const incline=-(nx*Math.sin(yaw)+nz*Math.cos(yaw))
      if(Math.abs(incline)>.16||surface.kind==='stairs'&&Math.abs(incline)>.04){
        const next=required(incline>0?'walkUp':'walkDown')
        if(next===take)return
        return walkPhase(next)
      }
      if(family==='slope')return walkPhase(required('walk'))
    }
    if(take.loop&&!changed&&!redirected&&age<Math.round(MathUtils.lerp(9,2,r)))return
    const from=family==='transition'&&changed&&gait!=='run'?current:gait
    if(from!==input.gait&&family!=='stop'){
      if(r>=.65)return match(goal,0,t=>t.loop&&t.gait===input.gait)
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

  type Obstacle=NonNullable<ReturnType<typeof probeLedge>>
  const gravity=9.81,touchdown=58
  // Flat sprint impacts are below 4.1 m/s even on the next simulation
  // tick. A walk off the lowest clamber deck (1.1 m) reaches 4.65 m/s.
  const landingImpact=(speed:number)=>MathUtils.clamp((speed-4.2)/.4,0,1)
  const light=required('standingJump'),running=required('runningJump'),sprinting=required('sprintJump'),heavy=required('drop')
  const impactPose=createPose(skeleton)
  const armModel=createPose(skeleton),freeArm=createPose(skeleton)
  const hands=(['left','right'] as const).map(side=>({
    side,
    s:side==='left'?1:-1,clavicle:4*skeleton.index(side+'Clavicle'),
    solve:createInteraction(skeleton,[side+'Shoulder',side+'Elbow',side+'Wrist']).solve
  }))
  function crossing(ledge:Obstacle){
    const vault=ledge.kind==='vault'
    const origin={x,y,z,yaw},[nx,,nz]=ledge.normal,[ex,top,ez]=ledge.edge
    const facing=yaw+wrap(Math.atan2(-nx,-nz)-yaw)
    const distance=vault?.82:.79
    function path(frame:number){
      const [,rise,travel]=take.bound.rootMotion('root',0,frame*dt).translation
      return {x:origin.x+travel*Math.sin(origin.yaw),y:origin.y+rise,z:origin.z+travel*Math.cos(origin.yaw),yaw:origin.yaw}
    }
    // Finish steering before loading the palm, then keep the lip fixed.
    const plant=vault?20:14
    // When already against the wall, make room for the knees on the
    // loading step, before the free shoe swings past the near corner.
    const gap=(x-ex)*nx+(z-ez)*nz
    const approach=MathUtils.lerp(10,plant,MathUtils.smoothstep(gap,capsuleRadius,distance))
    const entry=path(approach)
    const offset=Math.hypot(entry.x-x,entry.z-z)-distance
    const align=createMotionWarp(0,approach,entry,{x:ex-nx*offset,y:entry.y,z:ez-nz*offset,yaw:facing})
    const clearance=ledge.depth+capsuleRadius+.29
    const settle=vault?createMotionWarp(29,41,align(41,path(41)),
      {x:ex-nx*clearance,y:origin.y,z:ez-nz*clearance,yaw:facing}):undefined
    function support(){
      const forward=(ex-x)*Math.sin(yaw)+(ez-z)*Math.cos(yaw)
      const across=(ex-x)*Math.cos(yaw)-(ez-z)*Math.sin(yaw)
      const prop={position:[across,top-y,forward],rotation:new Quaternion().setFromAxisAngle(up,facing-yaw).toArray()} as const
      for(const {s,clavicle,solve,side} of hands){
        if(vault&&s===1)continue
        // Release the right palm early as the right knee rises past the lip,
        // keeping the left hand supporting the mantle until the hips drive up.
        const contact=plant+(s===1?-1:0),release=vault?28:s===1?57:37
        const fade=vault||s===1?11:8
        const weight=MathUtils.smoothstep(tick,1,contact-2)*(1-MathUtils.smoothstep(tick,release,release+fade))
        if(!weight)continue
        copyPose(pose,freeArm)
        const load=weight*clamp((vy+.9)*.05,.1)
        joint.fromArray(pose.rotations,clavicle).multiply(adjustment.setFromEuler(euler.set(-.3*load,0,-s*load)))
          .toArray(pose.rotations,clavicle)
        const palm=new Quaternion().setFromEuler(euler.set(-Math.PI/2,0,s*Math.PI/2,'ZXY'))
        const reach=1-MathUtils.smoothstep(tick,contact-7,contact)
        const push=MathUtils.smoothstep(tick,release-1,release+9)
        const clearance=.14*reach+(vault?.24:.14)*push
        const width=vault||s===1?.28:.342,depth=(vault?.163:.095)-reach*.32
        const wrist=new Vector3(s*width,.047+clearance,depth-.07).applyQuaternion(new Quaternion(...prop.rotation)).add(new Vector3(...prop.position))
        forwardKinematics(pose,armModel)
        const upper=skeleton.index(side+'Shoulder'),mid=skeleton.index(side+'Elbow'),end=skeleton.index(side+'Wrist')
        const a=position(pose,mid),b=position(pose,end)
        const goal=wrist.sub(position(armModel,upper))
        const flex=Math.acos(MathUtils.clamp((goal.lengthSq()-a.lengthSq()-b.lengthSq()-2*a.x*b.x)/(2*a.y*b.y),-.86,.997))
        const elbow=new Quaternion().setFromAxisAngle(pitchAxis,-flex)
        const axis=a.clone().add(b.applyQuaternion(elbow))
        function plane(line:Vector3,hint:Vector3){
          const z=line.clone().normalize(),x=hint.clone().cross(z).normalize()
          return new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(x,z.clone().cross(x),z))
        }
        const pole=new Vector3(s*.54,-.27,-.55)
        const shoulder=new Quaternion().fromArray(armModel.rotations,clavicle).invert()
          .multiply(plane(goal,pole)).multiply(plane(axis,a).invert())
        shoulder.toArray(pose.rotations,4*upper)
        elbow.toArray(pose.rotations,4*mid)
        // Roll onto the fingertips when the forearm approaches vertical.
        // The wrist stops at its own range, so shift the socket by the
        // remaining projected finger length instead of forcing more flexion.
        const socket={position:[s*width,.036+clearance,depth],rotation:palm.toArray(),palm:[0,-.07,0]} as const
        solve(pose,prop,socket,{limits:true,softZone:.01})
        forwardKinematics(pose,armModel)
        const finger=new Vector3(0,-.165,0).applyQuaternion(joint.fromArray(armModel.rotations,4*end))
        const height=Math.max(.025,.017-finger.y*.60)+clearance
        solve(pose,prop,{position:[s*width-finger.x*.43,height,depth-finger.z*.43],rotation:palm.toArray()},
          {limits:true,softZone:.01})
        blendPose(freeArm,pose,weight,pose)
      }
    }
    return {vault,support,advance(frame:number){
      const aligned=align(frame,path(frame))
      return settle?settle(frame,aligned):aligned
    }}
  }

  let obstacle:ReturnType<typeof crossing>|undefined
  let inFlight=false,impact=0
  function begin(ledge:Obstacle|null,fall:boolean){
    turning=false
    warp=0
    take=ledge?required(ledge.kind==='vault'?'speedVault':ledge.height-y>1.3?'chestClamber':'waistClamber'):
      fall?heavy:speed>=3.8?sprinting:speed>=.8?running:light
    obstacle=ledge?crossing(ledge):undefined
    tick=fall?18:!ledge&&responsiveness?Math.round((take===light?10:5)*responsiveness):0
    inFlight=fall
    vy=impact=0
    age=0
    stride=1
    turnRate=steer=lateral=0
    blend.transition(sample(),fall?.16:MathUtils.lerp(.14,.07,responsiveness))
  }
  function advance(input:MoveInput,strength:number,desired:number){
    copyPose(pose,previous)
    const oldX=x,oldZ=z,oldY=y
    let support=0
    if(obstacle){
      tick++
      const root=obstacle.advance(tick)
      x=root.x;y=root.y;z=root.z;yaw=root.yaw
      vy=(y-oldY)/dt
      support=1-MathUtils.smoothstep(tick,1,9)+MathUtils.smoothstep(tick,obstacle.vault?40:67,obstacle.vault?46:75)
    }else{
      const launch=take===light?16:10
      const impulse=take===light?3.38:take===running?3.60:3.96
      if(!inFlight&&tick===launch){
        vy=impulse
        inFlight=true
      }
      // Carry takeoff momentum. The player can brake into the landing.
      if(!inFlight&&tick>=touchdown){
        const braking=!strength||take===heavy?8:take===light?.9:0
        const retention=1-braking*dt
        vx*=retention;vz*=retention
      }
      const next=resolveCapsule(x+vx*dt,y,z+vz*dt,capsuleRadius,1.78)
      x=next.x;z=next.z
      const floor=sampleRootGround(x,z,y).height
      if(inFlight){
        y+=dt*(vy-.5*gravity*dt)
        vy-=gravity*dt
        // Accept the last few millimetres of clearance on this tick so
        // the authored strike and ground contact arrive together.
        if(y<=floor+.003&&vy<0){
          impact=landingImpact(-vy)
          inFlight=false
          y=floor;vy=0;tick=touchdown
        }else{
          // Rise follows vertical speed. Start unfolding for the predicted
          // surface under the incoming feet, including when jumping off a deck.
          const horizon=(vy+Math.sqrt(Math.max(0,vy*vy+2*gravity*(y-floor))))/gravity
          const landing=sampleRootGround(x+vx*horizon,z+vz*horizon,y).height
          const landingSpeed=Math.sqrt(Math.max(0,vy*vy+2*gravity*(y-landing)))
          const remain=(vy+landingSpeed)/gravity
          // Map ascent and descent separately. Vertical speed passes through
          // zero at the authored apex even when the landing floor is lower.
          const apex=(launch+touchdown)/2
          const phase=take===heavy?touchdown-remain/dt:
            apex-(apex-launch)*vy/(vy>=0?impulse:Math.max(-vy,landingSpeed))
          tick+=MathUtils.clamp(phase-tick,0,1.8)
          // A jump off a deck needs a second foot under the body before
          // impact. Enter the drop in flight, leaving flat catches intact.
          if(take!==heavy&&vy<0&&landingImpact(landingSpeed)>.15){
            take=heavy
            tick=Math.max(18,touchdown-remain/dt)
            blend.transition(sample(),.24)
          }
        }
      }else if(y-floor>.09){
        begin(null,true)
      }else{
        tick++
        y=floor
      }
      support=tick<=launch?1-MathUtils.smoothstep(tick,launch-5,launch):MathUtils.smoothstep(tick,touchdown-6,touchdown)
    }
    groundingWeight+=clamp(support-groundingWeight,.22)
    speed=Math.hypot(x-oldX,z-oldZ)/dt
    slopeLean*=.78
    moving=strength>0;lastHeading=desired;lastGait=input.gait
    age++
    update(dt,0,0)
    obstacle?.support()
    applyJointLimits(pose,limits)
  }
  function done(input:MoveInput){
    if(inFlight)return false
    if(obstacle){
      if(obstacle.vault)return tick>=(input.x||input.z?58:take.ticks)
      return tick>=take.ticks
    }
    const trim=Math.round(8*responsiveness)
    return tick>=(input.x||input.z?Math.min(take.ticks,touchdown+16-trim+Math.round(impact*10)):take.ticks)
  }
  function resume(input:MoveInput,strength:number,angle:number){
    if((take===running||take===sprinting)&&strength){
      const next=required(input.gait)
      const strike=next.strikes.find(s=>s.foot===(take===running?0:1))!
      return {name:next.clip.name,time:strike.tick*dt}
    }
    if(obstacle&&!obstacle.vault){
      const next=required(strength?input.gait:'stopWalkLeft')
      const strike=next.strikes.find(s=>s.foot===0)!
      const leadIn=strength?5:3
      const t=(strike.tick-leadIn+next.ticks)%next.ticks
      return {name:next.clip.name,time:(strength?t:Math.max(0,strike.tick-leadIn))*dt}
    }
    const cruise=speed>1.7?'run':'walk'
    if(!strength&&speed<.6)return {name:'idle',time:0}
    if(!strength)return match(0,angle,(t,time)=>t.family==='stop'&&t.gait===cruise&&time+.18<t.closure*dt)
    if(speed<.8)return match(pace[input.gait]*strength,angle,(t,time)=>t.family==='start'&&
      t.gait===(input.gait==='walk'?'walk':'run')&&Math.abs(t.angle)<.1&&time<=.28)
    return match(pace[input.gait]*strength,angle,t=>t.loop&&t.family===input.gait)
  }

  // In aim the root follows the gait, leaving the chest free to face the
  // camera. Hold the current hemisphere through the 78°–102° overlap.
  function tactical(input:MoveInput,strength:number,desired:number){
    const error=wrap(aimYaw-yaw)
    const angle=wrap(desired-aimYaw)
    const gait=input.gait==='walk'?'walk':'run'
    const side=Math.abs(angle)
    const backward=side>102*degree||side>=78*degree&&
      (Math.abs(error)>15*degree?angle*error>0:take.family==='strafe')
    const direction=backward?wrap(angle-Math.PI):angle
    const limit=48*degree
    const facing=clamp(direction,limit)
    const surface=sampleRootGround(x,z,y)
    const [nx,,nz]=surface.normal
    const incline=-(nx*Math.sin(desired)+nz*Math.cos(desired))
    const ramp=gait==='walk'&&side<78*degree&&Math.abs(incline)>(surface.kind==='stairs'?.04:.16)
    if(moving||!aimingLastTick)stanceYaw=yaw
    const startTurn=!strength&&!turning&&Math.abs(wrap(aimYaw-stanceYaw))>50*degree
    const next=strength?required(backward?gait+'Back':ramp?incline>0?'walkUp':'walkDown':gait):
      startTurn?required(error>0?'turnLeft90':'turnRight90'):turning&&tick<96?take:idle
    if(next!==take||startTurn){
      // Preserve the supporting leg on gait, slope and hemisphere changes.
      let phase=0
      if(next.strikes.length){
        if(take.loop&&take.strikes.length)phase=Math.round(walkPhase(next).time/dt)
        else{
          // Start with the opposite foot under the body, so the leading
          // leg opens into travel instead of dragging across the stance.
          const foot=angle>0?1:0
          const j=next.strikes.findIndex(hit=>hit.foot===foot)
          const from=next.strikes[j].tick,to=next.strikes[(j+1)%next.strikes.length].tick
          phase=Math.round(from+.4*((to-from+next.ticks)%next.ticks))%next.ticks
        }
      }
      take=next
      turning=take.family==='turn'
      tick=startTurn?16:phase
      age=0
      blend.transition(sample(),.15)
    }
    const frames=turning?2:1
    const delta=take.bound.rootMotion('root',tick*dt,(tick+frames)*dt,take.loop)
    // Keep a fixed idle reference so a slow pan can cross the 50° turn
    // threshold even when the moving root has used its twist allowance.
    const turn=turning?heading(delta.rotation):0
    if(!aimingLastTick||!strength)turnRate=0
    if(strength)turnRate+=(clamp((error+facing)*11,4.8)-turnRate)*.48
    yaw+=error-clamp(error-(strength?turnRate*dt:turn),limit)
    if(turning)stanceYaw=yaw
    const residual=strength?direction-facing:0
    warp+=(residual-warp)*.26
    if(Math.abs(warp)<.0001)warp=0
    tick+=frames
    if(take.loop&&tick>=take.ticks)tick=0
    const goal=strength*Math.hypot(delta.translation[0],delta.translation[2])/dt
    speed=strength?speed+clamp(goal-speed,dt*MathUtils.lerp(12,36,responsiveness)):0
    lastHeading=desired
    lastGait=input.gait
    moving=!!strength
    return desired
  }

  function exitAim(input:MoveInput,strength:number){
    const next=strength?required(input.gait):idle
    if(take===next)return
    return next.strikes.length&&take.loop&&take.strikes.length?walkPhase(next):{name:next.clip.name,time:0}
  }

  function combatStep(input:MoveInput,strength:number,desired:number){
    copyPose(pose,previous)
    if((take!==slash||tick>=take.ticks)&&weapon==='katana'&&input.fire&&!pickup){
      // Cut from the displayed guard, including the outgoing arm layer.
      blend.update(pose,0)
      take=slash
      age=tick=warp=0
      turning=false
      if(aiming)yaw+=wrap(aimYaw-yaw)
      blend.transition(sample(),.11)
    }
    let travel=yaw
    if(take===slash&&tick<take.ticks){
      const delta=take.bound.rootMotion('root',tick*dt,(tick+1)*dt)
      speed=Math.abs(delta.translation[2])/dt
      if(delta.translation[2]<0)travel+=Math.PI
      tick++
    }else travel=tactical(input,strength,desired)
    const stairs=sampleRootGround(x,z,y).kind==='stairs'
    const across=MathUtils.smoothstep(Math.abs(warp),0,42*degree)
    const scale=Math.min(stairs&&speed>1.3?.64:1,1-.43*across)
    stride+=(scale-stride)*.3
    vx=Math.sin(travel)*speed*stride
    vz=Math.cos(travel)*speed*stride
    const next=resolveCapsule(x+vx*dt,y,z+vz*dt,capsuleRadius,1.78)
    const floor=sampleRootGround(next.x,next.z,y).height
    if(y-floor>.09){
      begin(null,true)
      advance(input,strength,travel)
      return
    }
    x=next.x;y=floor;z=next.z
    groundingWeight=Math.min(1,groundingWeight+12*dt)
    age++
    slopeLean=bank=look=steer=lateral=0
    update(dt,0,0)
  }

  reset()

  // The two demo rigs share the source take and time, but solve their own
  // bodies and contacts. Either rig can also drive the matcher independently.
  type Cut={name:string,time:number}
  function step(input:MoveInput,shared?:{cut?:Cut}){
    const strength=Math.min(1,Math.hypot(input.x,input.z))
    const desired=strength?Math.atan2(input.x,input.z):input.facingYaw??yaw
    const angle=wrap(desired-yaw),change=moving&&strength?wrap(desired-lastHeading):0
    command(input)
    const leaving=take.family==='traversal'
    if(take===slash&&tick<take.ticks){
      combatStep(input,strength,desired)
      return {}
    }
    if(!leaving&&input.jump&&!pickup)begin(probeLedge(x,y,z,yaw),false)
    if(take.family==='traversal'&&!done(input)){
      advance(input,strength,desired)
      return {}
    }
    const exiting=take===slash||(aimingLastTick&&!leaving)
    if(aiming||weapon==='katana'&&input.fire&&!pickup&&!leaving){
      obstacle=undefined
      vy=impact=0
      combatStep(input,strength,desired)
      return {}
    }
    turning=false
    warp=0
    if(exiting)turnRate=0
    turnRate+=.22*((Math.abs(change)<.12?change/dt:0)-turnRate)
    const cut=shared?shared.cut:exiting?exitAim(input,strength):leaving?resume(input,strength,angle):decide(input,strength,angle,change)
    if(cut){
      obstacle=undefined
      vy=impact=0
      take=required(cut.name)
      tick=Math.round(cut.time/dt)
      age=0
      blend.transition(sample(),MathUtils.lerp(leaving?.24:blendSeconds,leaving?.10:.08,responsiveness))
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
    // Reserve the authored turn. At grounded responsiveness (0), steer only
    // the residual during single support. Higher responsiveness yields more
    // immediate motor turning and acceleration, tolerating controlled slide.
    const r=responsiveness
    const support=(target.curves[0]>.5)!==(target.curves[1]>.5)
    const error=wrap(angle-remaining)
    const arc=family==='arc'?take.angle/take.clip.duration:0
    const lead=family==='arc'?clamp(turnRate-arc,2)*1.5:0
    const rate=clamp(error*MathUtils.lerp(8,24,r)+lead,MathUtils.lerp(4,15,r))*MathUtils.smoothstep(speed,0,MathUtils.lerp(.9,.12,r))
    steer+=(rate-steer)*MathUtils.lerp(.32,.78,r)
    const steerAuth=support?1:r*r
    const correction=moving&&steerAuth>0&&(family!=='pivot'||tick>take.apex+12||r>.5)?steer*steerAuth*dt:0
    const dyaw=take===idle?0:spin+correction
    const distance=Math.hypot(translation[0],translation[2])
    let velocity=distance/dt
    if(family==='stop'){
      // Braking starts on the release tick, including on a rising key or
      // when an interrupted launch was slower than any stop entry.
      velocity=Math.min(velocity,Math.max(0,speed-dt*MathUtils.lerp(.75,11,r)))
    }else if(moving){
      velocity*=strength
      if(r>0)velocity=MathUtils.lerp(velocity,pace[input.gait]*strength,r*.85)
      if(family!=='pivot'&&family!=='cut')velocity=speed+clamp(velocity-speed,dt*MathUtils.lerp(12,36,r))
    }
    let travel=yaw+Math.atan2(translation[0],translation[2])
    if(moving&&((!turn&&family!=='arc')||r>.35)){
      // Remove the forward clips' lateral bias without rotating planted
      // shoes. Limit the correction while the torso catches a new heading.
      travel+=clamp(wrap(desired-travel),MathUtils.lerp(.32,Math.PI,r))-clamp(lateral*1.6,.24)*(1-r)
    }
    if(moving&&(family==='start'||Math.abs(lateral)>.0001)&&Math.abs(change)<.001)
      lateral+=velocity*dt*Math.sin(travel-desired)
    const dx=Math.sin(travel),dz=Math.cos(travel)
    const onStairs=sampleRootGround(x,z,y).kind==='stairs'
    const targetStride=onStairs&&input.gait!=='walk'?.62:1
    if(family==='slope')stride=1
    else stride+=(targetStride-stride)*(1-Math.exp(-10*dt))
    vx=velocity*dx
    vz=velocity*dz
    const next=resolveCapsule(x+vx*dt*stride,y,z+vz*dt*stride,capsuleRadius,1.78)
    const surface=sampleRootGround(next.x,next.z,y)
    if(y-surface.height>.09){
      vx*=stride;vz*=stride
      begin(null,true)
      advance(input,strength,desired)
      return {}
    }
    x=next.x;z=next.z;y=surface.height
    groundingWeight=Math.min(1,groundingWeight+12*dt)
    const [nx,,nz]=surface.normal
    const incline=-(nx*Math.sin(yaw)+nz*Math.cos(yaw))
    const lean=incline<0?Math.min(4*degree,-incline*.26):incline*.26
    if(family==='slope')slopeLean=0
    else slopeLean+=(lean*Math.min(1,velocity)-slopeLean)*.15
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
    get weapon(){return weapon},get aiming(){return aiming},get aimYaw(){return aimYaw},get pitch(){return aimPitch},
    get flash(){return weapon==='carbine'&&recoil<4?1-recoil/4:0},
    get action(){return pickup?'tablePickup':recoil<14?'carbineRecoil':undefined},
    get x(){return x},get y(){return y},get z(){return z},get yaw(){return yaw},get speed(){return speed*stride},
    get groundingWeight(){return groundingWeight},
    get responsiveness(){return responsiveness},
    set responsiveness(v:number){responsiveness=MathUtils.clamp(v,0,1)},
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
      landing:false,tilt:0,bank:0,grade:0,pivot:new Vector3(),onToe:false,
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
      foot.release.weight=foot.tilt=foot.bank=foot.grade=0
    }
    drop=0
  }

  // Sample under each articulated probe, including the free shoe. At the
  // probe's XZ the signed plane distance is dy * normal.y. Divide by
  // normal.y for the vertical ankle correction, never by the root normal.
  function gap(p:Vector3,offset:Vector3){
    const px=root.x+c*(p.x+offset.x)+s*(p.z+offset.z)
    const pz=root.z-s*(p.x+offset.x)+c*(p.z+offset.z)
    const surface=sampleFootSurface(px,pz,root.y)
    return p.y+offset.y-(surface.height-root.y)
  }
  function clearance(foot:Foot,p:Vector3){
    const {hinge,forefoot}=foot
    let low=gap(p,v.copy(heelPoint).applyQuaternion(orientation))
    for(const offset of forefoot){
      v.copy(offset).applyQuaternion(toeRotation).add(hinge).applyQuaternion(orientation)
      low=Math.min(low,gap(p,v))
    }
    return low
  }
  function solvedGap(pose:Pose,foot:Foot){
    end.fromArray(model.translations,3*foot.ankle)
    orientation.fromArray(model.rotations,4*foot.ankle)
    toeRotation.fromArray(pose.rotations,4*foot.tip)
    return clearance(foot,end)
  }

  function update(pose:Pose,x:number,y:number,z:number,yaw:number,seconds:number,weight:number,
    {stride,grade=0,lockScale,vx,vz,warp,aiming}:{
      stride:number,grade?:number,lockScale:number,vx:number,vz:number,warp:number,aiming:boolean
    }){
    if(!weight){reset();return}
    if(weight<1)copyPose(pose,ungrounded)
    forwardKinematics(pose,model)
    root.set(x,y,z)
    c=Math.cos(yaw);s=Math.sin(yaw)
    const distance=Math.hypot(vx,vz)
    const flight=pose.curves.every(v=>v<.5)
    for(let i=0;i<feet.length;i++){
      const foot=feet[i]
      const {hip,knee,ankle,tip,hinge,lock,forefoot,release,support,options}=foot
      if(flight)lock.reset()
      start.fromArray(model.translations,3*hip)
      mid.fromArray(model.translations,3*knee)
      end.fromArray(model.translations,3*ankle)
      orientation.fromArray(model.rotations,4*ankle)
      // Steer the shoe partway with the stride, leaving room at the ankle stop.
      if(warp)orientation.premultiply(q.setFromAxisAngle(up,warp*.28))
      const {x:angle,y:heading}=angles.setFromQuaternion(orientation,'YXZ')
      toeRotation.fromArray(pose.rotations,4*tip)
      const flex=-2*Math.atan(toeRotation.x/toeRotation.w)
      const pitch=Math.min(grade?Math.max(0,angle):angle,Math.max(0,flex))
      const margin=.0006+.0009*Math.min(1,Math.abs(pitch)/.13)
      // Preserve the swing height from the cooked gait. The lock owns
      // horizontal travel only, the surface solver owns vertical reach.
      const height=(p:Vector3)=>end.y+p.y-grade*(end.z+p.z)
      let lift=height(v.copy(heelPoint).applyQuaternion(orientation))
      for(const offset of forefoot){
        lift=Math.min(lift,height(v.copy(offset).applyQuaternion(toeRotation).add(hinge).applyQuaternion(orientation)))
      }
      const pivot=pitch<0?heelPoint:hinge
      roll.copy(pivot).applyAxisAngle(pitchAxis,pitch).sub(pivot).applyAxisAngle(up,heading)
      target.copy(end)
      if(stride<.999||warp){
        target.fromArray(warpStride(end.toArray(),start.toArray(),
          {heading:0,yaw:warp,maxYaw:48*degree,scale:stride,scaleRange:[.5,1]}))
        // Shift the two step lines apart as the stride turns across the hips.
        target.x+=(i?-1:1)*.16*Math.abs(Math.sin(warp))
      }
      point.copy(target).add(roll).applyAxisAngle(up,yaw).add(root).setY(y)
      origin.copy(start).applyAxisAngle(up,yaw).add(root).setY(y)
      const signal=!lockScale||!grade&&!lock.state.planted&&lift>.012?0:pose.curves[i]
      foot.landing=!lock.state.planted&&signal>.5
      const {anchor,weight:lockWeight,swivelDelta,planted:active}=lock.update(point.toArray(),origin.toArray(),yaw+heading,
        aiming?signal>.5:signal,seconds,[0,0,ball[2]])
      const contact=active?lockWeight*lockScale:0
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
        // On uphill slopes and stairs, peel the trailing heel onto the
        // toes much sooner so the back leg pushes off instead of dragging flat.
        const footGround=sampleFootSurface(x+c*planted.x+s*planted.z,z-s*planted.x+c*planted.z,y)
        const uphill=distance?Math.max(0,-(footGround.normal[0]*vx+footGround.normal[2]*vz)/distance):0
        const stairUp=footGround.kind==='stairs'&&uphill>.2
        const early=uphill*.12
        localHip.copy(start).sub(planted).applyQuaternion(q.copy(rotation).invert())
        const shoeYaw=yaw+heading+swivelDelta
        const forward=vx*Math.sin(shoeYaw)+vz*Math.cos(shoeYaw)
        // Behind the hip is a landing, not a push-off, during a backpedal.
        const trail=forward<=.15||localHip.z<=0?0:stairUp
          ?MathUtils.smoothstep(localHip.z,.01,.16)
          :grade?0:MathUtils.smoothstep(localHip.z,toe[2]*stride-early,(toe[2]+ball[2])*stride-early)
        if(pitch>0||trail>0||swivel>0){
          const reach=start.distanceTo(end)
          arm.copy(hinge).negate()
          const push=stairUp?trail*.52:0
          const bend=Math.min(maxToeFlex,Math.max(.14*swivel,push,pitch+(contactPitch(localHip,hinge,arm,reach)-pitch)*trail))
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
      // Transform the slope into the shoe's heading frame. On visual stairs
      // the treads are horizontal, so keep shoes level on the treads instead
      // of tilting them parallel to the diagonal collision ramp.
      const surface=sampleFootSurface(x+c*target.x+s*target.z,z-s*target.x+c*target.z,y)
      const [nx,ny,nz]=surface.normal
      const a=yaw+angles.setFromQuaternion(orientation,'YXZ').y
      const k=1-Math.exp(-26*seconds)
      const stairFlat=surface.kind==='stairs'
      foot.tilt+=((stairFlat?0:Math.atan2(nx*Math.sin(a)+nz*Math.cos(a),ny))-foot.tilt)*k
      foot.bank+=((stairFlat?0:Math.asin(nz*Math.sin(a)-nx*Math.cos(a)))-foot.bank)*k
      if(Math.abs(foot.tilt)+Math.abs(foot.bank)>1e-5){
        angles.x=Math.max(-maxDorsiflexion,angles.x+foot.tilt)
        if(grade>0&&contact&&angles.x<0){
          // Load the forefoot on the climb. Give the toe hinge the part
          // of the pitch that would otherwise bind a bent knee's ankle.
          const remaining=maxToeFlex+2*Math.atan2(toeRotation.x,toeRotation.w)
          const bend=Math.min(-angles.x,Math.max(0,remaining))
          angles.x+=bend
          toeRotation.multiply(q.setFromAxisAngle(pitchAxis,-bend)).toArray(pose.rotations,4*tip)
          release.turn.multiply(q.setFromAxisAngle(pitchAxis,bend))
          release.bend.multiply(q.setFromAxisAngle(pitchAxis,-bend))
        }
        angles.z=clamp(angles.z+foot.bank,.42)
        orientation.setFromEuler(angles)
      }
      const surfaceGap=clearance(foot,target)
      const floor=target.y+margin-surfaceGap
      const swing=Math.max(0,lift-margin,target.y-end.y+lift-margin)
      target.y=floor+(1-contact)*swing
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
    if(aiming){
      // Keep the swing ankle on its own side of the support shoe. The
      // pelvis sways over the stance foot, so it cannot be the midline.
      const [left,right]=supports
      const axis=v.set(1,0,0).applyQuaternion(q.fromArray(model.rotations,4*pelvis))
      const delta=point.fromArray(left.target).sub(arm.fromArray(right.target))
      const spread=Math.max(0,.09-delta.dot(axis),.07-delta.x)
      if(spread){
        const share=feet[0].landing?1:feet[1].landing?0:left.weight===right.weight?.5:left.weight>right.weight?0:1
        for(const [i,foot] of feet.entries()){
          const shift=spread*(share-i)
          foot.support.target[0]+=shift
          if(foot.landing){
            const [ax,ay,az]=foot.lock.state.anchor
            const heading=angles.setFromQuaternion(q.fromArray(foot.options.orientation),'YXZ').y
            foot.lock.seed([ax+c*shift,ay,az-s*shift],yaw+heading)
          }
        }
      }
    }
    const lower=pelvisOffset(supports,drop,seconds,{maxDrop:.38,response:65})
    drop=Math.min(lower,drop*Math.exp(-12*seconds))
    pose.translations[3*pelvis+1]+=drop
    for(const {support,length,chain,options} of feet){
      support.hip[1]+=drop
      solve(pose,chain,softenReach(support.hip,support.target,length,softZone),options)
    }
    if(weight<1)blendPose(ungrounded,pose,weight,pose)
    // Limit projection can change the support point. Correct the affected
    // leg first so the other foot stays down, including on a descent.
    forwardKinematics(pose,model)
    let low=0
    for(const foot of feet){
      let d=solvedGap(pose,foot)
      // Ankle limits can move a planted probe as pitch changes between
      // the authored ramp and the course. Correct about the lock anchor
      // after projection so swivel and reach compliance still work.
      const {lock,forefoot,hinge,release}=foot
      if(grade&&lock.state.planted){
        const onToe=grade>0||foot.tilt>.05||gap(end,v.copy(heelPoint).applyQuaternion(orientation))>d+.002
        for(let pass=0;pass<3;pass++){
          if(onToe)v.copy(forefoot[grade>0?1:0]).applyQuaternion(toeRotation).add(hinge)
          else v.copy(heelPoint)
          v.applyQuaternion(orientation).add(end).applyAxisAngle(up,yaw).add(root)
            .sub(planted.fromArray(lock.state.anchor)).setY(0)
          if(!pass&&(foot.grade!==grade||foot.onToe!==onToe))foot.pivot.copy(v)
          v.sub(foot.pivot).applyAxisAngle(up,-yaw)
          if(v.lengthSq()<1e-8&&d>=0)break
          end.sub(v)
          release.offset.sub(v)
          end.y+=.0008-clearance(foot,end)
          orientation.toArray(foot.options.orientation)
          solve(pose,foot.chain,end.toArray(),foot.options)
          forwardKinematics(pose,model)
          d=solvedGap(pose,foot)
        }
        foot.onToe=onToe
      }
      foot.grade=lock.state.planted?grade:0
      if(d<-.001&&(!grade||!lock.state.planted)){
        end.y+=Math.max(0,.0006-d)
        if(weight<1)orientation.toArray(foot.options.orientation)
        solve(pose,foot.chain,end.toArray(),foot.options)
        forwardKinematics(pose,model)
        d=solvedGap(pose,foot)
      }
      low=Math.min(low,d)
    }
    if(low<0)pose.translations[3*pelvis+1]+=.00035-low
  }
  return {reset,update}
}
