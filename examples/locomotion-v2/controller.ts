import {MathUtils} from 'three'
import {blend as blendPose,boneMask,copyPose,createInertializer,createPose,layer} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {capsuleRadius,pedestal,probeLedge,sampleRootGround,resolveCapsule} from '../locomotion/course.ts'
import type {createRig} from '../locomotion/rig.ts'
import type {MoveInput as Controls} from '../locomotion/controller.ts'
import {createCombat,slashRecovery} from './combat.ts'
import {createGrounding} from './grounding.ts'
import {horizons,type Library,type Stance} from './library.ts'
import {createPosture} from './posture.ts'
import {createCrossing,type Obstacle} from './traversal.ts'

export type MoveInput=Controls & {crouch?:boolean}
const dt=1/60,degree=Math.PI/180,tail=horizons[horizons.length-1]+dt
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)
const pace={walk:1.5,run:3.2,sprint:4.5},sprintSpeed=5.8
const crouchDepth=.24,standingDepth=.11

export function createController(rig:ReturnType<typeof createRig>,library:Library){
  const {skeleton}=rig,{required,db,idleTake}=library
  const pose=createPose(skeleton),lower=createPose(skeleton),previous=createPose(skeleton),target=createPose(skeleton)
  const ground=createGrounding(rig),blend=createInertializer(skeleton)
  const combat=createCombat(pose,library),crossing=createCrossing(pose),posture=createPosture(skeleton)
  const slash=required('katanaSlash'),slashEnd=29
  const hipHeight=3*skeleton.index('pelvis')+1
  const limits={soft:false,scratch:new Float32Array(12)}
  let take=idleTake,tick=0,x=0,y=0,z=0,yaw=0,speed=0,vx=0,vy=0,vz=0,playRate=1
  let responsiveness=.5,groundingWeight=1,backward=false,untilSearch=0,turnRate=0
  let lastGoal=0,lastTravel=0,lastAim=false,brakeEnd=0

  function sample(){
    return take.bound.sample(tick*dt,target,{inPlace:'root'})
  }
  function update(seconds:number,grade=0){
    sample()
    obstacle?.clearLip(tick,target)
    if(take===heavy&&!inFlight&&impact<1){
      light.bound.sample(tick*dt,impactPose,{inPlace:'root'})
      blendPose(impactPose,target,impact,target)
    }else if(impact>.15&&take===light){
      heavy.bound.sample(tick*dt,impactPose,{inPlace:'root'})
      blendPose(target,impactPose,impact,target)
    }
    // Keep the wrists, velocities and pelvis from the blended locomotion.
    // The weapon and terrain solve must never feed back into matching.
    copyPose(lower,previous)
    blend.update(target,seconds,lower)
    lower.curves.set(target.curves)
    copyPose(lower,pose)
    const stanceActive=!!take.stance&&take!==slash
    posture.applyLower(pose,seconds,combat.weapon,speed,take.stance==='crouch',stanceActive,combat.aiming)
    combat.compose(seconds,take,x,y,z,yaw,speed)
    posture.applyUpper(pose,combat.weapon,speed,stanceActive,combat.aiming)
    applyJointLimits(pose,limits)
    ground.update(pose,x,y,z,yaw,seconds,groundingWeight,vx,vz,grade,!!take.stance)
    if(take.stance==='crouch')combat.clearKnees()
  }

  function reset(startX=0,startZ=0,heading=0){
    take=idleTake
    x=startX;z=startZ;yaw=heading
    y=sampleRootGround(x,z,Infinity).height
    tick=speed=vx=vy=vz=impact=untilSearch=turnRate=lastGoal=brakeEnd=0
    playRate=1
    lastTravel=yaw
    groundingWeight=1
    lastAim=backward=inFlight=false
    obstacle=undefined
    combat.reset(yaw)
    posture.reset()
    ground.reset()
    blend.reset()
    update(0)
    copyPose(lower,previous)
  }

  // Predict a damped velocity in world space. Carry the last sampled height
  // forward in small steps so a steep stair flight is not mistaken for a wall.
  function predict(goal:number,travel:number,angle:number){
    const gx=goal*Math.sin(travel),gz=goal*Math.cos(travel)
    const rate=(speed>goal||vx*gx+vz*gz<0?15:11)+responsiveness*10
    const c=Math.cos(yaw),s=Math.sin(yaw)
    let height=y,px=0,pz=0
    return horizons.map(horizon=>{
      const t=rate*horizon,decay=Math.exp(-t)
      const integral=(2-(2+t)*decay)/rate
      const dx=gx*horizon+(vx-gx)*integral,dz=gz*horizon+(vz-gz)*integral
      const turn=angle*(1-(1+t)*decay)
      height=sampleRootGround(x+(px+dx)/2,z+(pz+dz)/2,height).height
      height=sampleRootGround(x+dx,z+dz,height).height
      px=dx;pz=dz
      // Cap the rise at the guide for this pace. Steeper queries can
      // choose a fast run just to match the requested elevation.
      const climb=combat.aiming&&goal>1.5?.18:.24
      const rise=Math.min(height-y,climb*Math.hypot(dx,dz))
      return {horizon,position:[c*dx-s*dz,rise,s*dx+c*dz],facing:[Math.sin(turn),Math.cos(turn)]}
    })
  }

  function match(stance:Stance,goal:number,travel:number,angle:number){
    const time=tick*dt,r=responsiveness
    const end=time>=take.clip.duration-tail
    const changed=take.stance!==stance
    const steering=Math.abs(wrap(travel-lastTravel))
    const reversal=goal>0&&lastGoal>0&&steering>1.2
    const inputChanged=lastAim!==combat.aiming||Math.abs(lastGoal-goal)>.35||reversal
    lastGoal=goal;lastTravel=travel;lastAim=combat.aiming
    // Let a change of level play through until the *blended* pelvis reaches
    // the new stride range. Reversing the command may interrupt either way.
    const transition=take.role==='transition'
    const depth=skeleton.rest.translations[hipHeight]-lower.translations[hipHeight]
    if(transition&&!changed&&!end&&(stance==='crouch'?depth<crouchDepth:depth>standingDepth))return
    if(goal||changed||!take.stance)brakeEnd=0
    if(time<brakeEnd)return
    brakeEnd=0
    if(!changed&&!inputChanged&&!transition&&!end&&--untilSearch>0)return
    untilSearch=Math.round(7-4*r)
    const braking=!goal&&speed>.22,launch=goal>.25&&speed<.25
    const cuttingNow=take.role==='cut'&&!changed&&!end&&goal>.2&&steering<.55&&Math.abs(angle)>.32
    if(cuttingNow)return
    const urgent=changed||end||braking||launch||reversal||Math.abs(goal*playRate-speed)>.9
    const steadyAim=combat.aiming&&goal>0&&!inputChanged&&steering<.08&&Math.abs(angle)<.15
    const changingHeight=changed&&!!take.stance&&(take.stance==='crouch'||stance==='crouch')
    const trajectory=predict(goal,travel,angle)
    const endRise=trajectory[trajectory.length-1].position[1]
    const onSlope=stance==='standing'&&!combat.aiming&&goal>.3&&goal<pace.sprint&&Math.abs(endRise)>.045
    const cutting=stance==='standing'&&!combat.aiming&&goal>.3&&(reversal||Math.abs(angle)>.85)
    const stopping=braking&&stance==='standing'&&!combat.aiming&&!changed&&!transition
    const idleState=!goal&&Math.abs(angle)<.2&&!braking&&stance==='standing'&&!combat.aiming
    const turnInPlace=!goal&&Math.abs(angle)>=.2&&!braking&&stance==='standing'&&!combat.aiming
    const path=combat.aiming||stance==='crouch'?4.8:1.8+.8*r
    const level=stance==='crouch'?'standToCrouch':'crouchToStand'
    const variant=level+(!goal?'':goal<=1.7?'Walk':'Jog')
    const start=stance==='crouch'?1.0:.7
    const poseWeight=changingHeight||transition?1:urgent?.14:.55
    const runSearch=(strict:boolean)=>db.search({pose:lower,previous,dt,trajectory},{
      eligible:(clip,t)=>{
        const next=required(clip.name)
        if(next.stance!==stance||t>=clip.duration-tail)return false
        if(changingHeight)return clip.name===variant&&t>=start-.15&&t<=start+.25
        if(next.role==='transition')return false
        if(strict){
          if(idleState)return next.role==='idle'&&t<1.6
          if(turnInPlace)return next.role==='idle'
          if(stopping)return next.role==='stop'
          if(onSlope)return next.role==='slope'
          // Flat-ground hybrid states never pull slope or stop clips.
          if(next.role==='slope'||next.role==='stop'||next.role==='idle')return false
          if(cutting){
            if(next.role!=='cut'&&next.role!=='combo')return false
            if(speed>3.6&&next.speedTier!=='fast'&&next.speedTier!=='run')return false
            if(speed<2.0&&next.speedTier==='fast')return false
            // Enter right into the plant-and-push launch window so the full sharp reversal plays out.
            return t>=.30&&t<=.85
          }
          if(launch&&stance==='standing'&&!combat.aiming)return next.role==='start'||next.role==='move'
          const localSpeed=next.speeds![Math.round(t*30)]
          if(goal>.5&&(speed>.5||stance==='crouch')&&Math.abs(angle)<.6&&localSpeed<goal*.55)return false
          if(!goal&&stance!=='standing')return localSpeed<.25
        }
        if(clip!==take.clip)return true
        if(!end&&Math.abs(t-time)<1e-6)return true
        return t>time+.15||t<time-.65
      },
      continuation:!changed&&!end&&(strict?!(stopping&&take.role!=='stop')&&!(onSlope&&take.role!=='slope')&&!(!onSlope&&take.role==='slope'):true)
        ?{clipId:take.clip.name,time}:undefined,
      transitionCost:urgent?0:stance==='crouch'?.85:steadyAim?.52-.12*r:.24-.17*r,
      weights:{trajectory:path,facing:combat.aiming?1.05:path,elevation:onSlope?14:4,positions:poseWeight,
        velocities:poseWeight*.55,curves:poseWeight*.56}
    })
    const result=runSearch(true)??runSearch(false)
    if(!result)throw Error('No eligible motion for '+stance)
    if(stopping&&required(result.clip.name).role==='stop')brakeEnd=Math.min(result.clip.duration-tail,result.time+.75)
    if(result.continued)return
    const fromSlash=take===slash
    const hemisphere=changed&&(take.stance==='backpedal'||stance==='backpedal')
    take=required(result.clip.name)
    tick=Math.round(result.time/dt)
    const entry=sample()
    blend.transition(entry,fromSlash?.22:hemisphere||changingHeight||transition?.22:stopping?.16-.06*r:.24-.11*r)
  }

  function move(input:MoveInput,strength:number,travel:number){
    const {aiming,aimYaw}=combat
    const rel=wrap(travel-aimYaw),side=Math.abs(rel)
    const walk=input.gait==='walk'
    const limit=(input.crouch?28:43)*degree
    const forward=Math.max(0,Math.cos(rel))
    const aimSprint=aiming&&input.gait==='sprint'&&!input.crouch&&strength>.1&&forward>.55
    const aimRun=1.7+1.1*forward**2
    const tactical=walk?1.2:aimSprint?pace.sprint:aimRun
    const requested=strength*(input.crouch?walk?1.15:1.75:aiming?tactical:pace[input.gait])
    const goal=requested
    const weightScale=posture.speedScale
    const targetSpeed=(input.gait==='sprint'&&!input.crouch&&(!aiming||aimSprint)?strength*sprintSpeed:goal)*weightScale
    backward=aiming&&!input.crouch&&goal>=.15&&side>(backward?92:108)*degree
    // Both upright hemispheres share the exit from crouch. Keep matching
    // its standing destination until the pelvis has risen into stride range.
    const rising=take.stance==='crouch'||take.clip.name.startsWith('crouchToStand')&&
      lower.translations[hipHeight]<skeleton.rest.translations[hipHeight]-standingDepth
    const stance=input.crouch?'crouch':backward&&!rising?'backpedal':'standing'
    const opening=goal<.15?(input.crouch?-22:-28)*degree:clamp(backward?wrap(rel-Math.PI):rel,limit)
    const facing=aiming&&!aimSprint?aimYaw+opening:input.crouch?input.facingYaw??yaw:travel
    const angle=wrap(facing-yaw)
    match(stance,goal,travel,angle)
    // Scale playback rate smoothly to hold consistent world speed across flat ground,
    // slopes and stairs while keeping feet locked 1:1 with root displacement.
    const steadyMove=goal>.4&&Math.abs(angle)<.45&&take.stance==='standing'&&
      (take.role==='move'||take.role==='slope'||take.role==='combo')
    let targetRate=1
    if(steadyMove){
      const base=take.bound.rootMotion('root',tick*dt,(tick+1)*dt).translation
      const baseSpeed=Math.hypot(base[0],base[2])/dt
      if(baseSpeed>.5)targetRate=MathUtils.clamp(targetSpeed/baseSpeed,.85,1.38)
    }
    playRate+=(targetRate-playRate)*(1-Math.exp(-10*dt))
    const {translation,rotation}=take.bound.rootMotion('root',tick*dt,(tick+playRate)*dt)
    const [dx,dy,dz]=translation
    const spin=wrap(2*Math.atan2(rotation[1],rotation[3]))
    const r=responsiveness
    const distance=Math.hypot(dx,dz)
    const turning=aiming&&!aimSprint?clamp(angle*14,5.7+.5*r):clamp(angle*(7+9*r),4+7*r)
    const inCut=take.role==='cut'&&!aiming&&!input.crouch&&Math.abs(angle)>.2
    // During a real SOMA cut clip, let the animation's actual root spin drive the turn
    // with only a gentle Feel-scaled assist so the feet visibly step through the pivot.
    const spinBlend=MathUtils.smoothstep(Math.abs(angle),.22,.8)
    const desiredTurn=aiming&&!aimSprint?turning:
      inCut?spin/dt+clamp(angle*(.25+.9*r),.25+.8*r):
      spin/dt*.35*spinBlend+turning*.85
    turnRate+=(desiredTurn-turnRate)*(aiming&&!aimSprint?.35:inCut?.45:.26+.3*r)
    if(aiming&&!aimSprint)turnRate=clamp(turnRate,5.7+.5*r)
    yaw+=turnRate*dt
    if(aiming&&!aimSprint&&Math.abs(angle)<=Math.abs(turnRate*dt)&&angle*turnRate>=0){
      yaw+=wrap(facing-yaw)
      turnRate=0
    }
    // Preserve the matched cadence and its changes of speed, steering the
    // small residual between the selected root velocity and the stick.
    const measured=distance/dt
    // Keep the incoming direction on release. The measured braking step
    // carries the hips over the plant until only idle sway remains.
    const turn=aiming||input.crouch||inCut?0:MathUtils.smoothstep(Math.abs(angle),.5,2.3)
    const paceGoal=targetSpeed
    // Trust MotionBricks' playRate-matched foot speed 1:1 on flat and slopes so feet never slide.
    const rootDriven=inCut||(!aiming&&!input.crouch&&goal>=pace.walk&&Math.abs(angle)<.45)||aimSprint
    const stride=rootDriven?measured:MathUtils.lerp(measured,paceGoal,aiming?.84:.25+.5*r)
    const pivot=aiming||input.crouch||inCut?0:MathUtils.smoothstep(Math.abs(turnRate),2,5)
    const drive=inCut?measured:Math.min(stride,measured*(1.03+.05*r))*(1-Math.max(turn,pivot)*(.9-.28*r))
    const braking=!goal&&speed>.015&&measured>.09
    const velocity=goal?drive:braking?Math.min(speed,measured):0
    const clipDir=yaw+Math.atan2(dx,dz)
    const direction=braking?Math.atan2(vx,vz):inCut?clipDir:travel+wrap(clipDir-travel)*turn*(1-.72*r)
    const changing=take.role==='transition'
    const k=1-Math.exp(-dt*(changing?6+3*r:inCut?24+12*r:braking?24+15*r:16+18*r))
    const ax=(velocity*Math.sin(direction)-vx)*k,az=(velocity*Math.cos(direction)-vz)*k
    const gain=inCut?1:Math.min(1,(.45+.3*r)/Math.max(.001,Math.hypot(ax,az)))
    vx+=ax*gain
    vz+=az*gain
    if(!goal&&Math.hypot(vx,vz)<.01)vx=vz=0
    tick+=playRate
    integrate(input,strength,distance>.001?dy/distance:0)
  }

  function integrate(input:MoveInput,strength:number,grade:number){
    // Reserve shoe clearance when turning out of the pickup. A larger
    // capsule everywhere would also keep players away from vault starts.
    const nearTable=Math.abs(x-pedestal.x)<pedestal.width/2+1&&
      Math.abs(z-pedestal.z-pedestal.depth/2)<pedestal.depth/2+1
    let radius=capsuleRadius
    if(nearTable){
      const px=x-MathUtils.clamp(x,pedestal.x-pedestal.width/2,pedestal.x+pedestal.width/2)
      const pz=z-MathUtils.clamp(z,pedestal.z,pedestal.z+pedestal.depth)
      // Shift away while pivoting into a run, without moving the root on pickup.
      const away=px*input.x+pz*input.z>0
      radius=away?Math.min(.70,Math.hypot(px,pz)+.027):.40
    }
    const next=resolveCapsule(x+vx*dt,y,z+vz*dt,radius,input.crouch?1.25:1.78)
    const floor=sampleRootGround(next.x,next.z,y).height
    if(y-floor>.09){
      begin(null,true)
      advance(strength)
      return
    }
    vx=(next.x-x)/dt;vz=(next.z-z)/dt
    speed=Math.hypot(vx,vz)
    x=next.x;y=floor;z=next.z
    groundingWeight=Math.min(1,groundingWeight+12*dt)
    update(dt,grade)
  }

  const gravity=9.81,touchdown=58
  // Continuous Low (<0.9m) -> Medium (1.0-1.6m) -> High (1.8-2.2m+) landing scale.
  // Flat jumps peak under 4.0 m/s; a 1.1m waist drop is ~4.65 m/s (~25% medium);
  // a 2.2m high drop reaches ~6.6 m/s (100% full deep high-land).
  const landingImpact=(speed:number)=>MathUtils.clamp((speed-4.0)/2.6,0,1)
  const light=required('standingJump'),running=required('runningJump'),sprinting=required('sprintJump'),heavy=required('drop')
  const impactPose=createPose(skeleton)
  let obstacle:ReturnType<typeof crossing>|undefined
  let inFlight=false,impact=0
  function begin(ledge:Obstacle|null,fall:boolean){
    take=ledge?required(ledge.kind==='vault'?'speedVault':ledge.height-y>1.3?'chestClamber':'waistClamber'):
      fall?heavy:speed>=5?sprinting:speed>=.8?running:light
    obstacle=ledge?crossing(ledge,take,x,y,z,yaw):undefined
    tick=fall?18:!ledge&&responsiveness?Math.round((take===light?10:5)*responsiveness):0
    inFlight=fall
    vy=impact=0
    blend.transition(sample(),fall?.16:MathUtils.lerp(.14,.07,responsiveness))
  }
  function advance(strength:number){
    const oldX=x,oldZ=z,oldY=y
    let support=0
    if(obstacle){
      tick++
      const root=obstacle.advance(tick)
      x=root.x;y=root.y;z=root.z;yaw=root.yaw
      vy=(y-oldY)/dt
      // Wait for the lead toe to clear the lip before blending onto the deck.
      const plant=obstacle.vault?MathUtils.smoothstep(tick,40,46):
        take.clip.name==='waistClamber'?MathUtils.smoothstep(tick,49,54):MathUtils.smoothstep(tick,50,58)
      support=1-MathUtils.smoothstep(tick,1,9)+plant
    }else{
      const launch=take===light?16:10
      const impulse=take===light?3.38:take===running?3.60:3.96
      if(!inFlight&&tick===launch){
        vy=impulse
        inFlight=true
      }
      // Carry takeoff momentum on low/medium landings; brake hard only on high drops.
      if(!inFlight&&tick>=touchdown){
        const heavyBrake=take===heavy?MathUtils.lerp(1.5,8,impact):0
        const braking=!strength?8:take===heavy?heavyBrake:take===light?.9:0
        const retention=Math.max(0,1-braking*dt)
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
          // Switch to the two-foot drop catch in flight only for real medium/high drops (>~1.1m).
          if(take!==heavy&&vy<0&&landingImpact(landingSpeed)>.25){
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
    update(dt)
    obstacle?.support(tick,x,y,z,yaw,vy)
    applyJointLimits(pose,limits)
  }
  function done(input:MoveInput){
    if(inFlight)return false
    if(obstacle){
      if(obstacle.vault)return tick>=(input.x||input.z?58:take.ticks)
      return tick>=take.ticks
    }
    const trim=Math.round(8*responsiveness)
    const recover=take===heavy?Math.round(6+16*impact):14+Math.round(10*impact)
    return tick>=(input.x||input.z?Math.min(take.ticks,touchdown+recover-trim):take.ticks)
  }

  function step(input:MoveInput){
    const strength=Math.min(1,Math.hypot(input.x,input.z))
    const travel=strength?Math.atan2(input.x,input.z):input.facingYaw??yaw
    const traversing=take.family==='traversal'&&!done(input)
    const slashing=take===slash&&tick<slashEnd
    combat.command(input,!slashing&&!traversing)
    if(!traversing&&!slashing&&input.jump&&!combat.busy)begin(probeLedge(x,y,z,yaw),false)
    if(take.family==='traversal'&&!done(input)){
      advance(strength)
      return
    }
    obstacle=undefined
    vy=impact=0
    if(!slashing&&input.fire&&combat.weapon==='katana'&&!combat.busy){
      blend.update(pose,0)
      take=slash
      tick=0
      blend.transition(sample(),.11)
    }
    if(take===slash&&tick<slashEnd){
      const [,,distance]=take.bound.rootMotion('root',tick*dt,(tick+1)*dt).translation
      vx=Math.sin(yaw)*distance/dt
      vz=Math.cos(yaw)*distance/dt
      tick++
      integrate(input,strength,0)
      return
    }
    move(input,strength,travel)
  }
  reset()
  return {
    step,reset,pose,posture,
    get weapon(){return combat.weapon},get aiming(){return combat.aiming},
    get aimYaw(){return combat.aimYaw},get pitch(){return combat.pitch},
    get flash(){return combat.flash},get action(){return combat.action},
    get x(){return x},get y(){return y},get z(){return z},get yaw(){return yaw},get speed(){return speed},
    get responsiveness(){return responsiveness},
    set responsiveness(v:number){responsiveness=MathUtils.clamp(v,0,1)},
    get take(){return take},get time(){return tick*dt}
  }
}
