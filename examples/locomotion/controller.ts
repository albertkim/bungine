import {MathUtils} from 'three'
import {blend as blendPose,boneMask,copyPose,createInertializer,createPose,layer} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {capsuleRadius,resolveCapsule,sampleRootGround} from './course.ts'
import type {Weapon} from './props.ts'
import type {createRig} from './rig.ts'
import {createCombat} from './combat.ts'
import {createGrounding} from './grounding.ts'
import {horizons,type Library,type SpeedTier,type Stance} from './library.ts'
import {createMotor} from './motor.ts'
import {createPosture} from './posture.ts'
import {createCrossing,probeLedge,type Obstacle} from './traversal.ts'

export type Gait='walk'|'run'|'sprint'
export type MoveInput={x:number,z:number,gait:Gait,facingYaw?:number,jump?:boolean,
  aim?:boolean,pitch?:number,equip?:Weapon|'unarmed',interact?:boolean,fire?:boolean,crouch?:boolean}
type MoveState='idle'|'start'|'move'|'curve'|'cut'|'shift'|'stop'|'slope'|'transition'

const dt=1/60,tail=horizons[horizons.length-1]+dt
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)
const crouchDepth=.24,standingDepth=.11
const tierOf=(speed:number):SpeedTier=>speed<1.9?'walk':speed<2.65?'jog':speed<4.5?'run':'fast'
const tierOrder:Record<SpeedTier,number>={idle:0,walk:1,jog:2,run:3,fast:4,any:2}

export function createController(rig:ReturnType<typeof createRig>,library:Library){
  const {skeleton}=rig,{required,db,idleTake}=library
  const pose=createPose(skeleton),lower=createPose(skeleton),previous=createPose(skeleton),target=createPose(skeleton)
  const upperPose=createPose(skeleton),upperMask=boneMask(skeleton,{spine:1})
  const motor=createMotor()
  const ground=createGrounding(rig),blend=createInertializer(skeleton),upperBlend=createInertializer(skeleton)
  const combat=createCombat(pose,library),crossing=createCrossing(pose),posture=createPosture(skeleton)
  const slash=required('katanaSlash'),slashEnd=29
  const hipHeight=3*skeleton.index('pelvis')+1
  const limits={soft:false,scratch:new Float32Array(12)}
  let take=idleTake,tick=0,playRate=1,strideCompress=1
  let responsiveness=.5,groundingWeight=1,untilSearch=0,sinceCut=1
  let lastGoal=0,lastTravel=0,lastAim=false,brakeEnd=0

  function sample(){
    return take.bound.sample(tick*dt,target,{loop:take.loop,inPlace:'root'})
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
    copyPose(lower,previous)
    blend.update(target,seconds,lower)
    lower.curves.set(target.curves)
    upperBlend.update(target,seconds,upperPose)
    copyPose(lower,pose)
    layer(pose,upperPose,{mask:upperMask},pose)
    const stanceActive=!!take.stance&&take!==slash
    const crouched=take.stance==='crouch'
    const postTouchdown=!inFlight&&(!obstacle||(obstacle.vault&&tick>=46))&&take!==slash
    posture.applyLower(pose,seconds,combat.weapon,motor.speed,crouched,stanceActive,combat.aiming,motor.goalSpeed,motor.y,stanceActive||postTouchdown)
    combat.compose(seconds,take,motor.x,motor.y,motor.z,motor.yaw,motor.speed)
    posture.applyUpper(pose,combat.weapon,motor.speed,stanceActive,combat.aiming,seconds,motor.turnRate,motor.goalSpeed,motor.turnError,crouched,grade,motor.y,stanceActive||postTouchdown)
    applyJointLimits(pose,limits)
    ground.update(pose,motor.x,motor.y,motor.z,motor.yaw,seconds,groundingWeight,motor.vx,motor.vz,grade,!!take.stance,take.clipGrade,strideCompress)
  }

  function reset(startX=0,startZ=0,heading=0){
    take=idleTake
    motor.reset(startX,startZ,heading)
    tick=impact=untilSearch=lastGoal=brakeEnd=0
    playRate=1;strideCompress=1;sinceCut=1
    lastTravel=heading
    groundingWeight=1
    lastAim=inFlight=false
    obstacle=undefined
    combat.reset(heading)
    posture.reset()
    ground.reset()
    blend.reset()
    upperBlend.reset()
    update(0)
    copyPose(lower,previous)
  }

  function match(stance:Stance){
    const time=tick*dt,r=responsiveness
    const goal=motor.goalSpeed,travel=motor.travelYaw,angle=motor.turnError
    const end=!take.loop&&time>=take.clip.duration-tail
    const changed=take.stance!==stance
    const steering=Math.abs(wrap(travel-lastTravel))
    const reversal=motor.reversing||(goal>0&&lastGoal>0&&steering>2.1)
    const needTurnInPlace=!goal&&take.role==='idle'&&take.loop&&Math.abs(angle)>=.25
    const inputChanged=lastAim!==combat.aiming||Math.abs(lastGoal-goal)>.35||reversal||steering>.8||needTurnInPlace
    lastGoal=goal;lastTravel=travel;lastAim=combat.aiming

    // 1. Honor active crouch/stand transitions, braking stops, and stationary turns until settled.
    const depth=skeleton.rest.translations[hipHeight]-lower.translations[hipHeight]
    if(take.role==='transition'&&!changed&&!end&&(stance==='crouch'?depth<crouchDepth:depth>standingDepth))return
    if(!goal&&!changed&&!end&&take.role==='idle'&&!take.loop&&Math.abs(angle)>=.22&&sinceCut<.85)return
    if(goal||changed||!take.stance)brakeEnd=0
    if(time<brakeEnd)return
    brakeEnd=0
    if(!changed&&!inputChanged&&take.role!=='transition'&&!end&&--untilSearch>0)return
    untilSearch=Math.round(7-4*r)

    // 2. Honor active cuts using remaining authored rotation (never a fixed clip timestamp).
    if(take.role==='cut'&&!changed&&!end&&goal>.2&&steering<.75){
      const remYaw=Math.abs(take.remainingYaw(time))
      if(remYaw>.22&&(Math.abs(angle)>.24||sinceCut<.30))return
    }
    if(r<.55&&take.role==='start'&&!changed&&!end&&goal>.25&&steering<.55&&motor.speed<goal*.78&&time<1.1)return

    // 3. Classify one explicit movement state from current motor intent & forecast.
    const trajectory=motor.forecast(r,combat.aiming)
    const endRise=trajectory[trajectory.length-1].position[1]
    const goalTier=tierOf(goal)
    const freeStanding=stance==='standing'&&!combat.aiming
    const changingHeight=changed&&!!take.stance&&(take.stance==='crouch'||stance==='crouch')
    const braking=!goal&&motor.speed>.22
    const launch=goal>.25&&motor.speed<.25
    const onSlope=freeStanding&&goal>.3&&goal<motor.config.sprintSpeed*.85&&Math.abs(endRise)>.045

    let state:MoveState='move'
    if(changingHeight)state='transition'
    else if(braking&&freeStanding&&!changed&&take.role!=='transition')state='stop'
    else if(!goal&&stance!=='backpedal')state='idle'
    else if(onSlope)state='slope'
    else if(freeStanding&&goal>.3&&(reversal||(motor.speed>.6&&Math.abs(angle)>=(take.role==='arc'?1.65:1.30))))state='cut'
    else if(freeStanding&&goal>.3&&(Math.abs(angle)>.30||(Math.abs(motor.turnRate)>.42&&(take.role!=='cut'||Math.abs(angle)>.25))))state='curve'
    else if(launch&&freeStanding)state='start'
    else if(freeStanding&&!take.loop&&Math.abs(goal-motor.speed)>.65&&tierOf(motor.speed)!==goalTier)state='shift'

    const turnSign=Math.abs(angle)>.08?Math.sign(angle):Math.sign(motor.turnRate)
    const arcTierOk=(t:SpeedTier)=>goalTier==='walk'?t==='walk':goalTier==='fast'?(t==='fast'||t==='run'):t===goalTier
    const aimTier:SpeedTier=goal<1.6?'walk':'run'
    const travelRel=wrap(travel-motor.yaw)

    // 4. Stay cleanly on any matching seamless loop (idle, straight hub, directional arc, 8-way crouch,
    // aim diagonal, or backpedal) or in-progress speed shift without re-searching mid-stride.
    if(state==='idle'&&!changed&&take.loop&&take.role==='idle'&&Math.abs(angle)<.25)return
    if(state==='move'&&freeStanding&&!changed&&take.loop&&take.role==='move'&&take.travelAngle===undefined&&take.speedTier===goalTier)return
    if(state==='move'&&stance==='crouch'&&goal>.25&&!changed&&take.loop&&take.travelAngle!==undefined&&Math.abs(wrap(travelRel-take.travelAngle))<.45&&Math.abs(angle)<.35)return
    if(state==='move'&&stance==='backpedal'&&goal>.25&&!changed&&take.loop&&take.travelAngle!==undefined&&take.speedTier===aimTier&&Math.abs(wrap(travelRel-take.travelAngle))<.45)return
    if(state==='move'&&combat.aiming&&stance==='standing'&&goal>.25&&!changed&&take.loop&&take.role==='move'){
      const strafeDiag=Math.abs(travelRel)>=.32
      if(!strafeDiag&&take.travelAngle===undefined&&take.speedTier===goalTier)return
      if(strafeDiag&&take.travelAngle!==undefined&&take.speedTier===aimTier&&Math.abs(wrap(travelRel-take.travelAngle))<.45)return
    }
    if(state==='curve'&&freeStanding&&!changed&&take.loop&&take.role==='arc'&&arcTierOk(take.speedTier)&&take.turnAngle*turnSign>0)return
    if(state==='shift'&&freeStanding&&!changed&&!end&&take.role==='shift'&&take.speedTier===goalTier)return

    const urgent=changed||end||state==='stop'||state==='start'||state==='cut'||state==='transition'
    if(!urgent&&!inputChanged&&sinceCut<.42)return

    // 5. Metadata-driven eligibility (zero hardcoded filenames).
    const steadyAim=combat.aiming&&goal>0&&!inputChanged&&steering<.08&&Math.abs(angle)<.15
    const level=stance==='crouch'?'standToCrouch':'crouchToStand'
    const variant=level+(!goal?'':goal<=1.7?'Walk':'Jog')
    const transStart=stance==='crouch'?1.0:.7
    const poseWeight=state==='transition'||take.role==='transition'?1:urgent?.14:MathUtils.lerp(.95,.35,r)
    const path=combat.aiming||stance==='crouch'?4.8:state==='curve'?2.8+.8*r:1.8+.8*r
    const queryGoal=Math.min(goal,4.8)
    const needSpeedUp=goal>motor.speed+.35

    const runSearch=(strict:boolean)=>db.search({pose:lower,previous,dt,trajectory},{
      eligible:(clip,t)=>{
        const next=required(clip.name)
        if(next.stance!==stance||(!next.loop&&t>=clip.duration-tail))return false
        if(state==='transition')return clip.name===variant&&t>=transStart-.15&&t<=transStart+.25
        if(next.role==='transition')return false
        // Invariants that hold even in relaxed search: never pick idle/stop when moving.
        if(goal>.25&&(next.role==='idle'||next.role==='stop'))return false

        if(strict){
          switch(state){
            case 'idle':
              if(Math.abs(angle)<.25)return next.role==='idle'&&next.loop
              return next.role==='idle'&&!next.loop
            case 'stop':
              return next.role==='stop'&&(next.speedTier===tierOf(motor.speed)||motor.speed<1.9&&next.speedTier==='walk')
            case 'slope':
              return next.role==='slope'
            case 'cut':{
              if(next.role!=='cut')return false
              const tierOk=goalTier==='walk'?next.speedTier==='walk':
                goalTier==='fast'?next.speedTier==='fast':next.speedTier===goalTier
              if(!tierOk)return false
              // Sharp reversals (>130 deg) use 180 cuts; corner cuts (65..130 deg) use 90 cuts in the turn direction.
              const want180=Math.abs(angle)>2.25||reversal
              if(want180&&Math.abs(next.turnAngle)<2.4)return false
              if(!want180&&(Math.abs(next.turnAngle)>=2.4||next.turnAngle*turnSign<=0))return false
              // On higher Feel (Snappy), enter closer to the plant pivot to eliminate long straight run-in.
              const minEntry=MathUtils.lerp(next.entryStart,Math.max(next.entryStart,next.entryEnd-.12),r)
              return t>=minEntry&&t<=next.entryEnd+.08
            }
            case 'curve':{
              if(next.role==='arc'){
                return arcTierOk(next.speedTier)&&next.turnAngle*turnSign>0
              }
              return false
            }
            case 'shift':{
              if(next.role==='shift'&&next.speedTier===goalTier){
                const isAccel=tierOrder[next.speedTier]>tierOrder[next.fromTier??'walk']
                return isAccel===needSpeedUp
              }
              return next.loop&&next.role==='move'&&next.speedTier===goalTier
            }
            case 'start':{
              if(next.role==='start'){
                if(goalTier==='walk'&&next.speedTier!=='walk')return false
                if(Math.abs(angle)<.7&&Math.abs(next.turnAngle)>.5)return false
                return t>=next.entryStart&&t<=next.entryEnd
              }
              return next.loop&&next.role==='move'&&next.speedTier===goalTier
            }
            case 'move':{
              if(freeStanding)return next.loop&&next.role==='move'&&next.travelAngle===undefined&&next.speedTier===goalTier
              if(stance==='crouch'&&goal>.25){
                return next.loop&&next.travelAngle!==undefined&&Math.abs(wrap(travelRel-next.travelAngle))<.45
              }
              if(stance==='backpedal'&&goal>.25){
                return next.loop&&next.travelAngle!==undefined&&next.speedTier===aimTier&&Math.abs(wrap(travelRel-next.travelAngle))<.45
              }
              if(combat.aiming&&stance==='standing'&&goal>.25){
                if(Math.abs(travelRel)>=.32){
                  return next.loop&&next.travelAngle!==undefined&&next.speedTier===aimTier&&Math.abs(wrap(travelRel-next.travelAngle))<.45
                }
                return next.loop&&next.role==='move'&&next.travelAngle===undefined&&next.speedTier===goalTier
              }
              if(next.role!=='move')return false
              break
            }
          }
          const segSpd=next.segmentSpeed(t)
          if(!goal&&stance!=='standing')return segSpd<.35
          if(queryGoal>.6&&(motor.speed>.5||stance==='crouch')&&Math.abs(angle)<.6&&segSpd<queryGoal*.45)return false
        }else{
          // Relaxed fallback still forbids wrong-tier cuts/slopes/shifts when cruising.
          if(next.role==='cut'&&state!=='cut')return false
          if(next.role==='slope'&&state!=='slope')return false
        }
        if(clip!==take.clip)return true
        if(!end&&Math.abs(t-time)<1e-6)return true
        return t>time+.15||t<time-.65
      },
      continuation:!changed&&!end&&(strict?
        !(state==='stop'&&take.role!=='stop')&&
        !(state==='slope'&&take.role!=='slope')&&
        !(state!=='slope'&&take.role==='slope')&&
        !(state!=='cut'&&take.role==='cut')&&
        !(state==='curve'&&(take.role!=='arc'||take.turnAngle*turnSign<=0))&&
        !(state==='move'&&freeStanding&&(!take.loop||take.role!=='move'||take.speedTier!==goalTier)):true)
        ?{clipId:take.clip.name,time}:undefined,
      transitionCost:urgent?0:stance==='crouch'?.85:steadyAim?.52-.12*r:state==='curve'?.24-.08*r:state==='move'?1.2-.3*r:.45-.18*r,
      weights:{trajectory:path,facing:combat.aiming?1.05:path,elevation:state==='slope'?14:4,positions:poseWeight,
        velocities:poseWeight*.55,curves:poseWeight*.56}
    })
    const result=runSearch(true)??runSearch(false)
    if(!result)throw Error('No eligible motion for '+stance)
    if(state==='stop'&&required(result.clip.name).role==='stop')brakeEnd=Math.min(result.clip.duration-tail,result.time+.75)
    if(result.continued)return
    const fromSlash=take===slash
    const fromTraversal=take.family==='traversal'
    const fromVault=take.clip.name==='speedVault'||take.clip.name==='speedVaultLeft'
    const hemisphere=changed&&(take.stance==='backpedal'||stance==='backpedal')
    take=required(result.clip.name)
    tick=Math.round(result.time/dt)
    sinceCut=0
    const entry=sample()
    const recScale=MathUtils.clamp(.95/posture.recoverySpeed,.55,1.5)
    const lowerDur=fromVault?.28:fromSlash?.22:hemisphere||state==='transition'||take.role==='transition'?.22:state==='stop'?.16-.06*r:.24-.11*r
    // Keep inertialization crisp (<=0.44s) so fast exit arm velocities never overshoot;
    // consistent global upward hip + spine uncoil is handled by posture.ts's slew-rate limiter.
    const upperDur=fromSlash?.22:combat.aiming?.20:fromTraversal?MathUtils.clamp(.32*recScale,.22,.44):
      state==='transition'||take.role==='transition'||state==='cut'?MathUtils.clamp(.24*recScale,.18,.34):MathUtils.clamp(.28*recScale,.20,.38)
    blend.transition(entry,lowerDur)
    upperBlend.transition(entry,upperDur)
  }

  function move(input:MoveInput,strength:number){
    const rising=take.stance==='crouch'||take.clip.name.startsWith('crouchToStand')&&
      lower.translations[hipHeight]<skeleton.rest.translations[hipHeight]-standingDepth
    const intent={
      x:input.x,z:input.z,gait:input.gait,crouch:!!input.crouch,
      aiming:combat.aiming,aimYaw:combat.aimYaw,facingYaw:input.facingYaw,
      speedScale:posture.speedScale,responsiveness,
    }
    motor.prepare(intent)
    const stance:Stance=input.crouch?'crouch':motor.backward&&!rising?'backpedal':'standing'
    match(stance)

    // Steady playback rate using clip's smoothed local segmentSpeed (exact constant on loops).
    // On steep uphill slopes and stairs, apply stair-climbing biomechanics: shorten horizontal
    // step length (stepScale) and increase cadence (cadenceBoost) proportionally so steps are
    // shorter, quicker, and naturally lift up over the incline without stretching or sliding.
    let targetRate=1,strideScale=1
    const uphill=take.stance==='standing'&&motor.goalSpeed>.2?MathUtils.clamp((motor.grade-.12)/.52,0,1):0
    const cadenceBoost=1+uphill*.35
    const segSpd=take.segmentSpeed(tick*dt)
    const paceable=motor.goalSpeed>.08&&take.stance&&take.role!=='idle'&&take.role!=='stop'&&take.role!=='cut'&&take.role!=='start'&&take.role!=='shift'
    if(take.role==='cut'){
      const boost=take.speedTier==='fast'?MathUtils.lerp(1.15,1.72,responsiveness):MathUtils.lerp(1.0,1.62,responsiveness)
      targetRate=boost
    }else if(paceable&&segSpd>.35){
      const desired=(take.stance==='standing'&&!combat.aiming?motor.goalSpeed:motor.speed)*(1-uphill*.22)
      if(desired>.05){
        const baseRatio=desired/segSpd
        const wantedRate=baseRatio*cadenceBoost
        const maxRate=Math.min(1.95,1.5*cadenceBoost)
        targetRate=MathUtils.clamp(wantedRate,.55,maxRate)
        strideScale=MathUtils.clamp(baseRatio/targetRate,.62,1.25)
      }
    }
    const wantCompress=uphill>.05?Math.min(1,strideScale):1
    strideCompress+=(wantCompress-strideCompress)*(1-Math.exp(-10*dt))
    if(take.role==='cut'&&sinceCut<.05)playRate=targetRate
    else playRate+=(targetRate-playRate)*(1-Math.exp(-8*dt))

    const t0=tick*dt,t1=(tick+playRate)*dt
    const motion=take.bound.rootMotion('root',t0,t1,take.loop)
    const spin=wrap(2*Math.atan2(motion.rotation[1],motion.rotation[3]))
    const support=(lower.curves[0]>.5)!==(lower.curves[1]>.5)
    const committed=take.role==='cut'||take.role==='stop'||take.role==='start'||take.role==='arc'||take.role==='combo'
    const dropped=motor.stepGround(dt,intent,{
      dx:motion.translation[0],dz:motion.translation[2],spin,
      remainingYaw:committed?take.remainingYaw(t0):0,
      support,loop:take.loop,committed,cut:take.role==='cut',strideScale
    })
    if(dropped){
      begin(null,true)
      advance(strength)
      return
    }
    tick+=playRate
    if(take.loop&&tick>=take.ticks)tick-=take.ticks
    sinceCut+=dt
    groundingWeight=Math.min(1,groundingWeight+12*dt)
    update(dt,motor.grade)
  }

  const touchdown=58
  // Continuous Low (<0.9m) -> Medium (1.0-1.6m) -> High (1.8-2.2m+) landing scale.
  const landingImpact=(speed:number)=>MathUtils.clamp((speed-4.0)/2.6,0,1)
  const light=required('standingJump'),running=required('runningJump'),sprinting=required('sprintJump'),heavy=required('drop')
  const impactPose=createPose(skeleton)
  let obstacle:ReturnType<typeof crossing>|undefined
  let inFlight=false,impact=0
  function begin(ledge:Obstacle|null,fall:boolean,airCatch=false){
    const vaultName=combat.weapon!=='unarmed'?'speedVaultLeft':'speedVault'
    take=ledge?required(ledge.kind==='vault'?vaultName:airCatch||ledge.height-motor.y>1.25?'chestClamber':'waistClamber'):
      fall?heavy:motor.speed>=5?sprinting:motor.speed>=.8?running:light
    obstacle=ledge?crossing(ledge,take,motor.x,motor.y,motor.z,motor.yaw,motor.speed,airCatch):undefined
    tick=airCatch&&ledge?(ledge.kind==='vault'?14:10):fall?18:!ledge&&responsiveness?Math.round((take===light?10:5)*responsiveness):0
    inFlight=fall
    motor.vy=0;impact=0
    const entry=sample()
    const dur=airCatch?.09:fall?.16:MathUtils.lerp(.14,.07,responsiveness)
    blend.transition(entry,dur)
    upperBlend.transition(entry,dur)
  }
  function advance(strength:number,input?:MoveInput){
    const oldX=motor.x,oldZ=motor.z,oldY=motor.y
    const gravity=motor.config.gravity
    let support=0
    if(obstacle){
      tick+=obstacle.rate(tick)
      const root=obstacle.advance(tick)
      motor.override(root.x,root.y,root.z,root.yaw,(root.x-oldX)/dt,(root.y-oldY)/dt,(root.z-oldZ)/dt)
      const plant=obstacle.vault?MathUtils.smoothstep(tick,45,50):
        take.clip.name==='waistClamber'?MathUtils.smoothstep(tick,49,54):MathUtils.smoothstep(tick,50,58)
      support=1-MathUtils.smoothstep(tick,1,9)+plant
    }else{
      const launch=take===light?16:10
      const impulse=take===light?3.38:take===running?3.60:3.96
      if(!inFlight&&tick===launch){
        motor.vy=impulse
        inFlight=true
      }
      // Mid-air auto-catch: only catch ledges within the forward 180-deg hemisphere of actual
      // horizontal fall/jump velocity so reversing input after stepping off a box never
      // re-clambers back onto the wall you just fell off of.
      if(inFlight&&tick>launch+3&&(motor.speed>.5||strength>.1)){
        const dirX=motor.speed>.45?motor.vx:strength>.1&&input?input.x:Math.sin(motor.yaw)
        const dirZ=motor.speed>.45?motor.vz:strength>.1&&input?input.z:Math.cos(motor.yaw)
        const caught=probeLedge(motor.x,motor.y,motor.z,motor.yaw,motor.speed,dirX,dirZ,true)
        const towardWall=!caught||motor.speed<=.45||
          (motor.vx*caught.normal[0]+motor.vz*caught.normal[2]<=.05*motor.speed)
        if(caught&&towardWall){
          begin(caught,false,true)
          advance(strength,input)
          return
        }
      }
      if(!inFlight&&tick>=touchdown){
        const heavyBrake=take===heavy?MathUtils.lerp(1.5,8,impact):0
        const braking=!strength?8:take===heavy?heavyBrake:take===light?.9:0
        const retention=Math.max(0,1-braking*dt)
        motor.vx*=retention;motor.vz*=retention
      }
      const next=resolveCapsule(motor.x+motor.vx*dt,motor.y,motor.z+motor.vz*dt,capsuleRadius,1.78)
      let nx=next.x,nz=next.z,ny=motor.y,nvy=motor.vy
      const floor=sampleRootGround(nx,nz,ny).height
      if(inFlight){
        ny+=dt*(nvy-.5*gravity*dt)
        nvy-=gravity*dt
        if(ny<=floor+.003&&nvy<0){
          impact=landingImpact(-nvy)
          inFlight=false
          ny=floor;nvy=0;tick=touchdown
        }else{
          const horizon=(nvy+Math.sqrt(Math.max(0,nvy*nvy+2*gravity*(ny-floor))))/gravity
          const landing=sampleRootGround(nx+motor.vx*horizon,nz+motor.vz*horizon,ny).height
          const landingSpeed=Math.sqrt(Math.max(0,nvy*nvy+2*gravity*(ny-landing)))
          const remain=(nvy+landingSpeed)/gravity
          const apex=(launch+touchdown)/2
          const phase=take===heavy?touchdown-remain/dt:
            apex-(apex-launch)*nvy/(nvy>=0?impulse:Math.max(-nvy,landingSpeed))
          tick+=MathUtils.clamp(phase-tick,0,1.8)
          if(take!==heavy&&nvy<0&&landingImpact(landingSpeed)>.25){
            take=heavy
            tick=Math.max(18,touchdown-remain/dt)
            const entry=sample()
            blend.transition(entry,.24)
            upperBlend.transition(entry,.24)
          }
        }
      }else if(ny-floor>.09){
        motor.override(nx,ny,nz,motor.yaw,(nx-oldX)/dt,0,(nz-oldZ)/dt)
        begin(null,true)
        return
      }else{
        tick++
        ny=floor
      }
      motor.override(nx,ny,nz,motor.yaw,(nx-oldX)/dt,nvy,(nz-oldZ)/dt)
      support=tick<=launch?1-MathUtils.smoothstep(tick,launch-5,launch):MathUtils.smoothstep(tick,touchdown-6,touchdown)
    }
    groundingWeight+=clamp(support-groundingWeight,.22)
    update(dt)
    obstacle?.support(tick,motor.x,motor.y,motor.z,motor.yaw,motor.vy)
    applyJointLimits(pose,limits)
  }
  function done(input:MoveInput){
    if(inFlight)return false
    if(obstacle){
      if(obstacle.vault)return tick>=(input.x||input.z?59:take.ticks)
      return tick>=(input.x||input.z?68:take.ticks)
    }
    const trim=Math.round(8*responsiveness)
    const recover=take===heavy?Math.round(6+16*impact):14+Math.round(10*impact)
    return tick>=(input.x||input.z?Math.min(take.ticks,touchdown+recover-trim):take.ticks)
  }

  function step(input:MoveInput){
    const strength=Math.min(1,Math.hypot(input.x,input.z))
    const traversing=take.family==='traversal'&&!done(input)
    const slashing=take===slash&&tick<slashEnd
    combat.command(input,!slashing&&!traversing)
    if(!traversing&&!slashing&&input.jump&&!combat.busy){
      const dirX=strength>.1?input.x:Math.sin(motor.yaw),dirZ=strength>.1?input.z:Math.cos(motor.yaw)
      begin(probeLedge(motor.x,motor.y,motor.z,motor.yaw,motor.speed,dirX,dirZ,false),false)
    }
    if(take.family==='traversal'&&!done(input)){
      advance(strength,input)
      return
    }
    obstacle=undefined
    motor.vy=0;impact=0
    if(!slashing&&input.fire&&combat.weapon==='katana'&&!combat.busy){
      blend.update(pose,0)
      upperBlend.update(pose,0)
      take=slash
      tick=0
      const entry=sample()
      blend.transition(entry,.11)
      upperBlend.transition(entry,.11)
    }
    if(take===slash&&tick<slashEnd){
      const [,,distance]=take.bound.rootMotion('root',tick*dt,(tick+1)*dt).translation
      const svx=Math.sin(motor.yaw)*distance/dt,svz=Math.cos(motor.yaw)*distance/dt
      const hit=motor.resolveGround(motor.x+svx*dt,motor.z+svz*dt,input.x,input.z,false)
      if(motor.y-hit.floor>.09){
        begin(null,true)
        advance(strength)
        return
      }
      motor.override(hit.x,hit.floor,hit.z,motor.yaw,(hit.x-motor.x)/dt,0,(hit.z-motor.z)/dt)
      tick++
      groundingWeight=Math.min(1,groundingWeight+12*dt)
      update(dt,0)
      return
    }
    move(input,strength)
  }
  reset()
  return {
    step,reset,pose,posture,motor,
    get weapon(){return combat.weapon},get aiming(){return combat.aiming},
    get aimYaw(){return combat.aimYaw},get pitch(){return combat.pitch},
    get flash(){return combat.flash},get action(){return combat.action},
    get x(){return motor.x},get y(){return motor.y},get z(){return motor.z},
    get yaw(){return motor.yaw},get speed(){return motor.speed},
    get responsiveness(){return responsiveness},
    set responsiveness(v:number){responsiveness=MathUtils.clamp(v,0,1)},
    get take(){return take},get time(){return tick*dt}
  }
}
