import {MathUtils} from 'three'
import {blend as blendPose,boneMask,copyPose,createPose,createPoseMixer,createPosePipeline} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {createGroundingStage,createMotor,type GroundingFrame,type WorldQuery} from '@bungine/renderer/character'
import type {Weapon} from './props.ts'
import type {createRig} from './rig.ts'
import {createCombat,type PickupTable} from './combat.ts'
import {horizons,type Library,type SpeedTier,type Stance,type Take} from './library.ts'
import {createPosture} from './posture.ts'
import {createCrossing,probeLedge,type Obstacle} from './traversal.ts'

export type Gait='walk'|'run'|'sprint'
export type MoveInput={x:number,z:number,gait:Gait,facingYaw?:number,jump?:boolean,
  aim?:boolean,pitch?:number,equip?:Weapon|'unarmed',interact?:boolean,fire?:boolean,crouch?:boolean}
type MoveState='idle'|'start'|'move'|'curve'|'cut'|'shift'|'stop'|'slope'|'transition'

type LocomotionFrame=GroundingFrame & {
  take:Take
  tick:number
  speed:number
  goalSpeed:number
  turnRate:number
  turnError:number
  vy:number
  crouched:boolean
  stanceActive:boolean
  postTouchdown:boolean
  turning:boolean
  hasObstacle:boolean
}

const dt=1/60,tail=horizons[horizons.length-1]+dt
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)
const crouchDepth=.24,standingDepth=.11
const tierOrder:Record<SpeedTier,number>={idle:0,walk:1,jog:2,run:3,fast:4,any:2}

export function createController(rig:ReturnType<typeof createRig>,library:Library,world:WorldQuery,pickupTable?:PickupTable){
  const {skeleton}=rig,{required,db,idleTake,maxHubSpeed,tierOf,transitionTier,aimTier:aimTierOf}=library
  const pose=createPose(skeleton),lower=createPose(skeleton),previous=createPose(skeleton),target=createPose(skeleton)
  const basePose=createPose(skeleton),upperMask=boneMask(skeleton,{spine:1})
  const motor=createMotor(world,{horizons})
  const mixer=createPoseMixer(skeleton,{
    locomotion:{transition:'inertial',duration:.18},
    torso:{mask:upperMask,transition:'inertial',duration:.28},
    equipment:{mask:upperMask,transition:'inertial',duration:.16},
  })
  const combat=createCombat(skeleton,library,mixer,pickupTable)
  const crossing=createCrossing(pose,world)
  const posture=createPosture(skeleton)
  const groundingStage=createGroundingStage<LocomotionFrame>(rig,world)
  const slash=required('katanaSlash'),slashCancel=slash.events.cancel??slash.ticks
  const slash2=required('katanaSlash2'),slash2Cancel=slash2.events.cancel??slash2.ticks
  const aimEnter=required('katanaAimEnter'),aimIdle=required('katanaAimIdle'),aimExit=required('katanaAimExit')
  const hipHeight=3*skeleton.index('pelvis')+1
  const limits={soft:false,scratch:new Float32Array(12)}
  let take=idleTake,tick=0,playRate=1,strideCompress=1
  let responsiveness=.5,groundingWeight=1,untilSearch=0,sinceCut=1
  let lastGoal=0,lastTravel=0,lastAim=false,brakeEnd=0,comboQueued=false

  // Composable pose pipeline with explicit stage ownership:
  // 1. posture-lower: stance/hip offsets & recovery drop
  // 2. equipment (masked to spine+): weapon carry, guard, aim, recoil, hand grips
  // 3. posture-upper (masked to spine+): athletic carriage, crouch slouch, turn bank & look
  // 4. limits: anatomical joint limits before foot grounding
  // 5. grounding: pelvis drop, foot contact locks, leg IK, toe roll
  // 6. traversal-hands: vault/clamber hand anchors against the settled torso & pelvis
  const pipeline=createPosePipeline<LocomotionFrame>(skeleton,[
    {
      name:'posture-lower',
      apply(p,f){
        posture.applyLower(p,f.dt,combat.weapon,f.speed,f.crouched,f.stanceActive,combat.aiming,
          f.goalSpeed,f.stanceActive||f.postTouchdown,f.turning)
      },
      reset(){posture.reset()}
    },
    {
      name:'equipment',
      mask:upperMask,
      apply(p,f){combat.compose(p,f.dt,f.take,f.x,f.y,f.z,f.yaw,f.speed,f.tick)}
    },
    {
      name:'posture-upper',
      mask:upperMask,
      apply(p,f){
        posture.applyUpper(p,combat.weapon,f.speed,f.stanceActive,combat.aiming,f.dt,
          f.turnRate,f.goalSpeed,f.turnError,f.crouched,f.stanceActive||f.postTouchdown)
      }
    },
    {
      name:'limits',
      apply(p){applyJointLimits(p,limits)}
    },
    groundingStage,
    {
      name:'traversal-hands',
      enabled:f=>f.hasObstacle,
      apply(p,f){
        obstacle?.support(f.tick,f.x,f.y,f.z,f.yaw,f.vy,p)
        applyJointLimits(p,limits)
      }
    }
  ])

  function sample(){
    return take.bound.sample(tick*dt,target,{loop:take.loop,inPlace:'root'})
  }
  function update(seconds:number,grade=0){
    sample()
    obstacle?.clearLip(tick,target)
    if(take===heavy&&!inFlight&&impact<1){
      const tLight=Math.max(0,(light.events.touchdown??58)+(tick-(heavy.events.touchdown??58)))
      light.bound.sample(tLight*dt,impactPose,{inPlace:'root'})
      blendPose(impactPose,target,impact,target)
    }else if(impact>.15&&take===light){
      const tHeavy=Math.max(0,(heavy.events.touchdown??58)+(tick-(light.events.touchdown??58)))
      heavy.bound.sample(tHeavy*dt,impactPose,{inPlace:'root'})
      blendPose(target,impactPose,impact,target)
    }
    copyPose(lower,previous)
    mixer.sample('locomotion',target,seconds,lower)
    lower.curves.set(target.curves)
    copyPose(lower,basePose)
    mixer.apply('torso',basePose,target,seconds,{curves:false})
    const isSlash=take===slash||take===slash2
    const isStanceClip=take===aimEnter||take===aimIdle||take===aimExit
    const stanceActive=!!take.stance&&!isSlash&&!isStanceClip
    const crouched=take.stance==='crouch'
    const postTouchdown=!inFlight&&(!obstacle||(obstacle.vault&&tick>=obstacle.touchdownFrame))&&!isSlash&&!isStanceClip
    const turning=take.role==='cut'||Math.abs(motor.turnRate)>3.5
    pipeline.run(basePose,{
      take,tick,x:motor.x,y:motor.y,z:motor.z,yaw:motor.yaw,dt:seconds,
      groundingWeight,vx:motor.vx,vz:motor.vz,vy:motor.vy,grade,
      matched:!!take.stance,clipGrade:take.clipGrade,strideCompress,
      narrowPole:posture.feminineMove,speed:motor.speed,goalSpeed:motor.goalSpeed,
      turnRate:motor.turnRate,turnError:motor.turnError,crouched,stanceActive,
      postTouchdown,turning,hasObstacle:!!obstacle
    },pose)
  }

  function reset(startX=0,startZ=0,heading=0){
    take=idleTake
    motor.reset(startX,startZ,heading)
    tick=impact=untilSearch=lastGoal=brakeEnd=0
    playRate=1;strideCompress=1;sinceCut=1
    lastTravel=heading
    groundingWeight=1
    lastAim=inFlight=comboQueued=false
    obstacle=undefined
    combat.reset(heading)
    pipeline.reset()
    mixer.reset()
    update(0)
    copyPose(lower,previous)
  }

  function match(stance:Stance){
    const time=tick*dt,r=responsiveness
    const goal=motor.goalSpeed,travel=motor.travelYaw,angle=motor.turnError
    const end=!take.loop&&time>=take.clip.duration-tail
    const changed=take.stance!==stance
    const steering=Math.abs(wrap(travel-lastTravel))
    const reversal=motor.reversing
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

    // 2. Honor active cuts briefly even on rapid WASD mashing (prevents cut-to-cut thrashing
    // and inertializer whip), and honor remaining authored rotation when steering is steady.
    if(take.role==='cut'&&!changed&&!end&&goal>.2){
      if(sinceCut<.15)return
      if(steering<.75){
        const remYaw=Math.abs(take.remainingYaw(time))
        if(remYaw>.22&&(Math.abs(angle)>.24||sinceCut<.30))return
      }
    }
    if(r<.55&&take.role==='start'&&!changed&&!end&&goal>.25&&steering<.55&&motor.speed<goal*.78&&time<1.1)return

    // 3. Classify one explicit movement state from current motor intent & forecast.
    const trajectory=motor.forecast(r,combat.aiming,maxHubSpeed)
    const endRise=trajectory[trajectory.length-1].position[1]
    const goalTier=tierOf(goal)
    const freeStanding=stance==='standing'&&!combat.aiming
    const changingHeight=changed&&!!take.stance&&(take.stance==='crouch'||stance==='crouch')
    const braking=!goal&&motor.speed>.85
    const fromRest=take.role==='idle'||(take.role==='stop'&&motor.speed<.75)
    const launch=goal>.25&&(fromRest||motor.speed<.45)
    const onSlope=freeStanding&&goal>.3&&goal<motor.config.sprintSpeed*.85&&Math.abs(endRise)>.045

    let state:MoveState='move'
    if(changingHeight)state='transition'
    else if(braking&&freeStanding&&!changed&&take.role!=='transition')state='stop'
    else if(!goal&&stance!=='backpedal')state='idle'
    else if(onSlope)state='slope'
    else if(launch&&freeStanding)state='start'
    else if(freeStanding&&goal>.3&&take.role!=='start'&&take.role!=='idle'&&sinceCut>.25&&((reversal&&motor.speed>2.2)||(motor.speed>2.1&&Math.abs(angle)>=(take.role==='arc'?1.65:1.30))))state='cut'
    else if(freeStanding&&goal>.3&&(Math.abs(angle)>.30||(Math.abs(motor.turnRate)>.42&&(take.role!=='cut'||Math.abs(angle)>.25))))state='curve'
    else if(freeStanding&&!take.loop&&Math.abs(goal-motor.speed)>.65&&tierOf(motor.speed)!==goalTier)state='shift'

    const turnSign=Math.abs(angle)>.08?Math.sign(angle):Math.sign(motor.turnRate)
    const arcTierOk=(t:SpeedTier)=>goalTier==='walk'?t==='walk':goalTier==='fast'?(t==='fast'||t==='run'):t===goalTier
    const aimTier:SpeedTier=aimTierOf(goal)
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

    const dirMismatch=(stance==='crouch'||combat.aiming)&&goal>.25&&take.loop&&take.travelAngle!==undefined&&
      Math.abs(wrap(travelRel-take.travelAngle))>=.45
    const urgent=changed||end||dirMismatch||state==='stop'||state==='start'||state==='cut'||state==='transition'
    if(!urgent&&!inputChanged&&sinceCut<.42)return

    // 5. Metadata-driven eligibility (zero hardcoded filenames).
    const steadyAim=combat.aiming&&goal>0&&!inputChanged&&steering<.08&&Math.abs(angle)<.15
    const transTier=transitionTier(goal)
    const poseWeight=state==='transition'||take.role==='transition'?1:urgent?.14:MathUtils.lerp(.95,.35,r)
    const path=combat.aiming||stance==='crouch'?4.8:state==='curve'?2.8+.8*r:1.8+.8*r
    const queryGoal=Math.min(goal,maxHubSpeed)
    const needSpeedUp=goal>motor.speed+.35

    const runSearch=(strict:boolean)=>db.search({pose:lower,previous,dt,trajectory},{
      eligible:(clip,t)=>{
        const next=required(clip.name)
        if(next.stance!==stance||(!next.loop&&t>=clip.duration-tail))return false
        if(state==='transition'){
          return next.role==='transition'&&(next.speedTier===transTier||next.speedTier==='any')&&
            t>=next.entryStart&&t<=next.entryEnd
        }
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
              if(next.role!=='cut'||next.maxSpinRate>12)return false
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
    const fromSlash=take===slash||take===slash2||take===aimEnter||take===aimIdle||take===aimExit
    const fromTraversal=take.family==='traversal'
    const fromVault=take.events.actionKind==='vault'
    const hemisphere=changed&&(take.stance==='backpedal'||stance==='backpedal')
    const rapidChain=sinceCut<.24
    take=required(result.clip.name)
    tick=Math.round(result.time/dt)
    sinceCut=0
    const entry=sample()
    const recScale=MathUtils.clamp(.95/posture.recoverySpeed,.55,1.5)
    const baseLower=fromVault?.28:fromSlash?.22:hemisphere||state==='transition'||take.role==='transition'?.22:state==='stop'?.16-.06*r:.24-.11*r
    const lowerDur=rapidChain?Math.max(.18,baseLower):baseLower
    // Keep inertialization crisp (<=0.44s) so fast exit arm velocities never overshoot;
    // consistent global upward hip + spine uncoil is handled by posture.ts's slew-rate limiter.
    const upperDur=fromSlash?.22:combat.aiming?.20:fromTraversal?MathUtils.clamp(.32*recScale,.22,.44):
      state==='transition'||take.role==='transition'||state==='cut'?MathUtils.clamp(.24*recScale,.18,.34):MathUtils.clamp(.28*recScale,.20,.38)
    mixer.transition('locomotion',entry,{duration:lowerDur})
    mixer.transition('torso',entry,{duration:upperDur})
  }

  function move(input:MoveInput,strength:number){
    const rising=take.stance==='crouch'||(take.role==='transition'&&take.stance==='standing')&&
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

  // Continuous Low (<0.9m) -> Medium (1.0-1.6m) -> High (1.8-2.2m+) landing scale.
  const landingImpact=(speed:number)=>MathUtils.clamp((speed-4.0)/2.6,0,1)
  const light=required('standingJump'),running=required('runningJump'),sprinting=required('sprintJump'),heavy=required('drop')
  const impactPose=createPose(skeleton)
  let obstacle:ReturnType<typeof crossing>|undefined
  let inFlight=false,impact=0,vaultImpactFired=false
  function begin(ledge:Obstacle|null,fall:boolean,airCatch=false){
    const vaultName=combat.weapon!=='unarmed'?'speedVaultLeft':'speedVault'
    take=ledge?required(ledge.kind==='vault'?vaultName:airCatch||ledge.height-motor.y>1.25?'chestClamber':'waistClamber'):
      fall?heavy:motor.speed>=5?sprinting:motor.speed>=.8?running:light
    obstacle=ledge?crossing(ledge,take,motor.x,motor.y,motor.z,motor.yaw,motor.speed,airCatch):undefined
    const ev=take.events
    tick=airCatch&&ledge?(ev.airStart??(ledge.kind==='vault'?14:10)):fall?(ev.airStart??18):
      !ledge&&responsiveness?Math.round((ev.trimScale??5)*responsiveness):0
    inFlight=fall
    vaultImpactFired=false
    motor.vy=0;impact=0
    const entry=sample()
    const dur=airCatch?.09:fall?.16:MathUtils.lerp(.14,.07,responsiveness)
    mixer.transition('locomotion',entry,{duration:dur})
    mixer.transition('torso',entry,{duration:dur})
  }
  function advance(strength:number,input?:MoveInput){
    const oldX=motor.x,oldZ=motor.z,oldY=motor.y
    const gravity=motor.config.gravity
    const ev=take.events
    const touchdown=ev.touchdown??58
    let support=0
    if(obstacle){
      const prevTick=tick
      tick+=obstacle.rate(tick)
      const root=obstacle.advance(tick)
      motor.override(root.x,root.y,root.z,root.yaw,(root.x-oldX)/dt,(root.y-oldY)/dt,(root.z-oldZ)/dt)
      if(obstacle.vault&&!vaultImpactFired&&prevTick<obstacle.touchdownFrame&&tick>=obstacle.touchdownFrame){
        vaultImpactFired=true
        posture.onImpact(MathUtils.clamp(3.0+motor.speed*.12,3.0,4.2))
      }
      const sStart=ev.supportStart??(obstacle.vault?45:50)
      const sEnd=ev.supportEnd??(obstacle.vault?50:58)
      const plant=MathUtils.smoothstep(tick,sStart,sEnd)
      support=1-MathUtils.smoothstep(tick,1,9)+plant
    }else{
      const launch=ev.launch??10
      const impulse=ev.impulse??3.60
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
        const caught=probeLedge(world,motor.x,motor.y,motor.z,motor.yaw,motor.speed,dirX,dirZ,true)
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
      const air=motor.stepAir(dt,inFlight)
      let {nx,nz,ny,nvy}=air
      const {floor}=air
      if(air.landed){
        impact=landingImpact(air.impactSpeed)
        inFlight=false
        tick=touchdown
        posture.onImpact(air.impactSpeed)
      }else if(inFlight){
        const horizon=(nvy+Math.sqrt(Math.max(0,nvy*nvy+2*gravity*(ny-floor))))/gravity
        const landing=world.sampleGround(nx+motor.vx*horizon,nz+motor.vz*horizon,ny).height
        const landingSpeed=Math.sqrt(Math.max(0,nvy*nvy+2*gravity*(ny-landing)))
        const remain=(nvy+landingSpeed)/gravity
        const apex=(launch+touchdown)/2
        const phase=take===heavy?touchdown-remain/dt:
          apex-(apex-launch)*nvy/(nvy>=0?impulse:Math.max(-nvy,landingSpeed))
        tick+=MathUtils.clamp(phase-tick,0,1.8)
        if(take!==heavy&&nvy<0&&landingImpact(landingSpeed)>.25){
          take=heavy
          const hEv=heavy.events
          const hTouch=hEv.touchdown??58
          tick=Math.max(hEv.airStart??18,hTouch-remain/dt)
          const entry=sample()
          mixer.transition('locomotion',entry,{duration:.24})
          mixer.transition('torso',entry,{duration:.24})
        }
      }else if(air.fellOff){
        motor.override(nx,ny,nz,motor.yaw,(nx-oldX)/dt,0,(nz-oldZ)/dt)
        begin(null,true)
        return
      }else{
        tick++
      }
      motor.override(nx,ny,nz,motor.yaw,(nx-oldX)/dt,nvy,(nz-oldZ)/dt)
      support=tick<=launch?1-MathUtils.smoothstep(tick,launch-5,launch):MathUtils.smoothstep(tick,touchdown-6,touchdown)
    }
    groundingWeight+=clamp(support-groundingWeight,obstacle?.vault?.09:.22)
    update(dt)
  }
  function done(input:MoveInput){
    if(inFlight)return false
    const ev=take.events
    if(obstacle){
      const cancel=ev.cancel??(obstacle.vault?59:68)
      return tick>=(input.x||input.z?cancel:take.ticks)
    }
    const touchdown=ev.touchdown??58
    const trim=Math.round(8*responsiveness)
    const recover=take===heavy?Math.round(6+16*impact):14+Math.round(10*impact)
    return tick>=(input.x||input.z?Math.min(take.ticks,touchdown+recover-trim):take.ticks)
  }

  function step(input:MoveInput){
    const strength=Math.min(1,Math.hypot(input.x,input.z))
    const traversing=take.family==='traversal'&&!done(input)
    const isSlash=take===slash||take===slash2
    const curCancel=take===slash2?slash2Cancel:slashCancel
    const slashActive=isSlash&&tick<(input.x||input.z||input.jump||input.aim?curCancel:take.ticks)
    if(isSlash&&input.fire&&tick>=(take.events.queue??14))comboQueued=true
    // The reverse cut shares the low right-foot plant. Once recovery has
    // started, buffer the next opening cut until the carry is restored.
    const canChain=take===slash&&comboQueued&&tick>=(take.events.chain??curCancel)&&tick<=curCancel
    const slashing=slashActive&&!canChain
    combat.command(input,!slashing&&!traversing)
    if(!traversing&&!slashing&&input.jump&&!combat.busy){
      comboQueued=false
      const dirX=strength>.1?input.x:Math.sin(motor.yaw),dirZ=strength>.1?input.z:Math.cos(motor.yaw)
      begin(probeLedge(world,motor.x,motor.y,motor.z,motor.yaw,motor.speed,dirX,dirZ,false),false)
    }
    if(take.family==='traversal'&&!done(input)){
      advance(strength,input)
      return
    }
    obstacle=undefined
    motor.vy=0;impact=0
    const startCut=!slashActive&&(input.fire||comboQueued&&tick>=take.ticks)
    if((canChain||startCut)&&combat.weapon==='katana'&&!combat.busy){
      const fromAimStance=!canChain&&(take===aimIdle||(take===aimEnter&&tick>=12))
      take=canChain?slash2:slash
      tick=fromAimStance?6:0;comboQueued=false
      const entry=sample()
      mixer.transition('locomotion',entry,{duration:fromAimStance?.08:.09})
      mixer.transition('torso',entry,{duration:fromAimStance?.08:.09})
    }
    const nowSlash=take===slash||take===slash2
    const nowCancel=take===slash2?slash2Cancel:slashCancel
    if(nowSlash&&tick<(input.x||input.z||input.jump||input.aim?nowCancel:take.ticks)){
      const windupEnd=take===slash?18:14
      let attackYaw=motor.yaw
      if(tick<windupEnd){
        const goalYaw=strength>.1?Math.atan2(input.x,input.z):input.aim&&input.facingYaw!==undefined?input.facingYaw:undefined
        if(goalYaw!==undefined)attackYaw=wrap(motor.yaw+clamp(wrap(goalYaw-motor.yaw),13*dt))
      }
      const [,,distance]=take.bound.rootMotion('root',tick*dt,(tick+1)*dt).translation
      const svx=Math.sin(attackYaw)*distance/dt,svz=Math.cos(attackYaw)*distance/dt
      const hit=motor.resolveGround(motor.x+svx*dt,motor.z+svz*dt,input.x,input.z,false)
      if(motor.y-hit.floor>.09){
        comboQueued=false
        begin(null,true)
        advance(strength)
        return
      }
      motor.override(hit.x,hit.floor,hit.z,attackYaw,(hit.x-motor.x)/dt,0,(hit.z-motor.z)/dt)
      tick++
      groundingWeight=Math.min(1,groundingWeight+12*dt)
      update(dt,0)
      lastAim=combat.aiming
      return
    }
    comboQueued=false

    // Unified whole-body standing stance controller (katanaAimEnter -> katanaAimIdle -> katanaAimExit).
    // Coordinates weight shift, single-step foot placement, hip rotation, and sword raise on one clock,
    // yields immediately to MotionBricks when moving/turning past +/-42 deg, and phase-matches reversal.
    const isAimStance=take===aimEnter||take===aimIdle||take===aimExit
    const aimErr=combat.aiming?Math.abs(wrap(combat.aimYaw-motor.yaw)):0
    const needTurn=isAimStance?aimErr>42*Math.PI/180:aimErr>22*Math.PI/180
    const canStandStance=!input.crouch&&strength<.1&&motor.speed<(isAimStance?.45:.25)&&combat.weapon==='katana'&&!combat.busy
    const stanceTransition=(nextTake:Take,nextTick:number,dur:number)=>{
      take=nextTake;tick=nextTick
      const entry=sample()
      mixer.transition('locomotion',entry,{duration:dur})
      mixer.transition('torso',entry,{duration:dur})
    }
    if(canStandStance){
      if(combat.aiming&&!needTurn){
        if(!isAimStance){
          // Coming from moving aim-walk/stop (already holding katanaGuard on upper body) ->
          // settle straight into the wide stance without dropping the blade to carry first.
          if(lastAim)stanceTransition(aimIdle,0,.18)
          else stanceTransition(aimEnter,0,.11)
        }else if(take===aimExit){
          const mirrored=Math.max(0,Math.round((1-tick/Math.max(1,aimExit.ticks))*aimEnter.ticks))
          stanceTransition(aimEnter,mirrored,.10)
        }
      }else if(!combat.aiming&&(take===aimEnter||take===aimIdle)){
        const mirrored=take===aimEnter?Math.max(0,Math.round((1-tick/Math.max(1,aimEnter.ticks))*aimExit.ticks)):0
        stanceTransition(aimExit,mirrored,.10)
      }
    }
    const activeAimStance=take===aimEnter||take===aimIdle||take===aimExit
    if(activeAimStance&&canStandStance&&(!needTurn||take===aimExit)){
      motor.prepare({
        x:0,z:0,gait:input.gait,crouch:false,aiming:combat.aiming,
        aimYaw:combat.aimYaw,facingYaw:input.facingYaw,speedScale:posture.speedScale,responsiveness
      })
      const doneExit=take===aimExit&&tick>=aimExit.ticks
      if(!doneExit){
        if(take===aimEnter&&tick>=aimEnter.ticks){
          take=aimIdle;tick=0
        }else if(take===aimIdle){
          tick=(tick+1)%Math.max(1,aimIdle.ticks)
        }else{
          tick++
        }
        groundingWeight=Math.min(1,groundingWeight+12*dt)
        update(dt,0)
        lastAim=combat.aiming
        return
      }
    }
    move(input,strength)
    lastAim=combat.aiming
  }
  reset()
  return {
    step,reset,pose,posture,motor,pipeline,mixer,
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
