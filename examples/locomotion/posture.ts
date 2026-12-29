import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {createPose,forwardKinematics,lookAt,type Pose,type Skeleton,type Vec3} from '@bungine/renderer/animation'
import {createLimbSolver} from '@bungine/renderer/animation/ik'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import type {Weapon} from './props.ts'

export type PostureKey='unarmed'|Weapon
export type PostureProfile={
  /** Rotate pelvis so right hip pulls back and left hip leads (degrees). */
  hipBladeDeg:number
  /** Fore-aft foot stagger in stance: left forward, right back (metres). */
  footStagger:number
  /** Extra lateral stance width (metres). */
  stanceWidth:number
  /** Coiled pelvis drop in combat stance (metres). */
  hipDrop:number
  /** Forward torso lean (degrees). */
  torsoLeanDeg:number
  /** Target athletic forward chest pitch at running speed (degrees). */
  runLeanDeg:number
  /** Extra right-shoulder-back chest twist relative to hips (degrees). */
  shoulderTwistDeg:number
  /** Head gaze tilt relative to horizon: positive looks slightly down, negative chin up (degrees). */
  headPitchDeg:number
  /** How much of the upper-body stance rotation carries into running/sprinting (0..1). */
  runStanceHold:number
  /** Upper-body momentum lean & follow-through strength on starts, stops and gait shifts (0..1.5). */
  inertiaScale:number
  /** Weapon weight speed multiplier. */
  speedScale:number
}

/** Global upward recovery speed for pelvis height (m/s), grounded in athletic unloaded
 * concentric triple-extension velocity (~1.0 m/s); torso uncoils in sync (~115 deg/s). */
export const defaultRecoverySpeed=.95

export const defaultPostures:Record<PostureKey,PostureProfile>={
  unarmed:{
    hipBladeDeg:0,footStagger:0,stanceWidth:0,hipDrop:0,
    torsoLeanDeg:0,runLeanDeg:15,shoulderTwistDeg:0,headPitchDeg:2,runStanceHold:0,inertiaScale:1,speedScale:1
  },
  carbine:{
    hipBladeDeg:24,footStagger:.22,stanceWidth:.04,hipDrop:.03,
    torsoLeanDeg:4,runLeanDeg:16,shoulderTwistDeg:10,headPitchDeg:2,runStanceHold:.35,inertiaScale:.85,speedScale:.96
  },
  katana:{
    hipBladeDeg:46,footStagger:.42,stanceWidth:.12,hipDrop:.11,
    torsoLeanDeg:10,runLeanDeg:18,shoulderTwistDeg:22,headPitchDeg:4,runStanceHold:.80,inertiaScale:1.1,speedScale:1
  },
}

const degree=Math.PI/180
const up=new Vector3(0,1,0)
const pitchAxis=new Vector3(1,0,0)
const rollAxis=new Vector3(0,0,1)

export function createPosture(skeleton:Skeleton){
  const profiles:Record<PostureKey,PostureProfile>={
    unarmed:{...defaultPostures.unarmed},
    carbine:{...defaultPostures.carbine},
    katana:{...defaultPostures.katana},
  }
  const world=createPose(skeleton),solve=createLimbSolver(skeleton)
  const limits={soft:false,scratch:new Float32Array(12)}
  const pelvis=skeleton.index('pelvis')
  const restPelvisY=skeleton.rest.translations[3*pelvis+1]
  const spine=skeleton.index('spine'),chest=skeleton.index('chest')
  const neck=skeleton.index('neck'),head=skeleton.index('head')
  const legs=(['left','right'] as const).map((side,i)=>{
    const hip=skeleton.index(side+'Hip'),knee=skeleton.index(side+'Knee'),ankle=skeleton.index(side+'Ankle')
    const length=new Vector3().fromArray(skeleton.rest.translations,3*knee).length()+
      new Vector3().fromArray(skeleton.rest.translations,3*ankle).length()
    return {sign:i===0?1:-1,chain:[hip,knee,ankle] as const,hip,knee,ankle,length,
      base:new Vector3(),kneePos:new Vector3(),hipBase:new Vector3(),
      rot:new Quaternion(),target:new Vector3(),pole:new Vector3(),orient:new Quaternion(),
      dx:0,dz:0,yaw:0,w:0,step:0,
      fromDx:0,fromDz:0,fromYaw:0,fromW:0,
      toDx:0,toDz:0,toYaw:0,toW:0,stepDist:0}
  })
  const q=new Quaternion(),q2=new Quaternion(),e=new Euler(),v=new Vector3(),hipPos=new Vector3(),headPos=new Vector3(),poleDir=new Vector3()
  let activeKey:PostureKey='unarmed'
  let recoverySpeed=defaultRecoverySpeed
  let stanceW=0,carriageW=0,bankRoll=0,lookYaw=0,lagSpeed=0,momentum=0,athleticLean=0
  let smoothPitch=0,heldPitch=0,pitchTarget=0,pitchRiseVel=0
  let smoothPelvisDrop=0,heldPelvisDrop=0,dropTarget=0,dropRiseVel=0
  let prevPelvisY=NaN,prevPelvisVy=0,pendingPitchHit=0
  const cur:PostureProfile={...profiles.unarmed}

  // Smooth slew-rate limiter: compresses downward fast, rises upward at a consistent global
  // athletic max speed with a ~35 ms amortization turnaround and soft top cushion.
  function slewUp(val:number,target:number,vel:number,maxSpeed:number,softZone:number,seconds:number){
    const gap=val-target
    const wantVel=maxSpeed*Math.min(1,gap/softZone)
    const nextVel=vel+(wantVel-vel)*(1-Math.exp(-28*seconds))
    const nextVal=Math.max(target,val-nextVel*seconds)
    return {val:nextVal,vel:nextVal<=target+1e-4?0:nextVel}
  }

  function blendProfile(target:PostureProfile,seconds:number){
    const k=seconds?1-Math.exp(-10*seconds):1
    cur.hipBladeDeg+=(target.hipBladeDeg-cur.hipBladeDeg)*k
    cur.footStagger+=(target.footStagger-cur.footStagger)*k
    cur.stanceWidth+=(target.stanceWidth-cur.stanceWidth)*k
    cur.hipDrop+=(target.hipDrop-cur.hipDrop)*k
    cur.torsoLeanDeg+=(target.torsoLeanDeg-cur.torsoLeanDeg)*k
    cur.runLeanDeg+=(target.runLeanDeg-cur.runLeanDeg)*k
    cur.shoulderTwistDeg+=(target.shoulderTwistDeg-cur.shoulderTwistDeg)*k
    cur.headPitchDeg+=(target.headPitchDeg-cur.headPitchDeg)*k
    cur.runStanceHold+=(target.runStanceHold-cur.runStanceHold)*k
    cur.inertiaScale+=(target.inertiaScale-cur.inertiaScale)*k
    cur.speedScale+=(target.speedScale-cur.speedScale)*k
  }

  function mulLocal(pose:Pose,bone:number,rot:Quaternion){
    q.fromArray(pose.rotations,4*bone).multiply(rot).toArray(pose.rotations,4*bone)
  }
  function premulLocal(pose:Pose,bone:number,rot:Quaternion){
    q.fromArray(pose.rotations,4*bone).premultiply(rot).toArray(pose.rotations,4*bone)
  }

  /** Step 1 (before combat): apply stance pelvis blade, coupled impact/launch pelvis height
   * recovery, hip drop, and staggered leg IK so pelvis height and torso uncoil together. */
  function applyLower(
    pose:Pose,seconds:number,weapon:PostureKey,speed:number,crouch:boolean,active:boolean,
    aiming:boolean,goalSpeed=speed,worldY=0,recoverActive=active
  ){
    activeKey=weapon
    const tgt=profiles[weapon]
    blendProfile(tgt,seconds)
    const k=seconds?1-Math.exp(-12*seconds):1
    const kAir=seconds?1-Math.exp(-22*seconds):1
    const kLag=seconds?1-Math.exp(-3.2*seconds):1
    lagSpeed+=(speed-lagSpeed)*kLag

    // Measure authored pelvis height & live vertical deceleration BEFORE modifying pelvis height.
    // Downward compression uses fast spring attack; upward stand-up uses one consistent global
    // rise speed so heavy drops, jumps, vaults, and gait shifts all recover at an even pace.
    const authoredPelvisY=pose.translations[3*pelvis+1]
    const worldPelvisY=worldY+authoredPelvisY
    const sampleDrop=MathUtils.clamp(restPelvisY-authoredPelvisY,0,.36)
    if(seconds>0&&Number.isFinite(prevPelvisY)){
      const pelvisVy=(worldPelvisY-prevPelvisY)/seconds
      const pelvisAy=(pelvisVy-prevPelvisVy)/seconds
      // Detect any vertical landing arrest (jump, drop, vault, clamber) cleanly above sprint bounce (~-1.1 m/s).
      if(prevPelvisVy<-1.50&&pelvisAy>18){
        const hitDrop=MathUtils.clamp((-prevPelvisVy-1.35)*.036,0,.14)*cur.inertiaScale
        const hitPitch=MathUtils.clamp((-prevPelvisVy-1.35)*.072,0,.28)*cur.inertiaScale
        dropTarget=Math.min(.32,Math.max(dropTarget,sampleDrop+hitDrop))
        pendingPitchHit=Math.max(pendingPitchHit,hitPitch)
      }
      prevPelvisVy=pelvisVy
    }else{
      prevPelvisVy=0
    }
    prevPelvisY=worldPelvisY

    // Horizontal acceleration drive signal (pushes hips slightly lower & torso forward on launch).
    const rawMom=active&&!aiming&&!crouch
      ?MathUtils.clamp((goalSpeed-lagSpeed)*.50+(speed-lagSpeed)*.50,-1.5,2.6):0
    if(seconds){
      const attack=rawMom>momentum&&rawMom>0
      const kMom=attack?1-Math.exp(-11*seconds):1-Math.exp(-3.5*seconds)
      momentum+=(rawMom-momentum)*kMom
    }

    const launchDrop=active&&momentum>0?Math.min(.042,momentum*.017)*cur.inertiaScale:0
    if(!seconds){
      smoothPelvisDrop=sampleDrop;heldPelvisDrop=sampleDrop;dropTarget=dropRiseVel=0
    }else{
      // Only track smoothPelvisDrop during locomotion so traversal crouches (drop/jump/vault)
      // never pull the locomotion baseline down and prematurely cancel landing rise.
      if(active)smoothPelvisDrop+=(sampleDrop-smoothPelvisDrop)*(1-Math.exp(-6*seconds))
      else smoothPelvisDrop+=(Math.min(sampleDrop,.05)-smoothPelvisDrop)*(1-Math.exp(-6*seconds))
      const refDrop=Math.min(.34,active?smoothPelvisDrop+launchDrop:sampleDrop)
      const downGoal=Math.max(refDrop,dropTarget)
      if(downGoal>heldPelvisDrop+1e-4){
        heldPelvisDrop+=(downGoal-heldPelvisDrop)*(1-Math.exp(-(dropTarget>refDrop?22:active?10:18)*seconds))
        dropRiseVel=0
        if(dropTarget>0&&heldPelvisDrop>=dropTarget-.006)dropTarget=0
      }else{
        dropTarget=0
        const next=slewUp(heldPelvisDrop,refDrop,dropRiseVel,recoverySpeed,.03,seconds)
        heldPelvisDrop=next.val;dropRiseVel=next.vel
      }
    }

    // Anticipate stance entry early when braking (goalSpeed == 0) so the final stop step
    // swings directly into guard in mid-air instead of planting flat and sliding afterward.
    const braking=goalSpeed<.15&&speed<3.4
    const wantStance=!active?0:crouch?(1-MathUtils.smoothstep(speed,.25,1.4))*.5:
      braking?1-MathUtils.smoothstep(speed,1.4,3.4):1-MathUtils.smoothstep(Math.max(speed,goalSpeed),.25,1.8)
    const wantCarriage=active?1:0
    carriageW+=(wantCarriage-carriageW)*k

    // Target per-foot stance offsets come directly from the active weapon profile so a
    // stationary equip/swap steps straight to the true landing spot in one clean step.
    const wantFoot=(i:number)=>{
      const lead=i===0,sign=lead?1:-1
      const footBlade=aiming?0:-tgt.hipBladeDeg*degree*wantStance
      return {
        dx:sign*(tgt.stanceWidth*.5)*wantStance,
        dz:(lead?tgt.footStagger*.48:-tgt.footStagger*.58)*wantStance,
        yaw:(lead?footBlade*.22:footBlade*.82),
        w:wantStance,
      }
    }
    const wants=[wantFoot(0),wantFoot(1)]

    for(let i=0;i<2;i++){
      const leg=legs[i],other=legs[1-i],w=wants[i]
      const planted=pose.curves[i]>.5
      if(!seconds){
        leg.dx=w.dx;leg.dz=w.dz;leg.yaw=w.yaw;leg.w=w.w;leg.step=0
      }else if(leg.step>0){
        leg.step+=seconds/.28
        if(leg.step>=1){
          leg.step=0
          leg.dx=leg.toDx;leg.dz=leg.toDz;leg.yaw=leg.toYaw;leg.w=leg.toW
        }else{
          // Unweight first (0..0.24) so grounding lock releases and foot clears floor before horizontal travel (0.24..0.84).
          const travel=MathUtils.smoothstep(leg.step,.24,.84)
          leg.dx=MathUtils.lerp(leg.fromDx,leg.toDx,travel)
          leg.dz=MathUtils.lerp(leg.fromDz,leg.toDz,travel)
          leg.yaw=MathUtils.lerp(leg.fromYaw,leg.toYaw,travel)
          leg.w=MathUtils.lerp(leg.fromW,leg.toW,travel)
        }
      }else if(!planted){
        // Foot is naturally airborne in a stride or final braking swing: carry directly into stance.
        leg.dx+=(w.dx-leg.dx)*kAir
        leg.dz+=(w.dz-leg.dz)*kAir
        leg.yaw+=(w.yaw-leg.yaw)*kAir
        leg.w+=(w.w-leg.w)*kAir
      }else{
        const err=Math.hypot(w.dx-leg.dx,w.dz-leg.dz)
        if(err<.018&&Math.abs(w.yaw-leg.yaw)<.12){
          leg.dx+=(w.dx-leg.dx)*(1-Math.exp(-5*seconds))
          leg.dz+=(w.dz-leg.dz)*(1-Math.exp(-5*seconds))
          leg.yaw+=(w.yaw-leg.yaw)*(1-Math.exp(-5*seconds))
          leg.w+=(w.w-leg.w)*(1-Math.exp(-5*seconds))
        }else if(speed<.40&&other.step===0&&pose.curves[1-i]>.5){
          // Settled with both feet down: lift and step cleanly (right foot steps back first).
          const rightErr=Math.hypot(wants[1].dx-legs[1].dx,wants[1].dz-legs[1].dz)
          if(i===1||rightErr<.025){
            leg.step=.001
            leg.fromDx=leg.dx;leg.fromDz=leg.dz;leg.fromYaw=leg.yaw;leg.fromW=leg.w
            leg.toDx=w.dx;leg.toDz=w.dz;leg.toYaw=w.yaw;leg.toW=w.w
            leg.stepDist=err
          }
        }
        // Otherwise hold committed (dx, dz, yaw) frozen while planted so the shoe never slides.
      }
    }

    const targetStanceW=(legs[0].w+legs[1].w)*.5
    stanceW+=(targetStanceW-stanceW)*k
    const recoverWeight=active||recoverActive?1:0
    const dropAllowance=!crouch&&!aiming?1:0
    // Compare against smoothed baseline during active locomotion so natural per-stride
    // pelvis bounce rides completely untouched instead of being flattened by leg IK.
    const dropLag=Math.max(0,heldPelvisDrop-(active?smoothPelvisDrop:sampleDrop))
    const recoveryDrop=MathUtils.clamp(dropLag*dropAllowance,0,.30)*recoverWeight
    const anyOffset=legs.some(l=>l.step>0||Math.abs(l.dx)>.002||Math.abs(l.dz)>.002||Math.abs(l.yaw)>.002)
    if(stanceW<.002&&!anyOffset&&recoveryDrop<.002)return

    const bladeRad=-cur.hipBladeDeg*degree*stanceW
    const drop=cur.hipDrop*stanceW*(crouch?.2:1)+recoveryDrop

    // Snapshot base ankle & knee positions before shifting pelvis so planted feet stay locked
    // and knees flex strictly along each stride's natural bend plane.
    forwardKinematics(pose,world)
    for(const leg of legs){
      leg.base.fromArray(world.translations,3*leg.ankle)
      leg.kneePos.fromArray(world.translations,3*leg.knee)
      leg.hipBase.fromArray(world.translations,3*leg.hip)
      leg.rot.fromArray(world.rotations,4*leg.ankle)
    }

    // Apply coupled pelvis drop and right-side-back hip blade rotation.
    if(drop)pose.translations[3*pelvis+1]=Math.max(.48,authoredPelvisY-drop)
    if(bladeRad&&!aiming){
      q2.setFromAxisAngle(up,bladeRad)
      premulLocal(pose,pelvis,q2)
    }

    // Recompute hip world positions and solve both legs to their committed non-sliding offsets.
    forwardKinematics(pose,world)
    for(let i=0;i<2;i++){
      const leg=legs[i]
      hipPos.fromArray(world.translations,3*leg.hip)
      leg.target.copy(leg.base)
      leg.target.x+=leg.dx
      leg.target.z+=leg.dz
      // Parabolic lift and contact release during a procedural adjustment step.
      let stepArc=0
      if(leg.step>0){
        if(leg.step<.90)pose.curves[i]=0
        if(leg.step>.02&&leg.step<.95){
          const u=(leg.step-.02)/.93
          stepArc=Math.sin(Math.PI*u)
          const liftH=MathUtils.clamp(leg.stepDist*.38,.07,.105)
          leg.target.y+=stepArc*liftH
        }
      }
      // Clamp ankle target safely within anatomical leg reach (only reserve 12mm for bladed stance).
      v.copy(leg.target).sub(hipPos)
      const maxR=leg.length-(anyOffset?.012:.002)
      if(v.length()>maxR)leg.target.copy(hipPos).addScaledVector(v.normalize(),maxR)

      e.setFromQuaternion(leg.rot,'YXZ')
      e.y=MathUtils.lerp(e.y,leg.yaw,leg.w)
      if(stepArc>.01)e.x+=stepArc*.18
      leg.orient.setFromEuler(e)
      // Preserve the animation's own knee plane during running/landing compression, blending
      // smoothly to the foot-forward pole only when in bladed combat stance.
      poleDir.copy(leg.kneePos).addScaledVector(leg.hipBase,-.5).addScaledVector(leg.base,-.5)
      if(poleDir.lengthSq()<1e-4)poleDir.set(Math.sin(e.y),0,Math.cos(e.y))
      else poleDir.normalize()
      leg.pole.set(Math.sin(e.y),0,Math.cos(e.y)).lerp(poleDir,1-leg.w).normalize().multiplyScalar(.5).add(hipPos)
      solve(pose,leg.chain,leg.target.toArray(),{
        pole:leg.pole.toArray(),orientation:leg.orient.toArray(),limits:true
      })
    }
  }

  /** Step 2 (after combat): apply speed-driven athletic carriage, asymmetric impact & state-shift
   * upper-body recovery lag, anticipatory turn look & bank, shoulder twist, and horizon gaze. */
  function applyUpper(
    pose:Pose,weapon:PostureKey,speed:number,active:boolean,aiming:boolean,
    seconds=0,turnRate=0,goalSpeed=speed,turnError=0,crouch=false,grade=0,_worldY=0,recoverActive=active
  ){
    const kDyn=seconds?1-Math.exp(-8*seconds):1

    // Measure current authored world chest pitch on EVERY frame (including jumps, drops, vaults,
    // and clambers) so upper-body uncoil obeys the exact same global rise rate as pelvis height.
    forwardKinematics(pose,world)
    q.fromArray(world.rotations,4*chest)
    e.setFromQuaternion(q,'YXZ')
    const authoredChestPitch=e.x

    const runFrac=MathUtils.smoothstep(speed,1.6,3.6)
    const sprintFrac=MathUtils.smoothstep(speed,4.2,6.6)
    const desiredChestPitch=(MathUtils.lerp(7,cur.runLeanDeg,runFrac)+sprintFrac*5)*degree
    const wantAthletic=active&&!crouch&&!aiming&&runFrac>.01
      ?Math.max(0,desiredChestPitch-authoredChestPitch)*runFrac*.85:0
    athleticLean+=(wantAthletic-athleticLean)*(seconds?1-Math.exp(-5*seconds):1)

    const capPitch=crouch?28*degree:44*degree
    const samplePitch=Math.min(capPitch,Math.max(0,authoredChestPitch))
    if(pendingPitchHit>0){
      pitchTarget=Math.min(capPitch,Math.max(pitchTarget,samplePitch+pendingPitchHit))
      pendingPitchHit=0
    }

    const launchPitch=active&&momentum>0?Math.min(14*degree,momentum*5.4*degree*cur.inertiaScale):0
    const uncoilRate=recoverySpeed*120*degree // 0.95 m/s -> 114 deg/s athletic trunk extension
    if(!seconds){
      smoothPitch=samplePitch;heldPitch=samplePitch;pitchTarget=pitchRiseVel=0
    }else{
      smoothPitch+=(samplePitch-smoothPitch)*(1-Math.exp(-6*seconds))
      const refPitch=Math.min(capPitch,active?smoothPitch+athleticLean+launchPitch:samplePitch)
      const downGoal=Math.max(refPitch,pitchTarget)
      if(downGoal>heldPitch+1e-4){
        heldPitch+=(downGoal-heldPitch)*(1-Math.exp(-(pitchTarget>refPitch?24:active?12:20)*seconds))
        pitchRiseVel=0
        if(pitchTarget>0&&heldPitch>=pitchTarget-.012)pitchTarget=0
      }else{
        pitchTarget=0
        const next=slewUp(heldPitch,refPitch,pitchRiseVel,uncoilRate,4*degree,seconds)
        heldPitch=next.val;pitchRiseVel=next.vel
      }
    }

    // Deadzone bank & look so straight-line running keeps clean symmetric spine carriage.
    const activeTurn=Math.abs(turnRate)>.35?turnRate-Math.sign(turnRate)*.35:0
    const wantBank=active&&!aiming&&speed>.8?MathUtils.clamp(-speed*activeTurn*.016,-.11,.11):0
    const wantLook=active&&!aiming&&speed>.25&&Math.abs(turnError)>.14?MathUtils.clamp(turnError*.35,-.42,.42):0
    bankRoll+=(wantBank-bankRoll)*kDyn
    lookYaw+=(wantLook-lookYaw)*kDyn

    // Apply consistent rate-limited uncoil across both post-touchdown traversal & locomotion frames.
    const recoverWeight=active||recoverActive?1:0
    const postImpactWeight=active?carriageW:recoverActive?1:0
    if(recoverWeight<.002)return

    const posRoom=MathUtils.clamp((46*degree-authoredChestPitch)/(14*degree),0,1)
    const lagAllowance=!aiming&&!crouch?1:0
    const basePitch=active?authoredChestPitch+athleticLean:authoredChestPitch
    const pitchLag=Math.max(0,heldPitch-basePitch)
    const recoveryPitch=MathUtils.clamp(pitchLag*lagAllowance,0,32*degree)*posRoom
    const leanRad=(active?cur.torsoLeanDeg*degree+athleticLean:0)*postImpactWeight+recoveryPitch*recoverWeight

    const hold=MathUtils.clamp(cur.runStanceHold,0,1)
    const moveTwist=MathUtils.lerp(hold,1,stanceW)
    const allowTwist=active&&!(weapon==='carbine'&&aiming)
    const extraRunBlade=(1-stanceW)*hold*.45*cur.hipBladeDeg
    const twistRad=allowTwist?-(cur.shoulderTwistDeg*moveTwist+extraRunBlade)*degree*carriageW:0

    if(Math.abs(leanRad)>.001){
      q2.setFromAxisAngle(pitchAxis,leanRad*.42);mulLocal(pose,spine,q2)
      q2.setFromAxisAngle(pitchAxis,leanRad*.58);mulLocal(pose,chest,q2)
    }
    if(active&&Math.abs(bankRoll)>.001){
      q2.setFromAxisAngle(rollAxis,bankRoll*.45);mulLocal(pose,spine,q2)
      q2.setFromAxisAngle(rollAxis,bankRoll*.55);mulLocal(pose,chest,q2)
    }
    const upperYaw=twistRad+(active&&!aiming?lookYaw*.30:0)
    if(Math.abs(upperYaw)>.001){
      q2.setFromAxisAngle(up,upperYaw*.42);mulLocal(pose,spine,q2)
      q2.setFromAxisAngle(up,upperYaw*.58);mulLocal(pose,chest,q2)
    }
    if(active&&!aiming&&Math.abs(bankRoll)>.001){
      q2.setFromAxisAngle(rollAxis,-bankRoll*.5);mulLocal(pose,neck,q2)
    }

    // World-horizon gaze stabilizer: keeps the head level along the heading (+ turn anticipation,
    // slope grade, and user Head Pitch knob) across every animation, eliminating chin-up drift
    // in jog/run and floor-staring in crouch while preserving ~20% of natural SOMA head bob.
    if(!aiming){
      forwardKinematics(pose,world)
      headPos.fromArray(world.translations,3*head)
      const slopePitch=MathUtils.clamp(-grade*.45,-.22,.22)
      const gazePitch=MathUtils.clamp(slopePitch+cur.headPitchDeg*degree,-.5,.5)
      const dist=20,horiz=Math.cos(gazePitch)*dist
      const yawGaze=active?lookYaw:0
      const gaze:Vec3=[
        headPos.x+Math.sin(yawGaze)*horiz,
        headPos.y-Math.sin(gazePitch)*dist,
        headPos.z+Math.cos(yawGaze)*horiz,
      ]
      lookAt(pose,'neck',gaze,{weight:.34*postImpactWeight,scratch:world})
      lookAt(pose,'head',gaze,{weight:.80*postImpactWeight,scratch:world})
    }
    applyJointLimits(pose,limits)
  }

  function reset(){
    stanceW=carriageW=bankRoll=lookYaw=lagSpeed=momentum=athleticLean=0
    smoothPitch=heldPitch=pitchTarget=pitchRiseVel=0
    smoothPelvisDrop=heldPelvisDrop=dropTarget=dropRiseVel=0
    prevPelvisVy=pendingPitchHit=0;prevPelvisY=NaN
    for(const leg of legs)leg.dx=leg.dz=leg.yaw=leg.w=leg.step=leg.stepDist=0
    Object.assign(cur,profiles[activeKey])
  }

  function resetPreset(key:PostureKey){
    Object.assign(profiles[key],defaultPostures[key])
    recoverySpeed=defaultRecoverySpeed
  }

  return {
    applyLower,applyUpper,reset,resetPreset,profiles,
    get current(){return cur},
    get speedScale(){return cur.speedScale},
    get recoverySpeed(){return recoverySpeed},
    set recoverySpeed(v:number){recoverySpeed=MathUtils.clamp(v,.30,1.60)},
  }
}
