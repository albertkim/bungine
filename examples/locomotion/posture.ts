import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {createPose,forwardKinematics,type Pose,type Skeleton} from '@bungine/renderer/animation'
import {createLimbSolver,transportPole} from '@bungine/renderer/animation/ik'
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
    hipBladeDeg:14,footStagger:.18,stanceWidth:.05,hipDrop:.035,
    torsoLeanDeg:3,runLeanDeg:21,shoulderTwistDeg:5,headPitchDeg:2,runStanceHold:.10,inertiaScale:1.15,speedScale:1.02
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
  const neckLimits={bones:[neck],soft:false,scratch:new Float32Array(12)}
  const headLimits={bones:[head],soft:false,scratch:new Float32Array(12)}
  const arms=(['left','right'] as const).map((side,i)=>({
    sign:i===0?1:-1,
    clavicle:skeleton.index(side+'Clavicle'),
    shoulder:skeleton.index(side+'Shoulder'),
    elbow:skeleton.index(side+'Elbow'),
    wrist:skeleton.index(side+'Wrist'),
  }))
  const legs=(['left','right'] as const).map((side,i)=>{
    const hip=skeleton.index(side+'Hip'),knee=skeleton.index(side+'Knee'),ankle=skeleton.index(side+'Ankle')
    const length=new Vector3().fromArray(skeleton.rest.translations,3*knee).length()+
      new Vector3().fromArray(skeleton.rest.translations,3*ankle).length()
    const hipHalfW=Math.abs(skeleton.rest.translations[3*hip])
    return {sign:i===0?1:-1,chain:[hip,knee,ankle] as const,hip,knee,ankle,length,hipHalfW,
      base:new Vector3(),kneePos:new Vector3(),hipBase:new Vector3(),
      rot:new Quaternion(),target:new Vector3(),pole:new Vector3(),orient:new Quaternion(),
      dx:0,dz:0,yaw:0,w:0,step:0,femDx:0,femSweep:0,femSweepVel:0,
      fromDx:0,fromDz:0,fromYaw:0,fromW:0,
      toDx:0,toDz:0,toYaw:0,toW:0,stepDist:0}
  })
  const q=new Quaternion(),q2=new Quaternion(),e=new Euler(),v=new Vector3(),hipPos=new Vector3(),poleDir=new Vector3()
  const qParent=new Quaternion(),qInv=new Quaternion(),qWorldYaw=new Quaternion(),qGoal=new Quaternion(),qCurW=new Quaternion(),qTargetW=new Quaternion()
  let activeKey:PostureKey='unarmed'
  let recoverySpeed=defaultRecoverySpeed
  let femininity=0,femLoad=0,femLoadVel=0,femStride=0,femStrideVel=0,femMoveW=0,femIdleW=0,femPelvisRoll=0,femPelvisYaw=0
  let stanceW=0,carriageW=0,guardCoilW=0,crouchW=0,bankRoll=0,lookYaw=0,lagSpeed=0,momentum=0,athleticLean=0
  let smoothPitch=0,heldPitch=0,pitchTarget=0,pitchRiseVel=0
  let smoothPelvisDrop=0,heldPelvisDrop=0,dropTarget=0,dropRiseVel=0,lastSampleDrop=0
  let pendingPitchHit=0
  const cur:PostureProfile={...profiles.unarmed}

  // Critically-damped 2nd-order spring: guarantees C1 velocity continuity (no sharp corners/jerks).
  function springTo(val:number,vel:number,target:number,omega:number,seconds:number){
    const e=Math.exp(-omega*seconds)
    const err=val-target
    const c=vel+omega*err
    return {val:target+(err+c*seconds)*e,vel:(vel-omega*c*seconds)*e}
  }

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
  /** Rotate a bone around model vertical +Y so twisting a forward-pitched spine/chest never induces sideways roll. */
  function applyWorldYaw(pose:Pose,bone:number,angle:number){
    const parent=pose.skeleton.parents[bone]
    qWorldYaw.setFromAxisAngle(up,angle)
    if(parent<0){premulLocal(pose,bone,qWorldYaw);return}
    forwardKinematics(pose,world)
    qParent.fromArray(world.rotations,4*parent)
    qInv.copy(qParent).invert().multiply(qWorldYaw).multiply(qParent)
    premulLocal(pose,bone,qInv)
  }
  /** Slerp a bone's model-space orientation toward a roll-free target orientation. */
  function alignWorld(pose:Pose,bone:number,goal:Quaternion,weight:number){
    const w=MathUtils.clamp(weight,0,1)
    if(w<=1e-4)return
    forwardKinematics(pose,world)
    qCurW.fromArray(world.rotations,4*bone)
    qTargetW.copy(qCurW).slerp(goal,w)
    const parent=pose.skeleton.parents[bone]
    if(parent<0){qTargetW.toArray(pose.rotations,4*bone);return}
    qParent.fromArray(world.rotations,4*parent).invert()
    qParent.multiply(qTargetW).toArray(pose.rotations,4*bone)
  }

  /** Trigger explicit vertical landing absorption from a known touchdown speed (m/s). */
  function onImpact(downSpeed:number){
    if(downSpeed<=1.35)return
    const hitDrop=MathUtils.clamp((downSpeed-1.35)*.036,0,.14)*cur.inertiaScale
    const hitPitch=MathUtils.clamp((downSpeed-1.35)*.072,0,.28)*cur.inertiaScale
    dropTarget=Math.min(.32,Math.max(dropTarget,Math.max(lastSampleDrop,.11)+hitDrop))
    pendingPitchHit=Math.max(pendingPitchHit,hitPitch)
  }

  /** Step 1 (before combat): apply stance pelvis blade, coupled impact/launch pelvis height
   * recovery, hip drop, and staggered leg IK so pelvis height and torso uncoil together. */
  function applyLower(
    pose:Pose,seconds:number,weapon:PostureKey,speed:number,crouch:boolean,active:boolean,
    aiming:boolean,goalSpeed=speed,recoverActive=active,turning=false
  ){
    activeKey=weapon
    const tgt=profiles[weapon]
    blendProfile(tgt,seconds)
    const k=seconds?1-Math.exp(-12*seconds):1
    const kAir=seconds?1-Math.exp(-22*seconds):1
    const kLag=seconds?1-Math.exp(-3.2*seconds):1
    lagSpeed+=(speed-lagSpeed)*kLag

    // Measure authored pelvis height BEFORE modifying it. Downward compression uses fast spring
    // attack (driven by explicit onImpact calls or clip crouch); upward rise uses one global speed.
    const authoredPelvisY=pose.translations[3*pelvis+1]
    const sampleDrop=MathUtils.clamp(restPelvisY-authoredPelvisY,0,.36)
    lastSampleDrop=sampleDrop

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
    }else if(!active&&!recoverActive){
      // Non-impact traversals (e.g. clamber top-out) keep baseline synced so exiting clamber
      // never triggers a sudden downward pelvis drop snap on frame 1 of locomotion.
      const kSync=1-Math.exp(-10*seconds)
      smoothPelvisDrop+=(sampleDrop-smoothPelvisDrop)*kSync
      if(dropTarget<=0){heldPelvisDrop=smoothPelvisDrop;dropRiseVel=0}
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
    // Keep deep crouch free of wide standing foot-stagger/hip-blade offsets so crouched
    // weapon holds never jam the ankle against its dorsiflexion/twist limit.
    const braking=goalSpeed<.15&&speed<3.4
    const wantStance=!active||crouch?0:
      braking?1-MathUtils.smoothstep(speed,1.4,3.4):1-MathUtils.smoothstep(Math.max(speed,goalSpeed),.25,1.8)
    const wantCarriage=active?1:0
    carriageW+=(wantCarriage-carriageW)*k

    // Target per-foot stance offsets come directly from the active weapon profile so a
    // stationary equip/swap steps straight to the true landing spot in one clean step.
    // Katana Guard drops into a wider, lower Sekiro defensive coil; crouch drops deeper & lower.
    const wantGuardCoil=active&&!crouch&&weapon==='katana'&&aiming?1:0
    guardCoilW+=(wantGuardCoil-guardCoilW)*(seconds?1-Math.exp(-8*seconds):1)
    const wantCrouch=active&&crouch?1:0
    crouchW+=(wantCrouch-crouchW)*(seconds?1-Math.exp(-10*seconds):1)
    const wantFoot=(i:number)=>{
      const lead=i===0,sign=lead?1:-1
      const footBlade=aiming?0:-tgt.hipBladeDeg*degree*wantStance
      const wExtra=.08*guardCoilW,sExtra=.10*guardCoilW
      return {
        dx:sign*((tgt.stanceWidth+wExtra)*.5)*wantStance,
        dz:(lead?(tgt.footStagger+sExtra)*.48:-(tgt.footStagger+sExtra)*.58)*wantStance,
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
      }else if(!planted||!active||goalSpeed>.25){
        // Foot is airborne, an action owns footwork, or player is starting to move:
        // carry stance offsets smoothly to target without riveting a planted foot on A/D starts.
        const kFade=!active?(seconds?1-Math.exp(-16*seconds):1):goalSpeed>.25?(seconds?1-Math.exp(-10*seconds):1):kAir
        leg.dx+=(w.dx-leg.dx)*kFade
        leg.dz+=(w.dz-leg.dz)*kFade
        leg.yaw+=(w.yaw-leg.yaw)*kFade
        leg.w+=(w.w-leg.w)*kFade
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

    // Procedural feminine gait envelope: full graceful sway & inline steps at walk,
    // tapering progressively with speed into run and sprint so fast running stays athletic,
    // and suppressed during crouch, aim, or wide combat stances.
    const femAllowed=active&&!crouch&&!aiming&&!turning&&femininity>.001
    const moveRamp=MathUtils.smoothstep(speed,.15,.85)
    const fastRunFrac=MathUtils.smoothstep(speed,1.9,4.4)
    const fastSprintFrac=MathUtils.smoothstep(speed,4.0,6.8)
    const speedTaper=1-fastRunFrac*.55-fastSprintFrac*.28
    const combatTaper=1-stanceW*.85
    const wantFemMove=femAllowed?femininity*moveRamp*speedTaper*combatTaper:0
    const wantFemIdle=femAllowed&&weapon==='unarmed'?femininity*(1-moveRamp)*combatTaper:0
    const kFem=seconds?1-Math.exp(-8*seconds):1
    femMoveW+=(wantFemMove-femMoveW)*kFem
    femIdleW+=(wantFemIdle-femIdleW)*kFem

    const anyStanceOffset=legs.some(l=>l.step>0||Math.abs(l.dx)>.002||Math.abs(l.dz)>.002||Math.abs(l.yaw)>.002)
    const anyFem=femMoveW>.003||femIdleW>.003||legs.some(l=>Math.abs(l.femDx)>.002||Math.abs(l.femSweep)>.002)
    if(stanceW<.002&&!anyStanceOffset&&recoveryDrop<.002&&!anyFem&&crouchW<.002){
      femPelvisRoll=femPelvisYaw=0
      return
    }

    const bladeRad=-cur.hipBladeDeg*degree*stanceW
    const crouchDrop=.085*crouchW
    const drop=(cur.hipDrop+.095*guardCoilW)*stanceW*(crouch?.2:1)+recoveryDrop+crouchDrop

    // Snapshot base ankle & knee positions before shifting pelvis so planted feet stay locked
    // and knees flex strictly along each stride's natural bend plane.
    forwardKinematics(pose,world)
    for(const leg of legs){
      leg.base.fromArray(world.translations,3*leg.ankle)
      leg.kneePos.fromArray(world.translations,3*leg.knee)
      leg.hipBase.fromArray(world.translations,3*leg.hip)
      leg.rot.fromArray(world.rotations,4*leg.ankle)
    }

    // Purely continuous harmonic stride-phase signals (no binary contact step jumps!) filtered
    // by a critically-damped 2nd-order spring so hip sway & roll stay silky smooth without kinks.
    const runFracLower=MathUtils.smoothstep(speed,2.0,4.2)
    const heightScale=MathUtils.lerp(.075,.115,runFracLower)
    const rawLoad=Math.tanh((legs[1].base.y-legs[0].base.y)/heightScale)
    const rawStride=Math.tanh((legs[0].base.z-legs[1].base.z)/.36)
    if(!seconds){
      femLoad=rawLoad;femLoadVel=0
      femStride=rawStride;femStrideVel=0
    }else{
      const omegaHip=MathUtils.lerp(10.5,14,runFracLower)
      const nextL=springTo(femLoad,femLoadVel,rawLoad,omegaHip,seconds)
      femLoad=nextL.val;femLoadVel=nextL.vel
      const nextS=springTo(femStride,femStrideVel,rawStride,omegaHip+2,seconds)
      femStride=nextS.val;femStrideVel=nextS.vel
    }

    // Tightrope midline foot placement (updated only while cleanly airborne so planted shoes
    // never slide) plus a phase-led C2-continuous outward sweep: target peaks behind the stance
    // foot so spring lag lands peak outward clearance right as the swinging foot passes beside
    // the planted ankle, then returns smoothly to the centerline well before heel-strike.
    const minAnkleY=Math.min(legs[0].base.y,legs[1].base.y)
    const arcAmp=MathUtils.lerp(.082,.042,runFracLower)
    const peakLead=MathUtils.lerp(-.28,-.38,runFracLower)
    const halfWidth=MathUtils.lerp(.34,.46,runFracLower)
    const omegaFoot=MathUtils.lerp(13.5,17,runFracLower)
    for(let i=0;i<2;i++){
      const leg=legs[i],other=legs[1-i]
      const planted=pose.curves[i]>.5
      const inlineX=MathUtils.lerp(.012,.034,runFracLower)
      const currentX=leg.sign*leg.base.x
      const pullIn=Math.max(0,currentX-inlineX)
      const wantFemDx=-leg.sign*pullIn*femMoveW
      const liftFrac=MathUtils.smoothstep(leg.base.y-minAnkleY,.008,.055)
      const footRelZ=leg.base.z-other.base.z
      const passWindow=1-MathUtils.smoothstep(Math.abs(footRelZ-peakLead),.03,halfWidth)
      const targetSweep=liftFrac*passWindow*femMoveW
      if(!seconds){
        leg.femDx=wantFemDx;leg.femSweep=targetSweep;leg.femSweepVel=0
      }else{
        if(!planted&&liftFrac>.15){
          leg.femDx+=(wantFemDx-leg.femDx)*(1-Math.exp(-10*seconds))
        }else if(femMoveW<.02){
          leg.femDx+=(0-leg.femDx)*(1-Math.exp(-6*seconds))
        }
        const nextSw=springTo(leg.femSweep,leg.femSweepVel,targetSweep,omegaFoot,seconds)
        leg.femSweep=MathUtils.clamp(nextSw.val,0,1.15)
        leg.femSweepVel=nextSw.vel
      }
    }

    // Rhythmic pelvis lateral sway, oblique hip drop, and stride-synced pelvic yaw
    // (plus subtle relaxed contrapposto when standing idle unarmed).
    const idleShift=-.012*femIdleW
    const idleRoll=-2.6*degree*femIdleW
    const swayAmp=.040
    const rollAmp=8.4*degree
    const yawAmp=8.5*degree
    const femPelvisX=femLoad*swayAmp*femMoveW+idleShift
    femPelvisRoll=femLoad*rollAmp*femMoveW+idleRoll
    femPelvisYaw=-femStride*yawAmp*femMoveW

    // Apply coupled pelvis drop, lateral hip sway, and pelvis rotations.
    if(Math.abs(femPelvisX)>1e-4)pose.translations[3*pelvis]+=femPelvisX
    if(drop)pose.translations[3*pelvis+1]=Math.max(.48,authoredPelvisY-drop)
    if(Math.abs(femPelvisRoll)>1e-4){
      q2.setFromAxisAngle(rollAxis,femPelvisRoll)
      premulLocal(pose,pelvis,q2)
    }
    const pelvisYawTotal=(bladeRad&&!aiming?bladeRad:0)+femPelvisYaw
    if(Math.abs(pelvisYawTotal)>1e-4){
      q2.setFromAxisAngle(up,pelvisYawTotal)
      premulLocal(pose,pelvis,q2)
    }

    // Only solve lower-body leg IK here when procedural stance or feminine foot placement
    // actually moves the pelvis laterally/rotationally or offsets feet. Pure vertical recoveryDrop
    // is handled cleanly by grounding.ts right after this pass without redundant double-IK.
    const needLegIK=anyStanceOffset||(!turning&&anyFem)||Math.abs(bladeRad)>.002&&!aiming
    if(!needLegIK)return

    // Recompute hip world positions and solve both legs to their committed non-sliding offsets.
    forwardKinematics(pose,world)
    for(let i=0;i<2;i++){
      const leg=legs[i]
      hipPos.fromArray(world.translations,3*leg.hip)
      leg.target.copy(leg.base)
      // Smoothly release inward midline offset and arc outward as the swinging leg wraps around.
      const sweep=Math.min(1,Math.max(0,leg.femSweep))
      const femOff=leg.femDx*(1-sweep)+leg.sign*arcAmp*sweep
      leg.target.x+=leg.dx+femOff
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
      const maxR=leg.length-(anyStanceOffset?.012:.002)
      if(v.length()>maxR)leg.target.copy(hipPos).addScaledVector(v.normalize(),maxR)

      e.setFromQuaternion(leg.rot,'YXZ')
      e.y=MathUtils.lerp(e.y,leg.yaw,leg.w)
      if(femMoveW>.01)e.y=MathUtils.lerp(e.y,e.y*.45,femMoveW)
      if(stepArc>.01)e.x+=stepArc*.18
      leg.orient.setFromEuler(e)
      // Use transportPole so the authored knee plane rotates cleanly onto the new hip-to-target
      // axis without ever flipping across a hip swing limit during sharp 180 cuts.
      const tp=transportPole(
        leg.hipBase.toArray(),leg.kneePos.toArray(),leg.base.toArray(),
        leg.target.toArray(),[hipPos.x+leg.sign*.1,hipPos.y,hipPos.z+1]
      )
      poleDir.set(tp[0]-hipPos.x,tp[1]-hipPos.y,tp[2]-hipPos.z)
      if(poleDir.lengthSq()<1e-4)poleDir.set(Math.sin(e.y),0,Math.cos(e.y))
      else poleDir.normalize()
      if(femMoveW>.01){
        // Narrow stance knee alignment, opening smoothly outward as the swinging leg wraps around.
        poleDir.x=poleDir.x*MathUtils.lerp(1,.50,femMoveW)+leg.sign*.20*sweep
        poleDir.normalize()
      }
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
    seconds=0,turnRate=0,goalSpeed=speed,turnError=0,crouch=false,grade=0,recoverActive=active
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
    if(recoverWeight>=.002){
      const posRoom=MathUtils.clamp((46*degree-authoredChestPitch)/(14*degree),0,1)
      const lagAllowance=!aiming&&!crouch?1:0
      const basePitch=active?authoredChestPitch+athleticLean:authoredChestPitch
      const pitchLag=Math.max(0,heldPitch-basePitch)
      const recoveryPitch=MathUtils.clamp(pitchLag*lagAllowance,0,32*degree)*posRoom
      const crouchSlouch=13*degree*crouchW
      const leanRad=(active?(!aiming&&!crouch?cur.torsoLeanDeg*degree:0)+athleticLean:0)*postImpactWeight+
        crouchSlouch+recoveryPitch*recoverWeight-(active&&!aiming&&!crouch?2.8*degree*(1-runFrac)*(femMoveW+femIdleW):0)

      const hold=MathUtils.clamp(cur.runStanceHold,0,1)
      const moveTwist=MathUtils.lerp(hold,1,stanceW)
      // Combat aiming/guarding owns upper-body orientation and head aim; never twist on top of it.
      const allowTwist=active&&!aiming
      // Keep extraRunBlade strictly for standing running; crouch retains a modest ready shoulder angle.
      const crouchTwist=crouch?.45:1
      const extraRunBlade=!crouch?(1-stanceW)*hold*.45*cur.hipBladeDeg:0
      const twistRad=allowTwist?-(cur.shoulderTwistDeg*moveTwist*crouchTwist+extraRunBlade)*degree*carriageW:0
      const upperYaw=twistRad+(active&&!aiming?lookYaw*.30:0)-femPelvisYaw

      if(Math.abs(leanRad)>.001){
        q2.setFromAxisAngle(pitchAxis,leanRad*.42);mulLocal(pose,spine,q2)
        q2.setFromAxisAngle(pitchAxis,leanRad*.58);mulLocal(pose,chest,q2)
      }
      // True lumbar S-curve counter-flexion: +Z pelvis roll already leans the spine back toward
      // X=0 (cancelling the +X hip shift!), then chest counter-rolls -Z so the shoulders stay
      // both centered over the walking line AND horizontally level while the hips sway underneath.
      const spineRoll=(active?bankRoll*.45:0)+femPelvisRoll*.22
      const chestRoll=(active?bankRoll*.55:0)-femPelvisRoll*1.18
      if(Math.abs(spineRoll)>.001){
        q2.setFromAxisAngle(rollAxis,spineRoll);mulLocal(pose,spine,q2)
      }
      if(Math.abs(chestRoll)>.001){
        q2.setFromAxisAngle(rollAxis,chestRoll);mulLocal(pose,chest,q2)
      }
      if(Math.abs(upperYaw)>.001){
        applyWorldYaw(pose,spine,upperYaw*.45)
        applyWorldYaw(pose,chest,upperYaw*.55)
      }

      // Closer, softer unarmed shoulder & arm carriage decoupled from hip-sway speed taper:
      // stays neutral/relaxed at idle so hands never clip the hips/thighs, then engages across
      // walk, run, and sprint (walk forearms angle clear of hips; run/sprint front swings drive inward).
      const femArm=active&&!aiming&&!crouch&&weapon==='unarmed'&&femininity>.001?femininity*carriageW:0
      if(femArm>.003){
        const moveArm=MathUtils.smoothstep(speed,.15,.85)
        const walkSoft=1-runFrac*.80
        // Full elbows-in + outward forearm poise at walk; gentler, clearer hip clearance at run;
        // close to natural athletic arm drive at sprint.
        const moveAdduct=MathUtils.lerp(11.5,MathUtils.lerp(3.5,2.5,sprintFrac),runFrac)
        const adductDeg=MathUtils.lerp(.5,moveAdduct,moveArm)
        const clavRetract=MathUtils.lerp(0,MathUtils.lerp(5.5,MathUtils.lerp(2.5,1.5,sprintFrac),runFrac),moveArm)
        const clavDrop=MathUtils.lerp(1.5,MathUtils.lerp(3.5,MathUtils.lerp(1.5,1.0,sprintFrac),runFrac),moveArm)
        const backDeg=6.0*moveArm*walkSoft
        const elbowBendDeg=MathUtils.lerp(4.0,12.0,moveArm)*walkSoft
        for(const arm of arms){
          const s=arm.sign
          // Measure each arm's live fore-aft swing phase from FK so run/sprint front swings
          // gently angle the forearm inward while keeping clear daylight past the hips.
          const wristAhead=world.translations[3*arm.wrist+2]-world.translations[3*arm.shoulder+2]
          const frontSwing=MathUtils.smoothstep(wristAhead,-.02,.20)
          const runInRot=-MathUtils.lerp(8.5,6.0,sprintFrac)*frontSwing
          const runCarry=MathUtils.lerp(2.5,MathUtils.lerp(-1.5,0,sprintFrac),frontSwing)
          const walkYaw=MathUtils.lerp(4.0,15.0,moveArm)
          const walkCarry=MathUtils.lerp(3.5,7.5,moveArm)
          const yawDeg=MathUtils.lerp(walkYaw,runInRot,runFrac)
          const carryDeg=MathUtils.lerp(walkCarry,runCarry,runFrac)
          // Gently retract and relax the clavicle during movement so shoulders read narrower and poised.
          e.set(0,s*clavRetract*degree*femArm,-s*clavDrop*degree*femArm,'YXZ')
          q2.setFromEuler(e);mulLocal(pose,arm.clavicle,q2)
          // Tuck upper arm & elbow inward during walk, run, and sprint (neutral at idle);
          // outward rotation during walk, inward forearm drive on run/sprint front swing.
          e.set(backDeg*degree*femArm,s*yawDeg*degree*femArm,-s*adductDeg*degree*femArm,'YXZ')
          q2.setFromEuler(e);premulLocal(pose,arm.shoulder,q2)
          // Carrying angle clears hips in idle/walk and subtly angles forearms inward on run/sprint front swing.
          e.set(-elbowBendDeg*degree*femArm,0,s*carryDeg*degree*femArm,'YXZ')
          q2.setFromEuler(e);mulLocal(pose,arm.elbow,q2)
          if(walkSoft>.05){
            e.set(3.5*degree*femArm*moveArm*walkSoft,0,s*5.5*degree*femArm*walkSoft,'YXZ')
            q2.setFromEuler(e);mulLocal(pose,arm.wrist,q2)
          }
        }
      }
    }

    // Clamp torso/limb limits BEFORE solving neck/head so chest clamping never shifts the solved gaze.
    applyJointLimits(pose,limits)

    // Universal horizon gaze & roll stabilizer: runs across ALL stances and actions (including
    // katana slashes, jumps, vaults, and clambers). Always keeps the head level (zero roll) and
    // facing forward, pitching forward-to-down naturally depending on the active action or slope.
    if(!aiming){
      forwardKinematics(pose,world)
      q.fromArray(world.rotations,4*head)
      e.setFromQuaternion(q,'YXZ')
      const actionPitch=MathUtils.clamp(e.x,0,28*degree)
      const slopePitch=MathUtils.clamp(-grade*.45,-.22,.22)
      const crouchHeadPitch=13*degree*crouchW
      const locoPitch=MathUtils.clamp(slopePitch+cur.headPitchDeg*degree+crouchHeadPitch,-.5,.58)
      const gazePitch=MathUtils.lerp(actionPitch,locoPitch,postImpactWeight)
      const yawGaze=active?lookYaw:0
      e.set(gazePitch,yawGaze,0,'YXZ')
      qGoal.setFromEuler(e)
      alignWorld(pose,neck,qGoal,crouchW>.1?.68:.52)
      applyJointLimits(pose,neckLimits)
      alignWorld(pose,head,qGoal,.96)
      applyJointLimits(pose,headLimits)
    }
  }

  function reset(){
    stanceW=carriageW=guardCoilW=crouchW=bankRoll=lookYaw=lagSpeed=momentum=athleticLean=0
    femLoad=femLoadVel=femStride=femStrideVel=femMoveW=femIdleW=femPelvisRoll=femPelvisYaw=0
    smoothPitch=heldPitch=pitchTarget=pitchRiseVel=0
    smoothPelvisDrop=heldPelvisDrop=dropTarget=dropRiseVel=lastSampleDrop=0
    pendingPitchHit=0
    for(const leg of legs)leg.dx=leg.dz=leg.yaw=leg.w=leg.step=leg.stepDist=leg.femDx=leg.femSweep=leg.femSweepVel=0
    Object.assign(cur,profiles[activeKey])
  }

  function resetPreset(key:PostureKey){
    Object.assign(profiles[key],defaultPostures[key])
    recoverySpeed=defaultRecoverySpeed
  }

  return {
    applyLower,applyUpper,onImpact,reset,resetPreset,profiles,
    get current(){return cur},
    get speedScale(){return cur.speedScale},
    get recoverySpeed(){return recoverySpeed},
    set recoverySpeed(v:number){recoverySpeed=MathUtils.clamp(v,.30,1.60)},
    get femininity(){return femininity},
    set femininity(v:number){femininity=MathUtils.clamp(v,0,1)},
    get feminineMove(){return femMoveW},
  }
}
