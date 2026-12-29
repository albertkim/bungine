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
  const spine=skeleton.index('spine'),chest=skeleton.index('chest')
  const neck=skeleton.index('neck'),head=skeleton.index('head')
  const legs=(['left','right'] as const).map((side,i)=>{
    const hip=skeleton.index(side+'Hip'),knee=skeleton.index(side+'Knee'),ankle=skeleton.index(side+'Ankle')
    const length=new Vector3().fromArray(skeleton.rest.translations,3*knee).length()+
      new Vector3().fromArray(skeleton.rest.translations,3*ankle).length()
    return {sign:i===0?1:-1,chain:[hip,knee,ankle] as const,hip,ankle,length,base:new Vector3(),
      rot:new Quaternion(),target:new Vector3(),pole:new Vector3(),orient:new Quaternion(),
      dx:0,dz:0,yaw:0,w:0,step:0,
      fromDx:0,fromDz:0,fromYaw:0,fromW:0,
      toDx:0,toDz:0,toYaw:0,toW:0,stepDist:0}
  })
  const q=new Quaternion(),q2=new Quaternion(),e=new Euler(),v=new Vector3(),hipPos=new Vector3(),headPos=new Vector3()
  let activeKey:PostureKey='unarmed'
  let stanceW=0,carriageW=0,bankRoll=0,lookYaw=0,lagSpeed=0,momentum=0,athleticLean=0
  const cur:PostureProfile={...profiles.unarmed}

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

  /** Step 1 (before combat): apply stance pelvis blade, hip drop and staggered leg IK.
   * Each foot tracks its own committed (dx, dz, yaw) offset and ONLY updates it while
   * naturally swinging in mid-air (so the last braking step lands straight into stance)
   * or during a clean lift-and-step adjustment when already stationary. */
  function applyLower(pose:Pose,seconds:number,weapon:PostureKey,speed:number,crouch:boolean,active:boolean,aiming:boolean,goalSpeed=speed){
    activeKey=weapon
    const tgt=profiles[weapon]
    blendProfile(tgt,seconds)
    const k=seconds?1-Math.exp(-12*seconds):1
    const kAir=seconds?1-Math.exp(-22*seconds):1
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
    const anyOffset=legs.some(l=>l.step>0||Math.abs(l.dx)>.002||Math.abs(l.dz)>.002||Math.abs(l.yaw)>.002)
    if(stanceW<.002&&!anyOffset)return

    const bladeRad=-cur.hipBladeDeg*degree*stanceW
    const drop=cur.hipDrop*stanceW*(crouch?.2:1)

    // Snapshot base ankle positions before shifting the pelvis so planted feet stay locked in place.
    forwardKinematics(pose,world)
    for(const leg of legs){
      leg.base.fromArray(world.translations,3*leg.ankle)
      leg.rot.fromArray(world.rotations,4*leg.ankle)
    }

    // Apply pelvis drop and right-side-back hip blade rotation.
    if(drop)pose.translations[3*pelvis+1]=Math.max(.45,pose.translations[3*pelvis+1]-drop)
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
      // Clamp ankle target safely within anatomical leg reach.
      v.copy(leg.target).sub(hipPos)
      const maxR=leg.length-.012
      if(v.length()>maxR)leg.target.copy(hipPos).addScaledVector(v.normalize(),maxR)

      e.setFromQuaternion(leg.rot,'YXZ')
      e.y=MathUtils.lerp(e.y,leg.yaw,leg.w)
      if(stepArc>.01)e.x+=stepArc*.18
      leg.orient.setFromEuler(e)
      leg.pole.set(Math.sin(e.y),0,Math.cos(e.y)).multiplyScalar(.5).add(hipPos)
      solve(pose,leg.chain,leg.target.toArray(),{
        pole:leg.pole.toArray(),orientation:leg.orient.toArray(),limits:true
      })
    }
  }

  /** Step 2 (after combat): apply speed-driven athletic carriage, delayed momentum lean,
   * anticipatory turn look & bank, shoulder twist, and world-horizon gaze stabilization. */
  function applyUpper(
    pose:Pose,weapon:PostureKey,speed:number,active:boolean,aiming:boolean,
    seconds=0,turnRate=0,goalSpeed=speed,turnError=0,crouch=false,grade=0
  ){
    const kDyn=seconds?1-Math.exp(-8*seconds):1
    const kLag=seconds?1-Math.exp(-3.0*seconds):1
    const kMom=seconds?1-Math.exp(-6.5*seconds):1
    const kLean=seconds?1-Math.exp(-5.0*seconds):1
    lagSpeed+=(speed-lagSpeed)*kLag

    // Smooth upper-body momentum signal: positive on starts/accel (lean forward into drive),
    // negative on braking/decel (rock upright), and strictly 0 at steady cruise speed.
    const rawMom=active&&!aiming&&!crouch
      ?MathUtils.clamp((goalSpeed-lagSpeed)*.42+(speed-lagSpeed)*.58,-2.4,2.4):0
    momentum+=(rawMom-momentum)*kMom

    // Deadzone bank & look so straight-line running keeps clean symmetric spine carriage.
    const activeTurn=Math.abs(turnRate)>.35?turnRate-Math.sign(turnRate)*.35:0
    const wantBank=active&&!aiming&&speed>.8?MathUtils.clamp(-speed*activeTurn*.016,-.11,.11):0
    const wantLook=active&&!aiming&&speed>.25&&Math.abs(turnError)>.14?MathUtils.clamp(turnError*.35,-.42,.42):0
    bankRoll+=(wantBank-bankRoll)*kDyn
    lookYaw+=(wantLook-lookYaw)*kDyn
    if(!active||carriageW<.002)return

    // Measure current authored world chest pitch so we only add the deficit needed to reach
    // the athletic running carriage (never double-leaning clips that already lean forward).
    forwardKinematics(pose,world)
    q.fromArray(world.rotations,4*chest)
    e.setFromQuaternion(q,'YXZ')
    const authoredChestPitch=e.x
    const runFrac=MathUtils.smoothstep(speed,1.6,3.6)
    const sprintFrac=MathUtils.smoothstep(speed,4.2,6.6)
    const desiredChestPitch=(MathUtils.lerp(7,cur.runLeanDeg,runFrac)+sprintFrac*5)*degree
    const wantAthletic=!crouch&&!aiming&&runFrac>.01
      ?Math.max(0,desiredChestPitch-authoredChestPitch)*runFrac*.85:0
    athleticLean+=(wantAthletic-athleticLean)*kLean

    const posRoom=MathUtils.clamp((34*degree-authoredChestPitch)/(14*degree),0,1)
    const momentumPitch=momentum*(momentum>0?4.6*posRoom:3.0)*degree*cur.inertiaScale
    const leanRad=(cur.torsoLeanDeg*degree+athleticLean+momentumPitch)*carriageW
    const hold=MathUtils.clamp(cur.runStanceHold,0,1)
    // Preserve configurable portion of the bladed shoulder/torso stance during run & sprint.
    const moveTwist=MathUtils.lerp(hold,1,stanceW)
    const allowTwist=!(weapon==='carbine'&&aiming)
    const extraRunBlade=(1-stanceW)*hold*.45*cur.hipBladeDeg
    const twistRad=allowTwist?-(cur.shoulderTwistDeg*moveTwist+extraRunBlade)*degree*carriageW:0

    if(Math.abs(leanRad)>.001){
      q2.setFromAxisAngle(pitchAxis,leanRad*.45);mulLocal(pose,spine,q2)
      q2.setFromAxisAngle(pitchAxis,leanRad*.55);mulLocal(pose,chest,q2)
    }
    if(Math.abs(bankRoll)>.001){
      q2.setFromAxisAngle(rollAxis,bankRoll*.45);mulLocal(pose,spine,q2)
      q2.setFromAxisAngle(rollAxis,bankRoll*.55);mulLocal(pose,chest,q2)
    }
    const upperYaw=twistRad+(aiming?0:lookYaw*.30)
    if(Math.abs(upperYaw)>.001){
      q2.setFromAxisAngle(up,upperYaw*.42);mulLocal(pose,spine,q2)
      q2.setFromAxisAngle(up,upperYaw*.58);mulLocal(pose,chest,q2)
    }
    if(!aiming&&Math.abs(bankRoll)>.001){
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
      const gaze:Vec3=[
        headPos.x+Math.sin(lookYaw)*horiz,
        headPos.y-Math.sin(gazePitch)*dist,
        headPos.z+Math.cos(lookYaw)*horiz,
      ]
      lookAt(pose,'neck',gaze,{weight:.34*carriageW,scratch:world})
      lookAt(pose,'head',gaze,{weight:.80*carriageW,scratch:world})
    }
    applyJointLimits(pose,limits)
  }

  function reset(){
    stanceW=carriageW=bankRoll=lookYaw=lagSpeed=momentum=athleticLean=0
    for(const leg of legs)leg.dx=leg.dz=leg.yaw=leg.w=leg.step=leg.stepDist=0
    Object.assign(cur,profiles[activeKey])
  }

  function resetPreset(key:PostureKey){
    Object.assign(profiles[key],defaultPostures[key])
  }

  return {
    applyLower,applyUpper,reset,resetPreset,profiles,
    get current(){return cur},
    get speedScale(){return cur.speedScale},
  }
}
