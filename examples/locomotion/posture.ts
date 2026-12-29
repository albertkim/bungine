import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {createPose,forwardKinematics,type Pose,type Skeleton} from '@bungine/renderer/animation'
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
  /** Extra right-shoulder-back chest twist relative to hips (degrees). */
  shoulderTwistDeg:number
  /** Head gaze tilt: positive looks slightly down/focused, negative chin up (degrees). */
  headPitchDeg:number
  /** How much of the upper-body stance rotation carries into running/sprinting (0..1). */
  runStanceHold:number
  /** Weapon weight speed multiplier. */
  speedScale:number
}

export const defaultPostures:Record<PostureKey,PostureProfile>={
  unarmed:{
    hipBladeDeg:0,footStagger:0,stanceWidth:0,hipDrop:0,
    torsoLeanDeg:0,shoulderTwistDeg:0,headPitchDeg:0,runStanceHold:0,speedScale:1
  },
  carbine:{
    hipBladeDeg:24,footStagger:.22,stanceWidth:.04,hipDrop:.03,
    torsoLeanDeg:4,shoulderTwistDeg:10,headPitchDeg:2,runStanceHold:.35,speedScale:.96
  },
  katana:{
    hipBladeDeg:46,footStagger:.42,stanceWidth:.12,hipDrop:.11,
    torsoLeanDeg:10,shoulderTwistDeg:22,headPitchDeg:4,runStanceHold:.80,speedScale:1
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
      rot:new Quaternion(),target:new Vector3(),pole:new Vector3(),orient:new Quaternion()}
  })
  const q=new Quaternion(),q2=new Quaternion(),e=new Euler(),v=new Vector3(),hipPos=new Vector3()
  let activeKey:PostureKey='unarmed'
  let stanceW=0,carriageW=0,bankRoll=0,lookYaw=0
  const cur:PostureProfile={...profiles.unarmed}

  function blendProfile(target:PostureProfile,seconds:number){
    const k=seconds?1-Math.exp(-10*seconds):1
    cur.hipBladeDeg+=(target.hipBladeDeg-cur.hipBladeDeg)*k
    cur.footStagger+=(target.footStagger-cur.footStagger)*k
    cur.stanceWidth+=(target.stanceWidth-cur.stanceWidth)*k
    cur.hipDrop+=(target.hipDrop-cur.hipDrop)*k
    cur.torsoLeanDeg+=(target.torsoLeanDeg-cur.torsoLeanDeg)*k
    cur.shoulderTwistDeg+=(target.shoulderTwistDeg-cur.shoulderTwistDeg)*k
    cur.headPitchDeg+=(target.headPitchDeg-cur.headPitchDeg)*k
    cur.runStanceHold+=(target.runStanceHold-cur.runStanceHold)*k
    cur.speedScale+=(target.speedScale-cur.speedScale)*k
  }

  function mulLocal(pose:Pose,bone:number,rot:Quaternion){
    q.fromArray(pose.rotations,4*bone).multiply(rot).toArray(pose.rotations,4*bone)
  }
  function premulLocal(pose:Pose,bone:number,rot:Quaternion){
    q.fromArray(pose.rotations,4*bone).premultiply(rot).toArray(pose.rotations,4*bone)
  }

  /** Step 1 (before combat): apply stance pelvis blade, hip drop and staggered leg IK. */
  function applyLower(pose:Pose,seconds:number,weapon:PostureKey,speed:number,crouch:boolean,active:boolean,aiming:boolean){
    activeKey=weapon
    blendProfile(profiles[weapon],seconds)
    const k=seconds?1-Math.exp(-15*seconds):1
    // Full aggressive stance while idle/slow; smoothly releases as full running strides kick in.
    const wantStance=active&&!crouch?1-MathUtils.smoothstep(speed,.25,1.8):active&&crouch?(1-MathUtils.smoothstep(speed,.25,1.4))*.5:0
    stanceW+=(wantStance-stanceW)*k
    const wantCarriage=active?1:0
    carriageW+=(wantCarriage-carriageW)*k
    if(stanceW<.002)return

    const bladeRad=-cur.hipBladeDeg*degree*stanceW
    const stagger=cur.footStagger*stanceW
    const extraWidth=cur.stanceWidth*stanceW
    const drop=cur.hipDrop*stanceW*(crouch?.2:1)
    if(Math.abs(bladeRad)<.002&&Math.abs(stagger)<.002&&Math.abs(extraWidth)<.002&&Math.abs(drop)<.002)return

    // Snapshot base ankle positions before shifting the pelvis so feet stay grounded.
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

    // Recompute hip world positions and solve both legs to the staggered/widened stance.
    forwardKinematics(pose,world)
    const effectiveBlade=aiming?0:bladeRad
    for(const leg of legs){
      hipPos.fromArray(world.translations,3*leg.hip)
      const lead=leg.sign>0
      // Left foot leads (+Z), right foot plants back (-Z) and opens outward.
      const dz=lead?stagger*.48:-stagger*.58
      const dx=leg.sign*(extraWidth*.5)
      leg.target.copy(leg.base)
      leg.target.x+=dx
      leg.target.z+=dz
      // Clamp ankle target safely within anatomical leg reach.
      v.copy(leg.target).sub(hipPos)
      const maxR=leg.length-.012
      if(v.length()>maxR)leg.target.copy(hipPos).addScaledVector(v.normalize(),maxR)

      const footYaw=lead?effectiveBlade*.22:effectiveBlade*.82
      e.setFromQuaternion(leg.rot,'YXZ')
      e.y=MathUtils.lerp(e.y,footYaw,stanceW)
      leg.orient.setFromEuler(e)
      leg.pole.set(Math.sin(e.y),0,Math.cos(e.y)).multiplyScalar(.5).add(hipPos)
      solve(pose,leg.chain,leg.target.toArray(),{
        pole:leg.pole.toArray(),orientation:leg.orient.toArray(),limits:true
      })
    }
  }

  /** Step 2 (after combat): apply torso lean, anticipatory turn look & bank, shoulder twist and head gaze. */
  function applyUpper(pose:Pose,weapon:PostureKey,speed:number,active:boolean,aiming:boolean,seconds=0,turnRate=0,_forwardAccel=0,turnError=0){
    const kDyn=seconds?1-Math.exp(-9*seconds):1
    // Deadzone bank & look so straight-line running keeps 100% untouched SOMA spine carriage.
    const activeTurn=Math.abs(turnRate)>.35?turnRate-Math.sign(turnRate)*.35:0
    const wantBank=active&&!aiming&&speed>.8?MathUtils.clamp(-speed*activeTurn*.016,-.11,.11):0
    const wantLook=active&&!aiming&&speed>.25&&Math.abs(turnError)>.14?MathUtils.clamp(turnError*.35,-.42,.42):0
    bankRoll+=(wantBank-bankRoll)*kDyn
    lookYaw+=(wantLook-lookYaw)*kDyn
    if(!active||carriageW<.002)return
    const leanRad=cur.torsoLeanDeg*degree*carriageW
    const headRad=cur.headPitchDeg*degree*carriageW
    const hold=MathUtils.clamp(cur.runStanceHold,0,1)
    // Preserve configurable portion of the bladed shoulder/torso stance during run & sprint.
    const moveTwist=MathUtils.lerp(hold,1,stanceW)
    const allowTwist=!(weapon==='carbine'&&aiming)
    const extraRunBlade=(1-stanceW)*hold*.45*cur.hipBladeDeg
    const twistRad=allowTwist?-(cur.shoulderTwistDeg*moveTwist+extraRunBlade)*degree*carriageW:0
    const hipBlade=aiming?0:-cur.hipBladeDeg*degree*stanceW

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
    // Counter-rotate neck and head back toward +Z + anticipatory turn look into the new heading.
    const headTurn=-(hipBlade+twistRad)+lookYaw*.70
    if(!aiming&&Math.abs(headTurn)>.001){
      q2.setFromAxisAngle(up,headTurn*.45);mulLocal(pose,neck,q2)
      q2.setFromAxisAngle(up,headTurn*.55);mulLocal(pose,head,q2)
    }
    if(!aiming&&Math.abs(bankRoll)>.001){
      q2.setFromAxisAngle(rollAxis,-bankRoll*.5);mulLocal(pose,neck,q2)
    }
    if(!aiming&&Math.abs(headRad)>.001){
      q2.setFromAxisAngle(pitchAxis,headRad*.4);mulLocal(pose,neck,q2)
      q2.setFromAxisAngle(pitchAxis,headRad*.6);mulLocal(pose,head,q2)
    }
    applyJointLimits(pose,limits)
  }

  function reset(){
    stanceW=carriageW=bankRoll=lookYaw=0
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
