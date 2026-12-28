import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {pivotContact} from '@bungine/renderer/animation/ik'
import {forwardKinematics,blend,createAnimator,copyPose,createPose,type Pose} from '@bungine/renderer/animation'
import {relativeTransform,type InteractionTransform} from '@bungine/renderer/animation/interactions'
import {Quaternion,Vector3,MathUtils} from 'three'
import {createFeet} from './feet.ts'
import {createSearch} from './search.ts'
import {dt,loadTicks,jumpVelocity,pushPhase,hurdle,stairs,type Motor,type MotorInput} from './motor.ts'
import {fingers,rig} from './rig.ts'
import {type ObserveReach,anticipate,bank,hold,lean,placeFoot,plantHand,reach,settleGaze} from './posture.ts'
import type {Stride} from './library.ts'

const {smoothstep}=MathUtils
const axis=new Vector3(1,0,0),yAxis=new Vector3(0,1,0),zAxis=new Vector3(0,0,1)
const pitch=(angle:number)=>new Quaternion().setFromAxisAngle(axis,angle)
const signs=[1,-1] as const

function transform({x,y,z,yaw}:{x:number,y:number,z:number,yaw:number}):InteractionTransform{
  return {position:[x,y,z],rotation:[0,Math.sin(yaw/2),0,Math.cos(yaw/2)]}
}

// Stage poses are borrowed. Read them synchronously before the next operation mutates them.
type ObserveStage=(name:string,pose:Pose)=>void

function airborne(p:Pose,m:Motor,takeoffHeight:number,side:1|-1,stage?:ObserveStage){
  if(m.vault!==null){
    const t=m.vault,push=pushPhase(m)
    const load=push>0?Math.min(1,t/push):1
    const dip=Math.sin(Math.PI*load)**2*smoothstep(push,0,.13)
    const bank=smoothstep(t,.46*push,.37)*(1-smoothstep(t,.48,.88))
    const fold=smoothstep(t,0,.31)*(1-smoothstep(t,.64,.99))
    const close=1-smoothstep(Math.abs(m.vaultStart-hurdle.z),.52,1)
    p.translations[0]+=.13*side*bank
    // Flex over the last step, extend into flight, yield slightly to the palm.
    const flight=Math.max(0,(t-push)/(1-push))
    const start=MathUtils.lerp(takeoffHeight,.96,smoothstep(load,0,1))
    const arc=.96+1.39*flight*(1-flight)
    const support=Math.exp(-((t-.366)**2)/.004)*(1-.8*smoothstep(m.vaultSpeed,3.2,5.5))
    p.translations[1]=start-.111*dip+arc-.96-.026*support-m.y
    // A late takeoff needs immediate clearance for the forward shin.
    const late=close*smoothstep(m.vaultSpeed,3,5)
    p.translations[2]-=.27*(close*fold+late*(1-fold)*Math.min(1,t*7)*(1-smoothstep(t,.24,.38)))
    const roll=(angle:number)=>new Quaternion().setFromAxisAngle(zAxis,side*angle)
    function aim(name:string,target:Quaternion,w:number){
      const i=rig.index(name)*4
      new Quaternion().fromArray(p.rotations,i).slerp(target,w).toArray(p.rotations,i)
    }
    // Roll the pelvis toward the supporting hand. Keep the eyes on the exit.
    aim('Hips',roll(1.21).multiply(pitch(.28)),bank)
    for(const joint of ['Spine1','Spine2','Chest'])aim(joint,pitch(.115),fold)
    for(const joint of ['Neck1','Neck2','Head'])aim(joint,pitch(-.15).multiply(roll(-.25)),bank)
    lean(p,.38*dip)
    const lead=side===1?'Left':'Right',trail=side===1?'Right':'Left'
    const through=smoothstep(t,.29,.68),kick=smoothstep(t,.16,.4)
    if(late)for(const leg of [lead,trail]){
      const i=4*rig.index(leg+'Leg')
      const thigh=new Quaternion().fromArray(p.rotations,i)
      if(thigh.x<0)thigh.premultiply(pitch(.12*late*(1-smoothstep(t,0,.16)))).toArray(p.rotations,i)
    }
    const drop=smoothstep(t,.48,.68)*(1-smoothstep(t,.68,.94))
    aim(lead+'Leg',pitch(-.43-1.30*kick+.38*through+.27*drop),fold)
    aim(lead+'Shin',pitch(1.59+.23*kick-.86*through+.40*drop),fold)
    aim(lead+'Foot',pitch(.32),fold)
    aim(trail+'Leg',pitch(-.55-.34*kick-.53*through+.27*drop),fold)
    aim(trail+'Shin',pitch(2.12-.89*through-.48*drop),smoothstep(t,.08,.35)*(1-smoothstep(t,.6,.94)))
    aim(trail+'Foot',pitch(.32),fold)
    const yaw=(angle:number)=>new Quaternion().setFromAxisAngle(yAxis,side*angle)
    aim(lead+'Arm',roll(-1.04).multiply(yaw(.14-.58*through)),fold)
    aim(lead+'ForeArm',yaw(-.62-.29*through),fold)
    // Lift the support arm before the palm turns away from the bar.
    aim(trail+'Arm',roll(.47).multiply(yaw(-.48)),fold)
    aim(trail+'ForeArm',yaw(.94),fold)
    aim(trail+'Hand',new Quaternion(),fold)
    const recovery=.26*smoothstep(t,.71,1)
    lean(p,recovery)
    // Let the chest lead the landing without rotating the feet backwards.
    new Quaternion().fromArray(p.rotations,0).multiply(pitch(-.42*recovery)).toArray(p.rotations,0)
    fingers(p,.21,fold,trail)
    stage?.('procedural',p)
    return
  }
  // Vertical velocity drives extension and recovery independently of horizontal travel.
  const rising=smoothstep(m.vy,1.5,6),falling=smoothstep(-m.vy,1.5,6)
  const fold=1-rising-falling
  const flight=smoothstep(m.vy,-5.7,-2.8)
  lean(p,(.29+.37*fold)*flight)
  stage?.('procedural',p)
  for(const side of signs){
    placeFoot(p,side,[.155*side,.11+.55*fold+.08*rising,.09+side*.05-.32*rising],
      pitch(.16+.79*fold+.64*rising),flight,[.15*side,.55,1.2])
    reach(p,side,[.23*side,1.05+.74*rising-.11*falling,.6-.12*rising],1)
  }
}

export function createPlayback(library:Stride[],table:Uint8Array){
  const prior=createPose(rig),rotation=new Quaternion(),desired=new Quaternion()
  function limitMotion(m:Motor){
    // Limit IK corrections during changes of support and large target direction changes.
    const planted=m.grounded&&(!vaultRecovery||impact<.65)
    for(let j=0;j<(planted?22:30);j++){
      // The motor climbs a riser in one tick. Its local-space change is
      // cancelled by IK on the planted leg, so preserve that correction.
      if(j>=22&&stairs(m.x,m.z)&&search.current.curves[j<26?0:1]>.52)continue
      const k=4*j
      rotation.fromArray(prior.rotations,k)
      desired.fromArray(pose.rotations,k)
      rotation.rotateTowards(desired,dt*(j>=10&&j<22?19:16)).toArray(pose.rotations,k)
    }
    const slew=m.vault!==null?.09:.065
    if(!planted&&!stairs(m.x,m.z))for(let i=0;i<3;i++)pose.translations[i]=MathUtils.clamp(pose.translations[i],prior.translations[i]-slew,prior.translations[i]+slew)
  }
  const jumps=['Standing jump','Walking jump','Running jump','Sprint jump'].map((name,i)=>
    [name,i?name+' R':name].map(id=>library.find(s=>s.clip.name===id)!.clip))
  let jump=jumps[0][0],jumpFrame=0
  const player=createAnimator(rig),take=createPose(rig)
  const search=createSearch(library,table),feet=createFeet(),pose=createPose(rig)
  const source=createPose(rig)
  let side:1|-1=1,plantX=0,plantZ=0
  let takeoffHeight=0,carryX=0,carryY=0,corrected=0
  let gaze=0,shuffle=0,crouch=0,crouchTime=0,impact=0,action='',bankAngle=0
  let vaultRecovery=false,jumpPhase=0,lift=0,grip=0
  function reset(){
    corrected=0
    vaultRecovery=false
    carryX=carryY=gaze=bankAngle=0
    search.reset()
    feet.reset()
    copyPose(search.current,pose)
    shuffle=crouch=crouchTime=impact=lift=grip=0
    action=''
    fingers(pose,.12)
    settleGaze(pose)
    applyJointLimits(pose)
    copyPose(pose,prior)
  }
  reset()
  function crate(m:Motor){
    const yaw=m.yaw,dx=Math.sin(yaw),dz=Math.cos(yaw)
    if(!m.handling&&!m.carrying)return {x:m.crateX,y:m.crateY,z:m.crateZ,yaw:m.crateYaw}
    const angle=m.yaw-m.crateYaw
    const turn=Math.atan2(Math.sin(angle),Math.cos(angle))
    // The load follows a fraction of the braced torso movement. Both
    // hands and the drawn case use this identical transform.
    const sway=carryX*lift
    return {x:MathUtils.lerp(m.crateX,m.x+dx*.465,lift)+dz*sway,
      z:MathUtils.lerp(m.crateZ,m.z+dz*.465,lift)-dx*sway,
      y:MathUtils.lerp(m.crateY,m.y+.76-.34*crouch+carryY,lift),
      yaw:m.crateYaw+turn*grip}
  }
  function step(m:Motor,input:MotorInput,index:boolean,observe?:ObserveReach,stage?:ObserveStage){
    const touchdown=m.runningJump>=0&&m.landingSpeed>0
    const walkLanding=touchdown&&m.jumpSpeed>1&&m.jumpSpeed<2.4
    if(walkLanding){
      // Use the actual contact frame, even if the floor interrupted flight early.
      // Preserve the last airborne pose for the motion velocity estimate.
      copyPose(take,pose)
      player.sample(jump,25/30,take,{loop:false})
      if(Math.hypot(m.vx,m.vz)>.65)feet.land(take,m)
    }
    if(touchdown)search.seed(take,walkLanding?pose:undefined)
    const landed=vaultRecovery&&m.landingSpeed>0
    const resume=landed&&m.vaultSpeed<=.65
    if(resume)search.seed(pose)
    if(m.vaultTick===1&&m.vault!==null){
      forwardKinematics(pose,source)
      const t=source.translations
      const left=3*rig.index('LeftFoot'),right=3*rig.index('RightFoot')
      const across=(m.x-hurdle.x)*Math.sign(hurdle.z-m.vaultStart)
      // Lead with the lower, advancing foot unless the hand would miss the end of the bar.
      side=Math.abs(across)>.8?(across>0?1:-1):t[left+1]-.45*t[left+2]<t[right+1]-.45*t[right+2]?-1:1
      const i=side===1?right:left
      plantX=t[i]
      plantZ=MathUtils.clamp(t[i+2],-.07,.26)
      takeoffHeight=pose.translations[1]
    }
    search.advance(m,input,index,touchdown||resume,walkLanding,side)
    stage?.('clip',search.sampleIncoming())
    copyPose(search.current,pose)
    stage?.('blend',pose)
    if(landed&&m.vaultSpeed>.65)feet.land(pose,m)
    const speed=Math.hypot(m.vx,m.vz)
    const turning=m.grounded&&m.runningJump<0&&!m.handling&&!m.windup&&!input.strafe&&!m.shuffle
    const transfer=m.shuffle?MathUtils.clamp((m.ax*Math.cos(m.yaw)-m.az*Math.sin(m.yaw))*.004,-.12,.12):0
    const target=turning?MathUtils.clamp(speed*m.yawRate*.024,-.25,.25)*smoothstep(speed,.4,1.8):transfer
    bankAngle+=(target-bankAngle)*(1-Math.exp(-dt/.085))
    crouchTime=MathUtils.clamp(crouchTime+(m.crouched&&!m.handling?dt:-dt)/.32,0,1)
    crouch=smoothstep(crouchTime,0,1)
    const t=m.handling>0?1-m.handling:m.handling<0?-m.handling:Number(m.carrying)
    grip=smoothstep(t,.06,.42)
    lift=smoothstep(t,.48,.96)
    const movingLoad=m.carrying&&!m.handling?smoothstep(speed,0,1.3):0
    carryX+=.18*(movingLoad*pose.translations[0]*.48-carryX)
    carryY+=.18*(movingLoad*(pose.translations[1]-.96)*.45-carryY)
    const squat=smoothstep(t,0,.43)*(1-smoothstep(t,.46,.97))
    if(m.vault!==null)vaultRecovery=true
    if(!impact&&m.grounded&&!m.landingSpeed)vaultRecovery=false
    if(m.landingSpeed)impact=1
    else impact=Math.max(0,impact-dt/.36)
    if(m.runningJump>=0)impact=0
    const compression=impact**3*(1-impact)**2*28.94*(vaultRecovery?.46:1)
    const lateral=m.vx*Math.cos(m.yaw)-m.vz*Math.sin(m.yaw)
    const across=input.x*Math.cos(input.yaw)-input.z*Math.sin(input.yaw)
    const sideStep=m.grounded&&!m.handling&&(m.shuffle||input.strafe&&(Math.abs(lateral)>.45||Math.abs(across)>.9))
    shuffle=MathUtils.clamp(shuffle+(sideStep?.11:-.11),0,1)
    const bend=.058*shuffle+.37*crouch+.438*squat+.265*compression
    fingers(pose,.12+.46*smoothstep(speed,.5,4))
    action=''
    let jumpWeight=0
    if(m.runningJump>=0){
      if(m.windup===loadTicks){
        const pace=m.jumpSpeed<=1?0:m.jumpSpeed<2.4?1:m.jumpSpeed<4.35?2:3
        const side=pose.curves[1]>pose.curves[0]?1:0
        jump=jumps[pace][side]
      }
      const launch=jumpVelocity(m.jumpSpeed)
      const land=m.jumpSpeed<=1?29:25
      const recovery=m.grounded&&!m.windup
      const fraction=MathUtils.clamp((launch-m.vy)/(2*launch),0,1)
      jumpFrame=m.windup?8*((loadTicks-m.windup)/(loadTicks-1)):recovery?
        land+m.runningJump*dt*30:8+(land-8)*fraction
      jumpPhase=Math.min(1,jumpFrame/(30*jump.duration))
      player.sample(jump,jumpFrame/30,take,{loop:false})
      jumpWeight=m.jumpSpeed<=1?
        smoothstep(jumpFrame,0,4)*(1-smoothstep(jumpFrame,31,37)):
        smoothstep(jumpFrame,0,6)*(1-smoothstep(jumpFrame,land,land+8))
      fingers(take,.18+.24*smoothstep(m.jumpSpeed,1,5))
    }
    if(!m.grounded){
      if(m.runningJump<0)airborne(pose,m,takeoffHeight,side,stage)
      else stage?.('procedural',pose)
      feet.reset()
      action=m.vault!==null?'Vault':'Jump'
    }else{
      feet.sample(pose)
      pose.translations[1]-=bend
      pose.translations[2]-=bend*.35
      // Shift weight onto the loaded stance before the case clears the ground.
      if(m.handling>0)pose.translations[2]+=.038*squat
      bank(pose,bankAngle*(1-.55*crouch)*(1-.7*grip))
      const drive=smoothstep(speed,.2,1.6)*(1-.65*grip)*(1-crouch)*(1-shuffle)
      // Let the chest lead into a turn without rotating the contact targets.
      const lead=turning?MathUtils.clamp(m.yawRate*.085,-.42,.42):0
      gaze+=(lead-gaze)*(1-Math.exp(-dt/.105))
      anticipate(pose,gaze*(1-grip),.19*smoothstep(t,0,.32)*(1-lift)+.035*crouch)
      lean(pose,(.063+.082*drive+.045*smoothstep(speed,3.2,5.5))*(1-squat)*(1-crouch)*(1-impact)+.01*shuffle+(vaultRecovery?.27*impact:0)+.83*crouch+1.16*squat+.86*compression)
      // The passing foot needs room beneath the compressed pelvis.
      const swingLift=vaultRecovery?side*smoothstep(speed,.75,2)*smoothstep(1-impact,0,.4)*smoothstep(impact,0,.35):0
      stage?.('procedural',pose)
      feet.fit(pose,m,search.current.curves,Math.min(1,bend*6+grip),smoothstep(shuffle,0,1),crouch,swingLift)
      for(const side of signs){
        // Keep the source arm swing during low movement and lateral steps.
        const arm=crouch+.52*shuffle*(1-crouch)
        if(arm>.001&&!m.handling){
          const beat=side*(pose.curves[0]-pose.curves[1])
          reach(pose,side,[side*(.265+.045*shuffle),1.04-.31*crouch+.05*beat,.27+.11*crouch+.09*beat],arm)
        }
        if(impact>.01&&!vaultRecovery)reach(pose,side,[.24*side,.93,.53],Math.min(1,impact*1.6))
      }
      if(grip)hold(pose,relativeTransform(transform(m),transform(crate(m))),grip,observe)
      if(m.handling)action=m.handling>0?'Lift':'Set down'
      else if(m.windup)action='Takeoff'
      else if(impact>.25)action='Land'
      else if(m.crouched)action='Crouch'
      else if(m.carrying)action='Carry'
    }
    stage?.('ik',pose)
    // Blend over the complete grounded pose, including lateral foot placement.
    // The controls can change during flight without snapping at touchdown.
    if(m.runningJump>=0){
      blend(pose,take,jumpWeight,pose)
      stage?.('jump',pose)
      action=jump.name
    }
    if(m.vault===null)settleGaze(pose)
    if(m.vault!==null||impact||!m.grounded&&m.runningJump<0||m.handling)limitMotion(m)
    if(vaultRecovery&&m.grounded&&impact>0){
      const k=4*rig.index(side===1?'RightFoot':'LeftFoot')
      rotation.fromArray(prior.rotations,k).rotateTowards(desired.fromArray(pose.rotations,k),16*dt).toArray(pose.rotations,k)
    }
    stage?.('smoothing',pose)
    if(m.vault!==null){
      const push=pushPhase(m)
      if(push>0&&m.vault<push+.14){
        // Lift the free heel as the other shoe takes weight, before banking sideways.
        feet.clearSwing(pose,side,.09*smoothstep(m.vault,0,.16)-m.y,smoothstep(m.vault,0,.07))
        const foot=side===1?'Right':'Left',sign=side===1?-1:1
        const lock=smoothstep(m.vault,0,.065)*(1-smoothstep(m.vault,push-.015,push+.14))
        const lift=smoothstep(m.vault,push*.53,push+.035)
        const target=pivotContact(pose,foot+'Foot',foot+'ToeBase',
          [plantX,.081-m.y+.032*smoothstep(m.vault,push-.015,push+.065),plantZ-Math.abs(m.z-m.vaultStart)],[0,0,0,1],[1,0,0],.78*lift*lock,{restWeight:lock})
        placeFoot(pose,sign,target.position,new Quaternion().fromArray(target.rotation),lock,[.17*sign,.5,1])
      }
    }
    if(m.grounded||m.vault!==null)feet.clearFloor(pose,m)
    stage?.('clearance',pose)
    if(m.vault!==null){
      const bar=(hurdle.z-m.z)*Math.sign(hurdle.z-m.vaultStart)
      const weight=smoothstep(m.vault,0,.33)*(1-smoothstep(m.vault,.51,.72))
      plantHand(pose,bar,hurdle.height-m.y,weight,side,smoothstep(m.vault,.43,.63),observe)
      // Ease the elbow and wrist only after the palm lifts.
      const hand=side===1?'Right':'Left'
      if(m.vault>.43){
        const elbow=4*rig.index(hand+'ForeArm')
        if(bar<=0)rotation.fromArray(prior.rotations,elbow).rotateTowards(desired.fromArray(pose.rotations,elbow),21*dt).toArray(pose.rotations,elbow)
        const wrist=4*rig.index(hand+'Hand')
        rotation.fromArray(prior.rotations,wrist).rotateTowards(desired.fromArray(pose.rotations,wrist),19*dt).toArray(pose.rotations,wrist)
      }
    }
    stage?.('contacts',pose)
    corrected=applyJointLimits(pose)
    stage?.('limits',pose)
    if(corrected&&(m.grounded||m.vault!==null))feet.clearFloor(pose,m)
    stage?.('floor',pose)
    copyPose(pose,prior)
  }
  return {reset,pose,planted:feet.planted,path:search.path,step,crate,stats:()=>({...search.stats(),Clamped:corrected}),
    status(){
      const status=search.status()
      if(action===jump.name)return {clip:action,phase:jumpPhase,frame:Math.round(jumpFrame)}
      if(action)status.clip=action+' / '+status.clip
      return status
    }}
}
