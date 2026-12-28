import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {blend,createAnimator,copyPose,createPose,type Pose} from '@bungine/renderer/animation'
import {relativeTransform,type InteractionTransform} from '@bungine/renderer/animation/interactions'
import {Quaternion,Vector3,MathUtils} from 'three'
import {createFeet} from './feet.ts'
import {createSearch} from './search.ts'
import {dt,loadTicks,jumpVelocity,hurdle,stairs,type Motor,type MotorInput} from './motor.ts'
import {fingers,rig} from './rig.ts'
import {anticipate,bank,hold,lean,placeFoot,plantHands,reach,settleGaze} from './posture.ts'
import type {Stride} from './library.ts'

const {smoothstep}=MathUtils
const axis=new Vector3(1,0,0)
const pitch=(angle:number)=>new Quaternion().setFromAxisAngle(axis,angle)
const signs=[1,-1] as const

function transform({x,y,z,yaw}:{x:number,y:number,z:number,yaw:number}):InteractionTransform{
  return {position:[x,y,z],rotation:[0,Math.sin(yaw/2),0,Math.cos(yaw/2)]}
}

function airborne(p:Pose,m:Motor){
  if(m.vault!==null){
    const t=m.vault,fold=Math.sin(Math.PI*t)
    // Leave room for the knees when vaulting from immediately beside the bar.
    const close=1-smoothstep(Math.abs(m.vaultStart-hurdle.z),.52,.86)
    p.translations[2]-=.27*close*fold
    fingers(p,.3*(1-smoothstep(t,0,.14))+.25*smoothstep(t,.58,.9),smoothstep(t,0,.085)*(1-smoothstep(t,.45,.72)))
    p.translations[1]+=(.579-p.translations[1])*fold+.185*Math.exp(-62*(t-.455)**2)
    lean(p,1.65*fold*(1+.29*(1-smoothstep(t,.13,.4)))*(1-.58*smoothstep(t,.4,.74))+.15*smoothstep(t,.8,1))
    for(const side of signs){
      // Push away from the rail before the feet come through under the chest.
      const through=smoothstep(t,.20,.54)*(1-smoothstep(t,.75,.98))
      const swing=Math.sin((t-.53)*Math.PI)
      const lift=.08+.29*fold+.075*smoothstep(t,.24,.44)*(1-smoothstep(t,.68,.86))
      const tuck=-.27*close*fold-.07-.27*fold+.1*swing+side*.022-.115*Math.exp(-90*(t-.36)**2)+.52*through
      // Start the tuck in the runner's sagittal plane. Otherwise the gait's
      // thigh twist can rotate the knee sideways as IK folds the leg.
      const k=4*rig.index(side===1?'LeftFoot':'RightFoot')
      const support=smoothstep(fold,.72,.98)
      const thigh=new Quaternion().fromArray(p.rotations,0).invert().multiply(pitch(-1.95))
      new Quaternion().fromArray(p.rotations,k-8).slerp(thigh,support).toArray(p.rotations,k-8)
      new Quaternion().fromArray(p.rotations,k-4).slerp(pitch(2.2),support).toArray(p.rotations,k-4)
      placeFoot(p,side,[(.19-.07*through)*side,lift,tuck],pitch(1.05*fold-.84*through),smoothstep(fold,0,.87),[.15*side,.78+.45*through,1.2])
      // The shoes are free in flight. Let them follow the shin as the knees spread.
      const ankle=new Quaternion().fromArray(p.rotations,k)
      ankle.slerp(new Quaternion(),.49*fold**4).toArray(p.rotations,k)
    }
    return
  }
  // Vertical velocity drives extension and recovery independently of horizontal travel.
  const rising=smoothstep(m.vy,1.5,6),falling=smoothstep(-m.vy,1.5,6)
  const fold=1-rising-falling
  const flight=smoothstep(m.vy,-5.7,-2.8)
  lean(p,(.29+.37*fold)*flight)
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
    if(!planted&&!stairs(m.x,m.z))for(let i=0;i<3;i++)pose.translations[i]=MathUtils.clamp(pose.translations[i],prior.translations[i]-.065,prior.translations[i]+.065)
  }
  const jumps=['Standing jump','Walking jump','Running jump','Sprint jump'].map((name,i)=>
    [name,i?name+' R':name].map(id=>library.find(s=>s.clip.name===id)!.clip))
  let jump=jumps[0][0],jumpFrame=0
  const player=createAnimator(rig),take=createPose(rig)
  const search=createSearch(library,table),feet=createFeet(),pose=createPose(rig)
  let carryX=0,carryY=0,corrected=0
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
  function step(m:Motor,input:MotorInput,index:boolean){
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
    search.advance(m,input,index,touchdown,walkLanding)
    copyPose(search.current,pose)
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
      if(m.runningJump<0)airborne(pose,m)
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
      lean(pose,(.063+.082*drive+.045*smoothstep(speed,3.2,5.5))*(1-squat)*(1-crouch)*(1-impact)+.01*shuffle+(vaultRecovery?.16*impact:0)+.83*crouch+1.16*squat+.86*compression)
      feet.fit(pose,m,search.current.curves,Math.min(1,bend*6+grip),smoothstep(shuffle,0,1),crouch)
      for(const side of signs){
        // Keep the source arm swing during low movement and lateral steps.
        const arm=crouch+.52*shuffle*(1-crouch)
        if(arm>.001&&!m.handling){
          const beat=side*(pose.curves[0]-pose.curves[1])
          reach(pose,side,[side*(.265+.045*shuffle),1.04-.31*crouch+.05*beat,.27+.11*crouch+.09*beat],arm)
        }
        if(impact>.01)reach(pose,side,[.24*side,.93,.53],vaultRecovery?.35*compression:Math.min(1,impact*1.6))
      }
      if(grip)hold(pose,relativeTransform(transform(m),transform(crate(m))),grip)
      if(m.handling)action=m.handling>0?'Lift':'Set down'
      else if(m.windup)action='Takeoff'
      else if(impact>.25)action='Land'
      else if(m.crouched)action='Crouch'
      else if(m.carrying)action='Carry'
    }
    // Blend over the complete grounded pose, including lateral foot placement.
    // The controls can change during flight without snapping at touchdown.
    if(m.runningJump>=0){
      blend(pose,take,jumpWeight,pose)
      action=jump.name
    }
    settleGaze(pose)
    if(m.vault!==null||impact||!m.grounded&&m.runningJump<0||m.handling)limitMotion(m)
    if(m.grounded||m.vault!==null)feet.clearFloor(pose,m)
    // Keep the rail constraint out of the next tick’s source velocity.
    if(m.vault!==null)copyPose(pose,prior)
    if(m.vault!==null){
      const bar=(hurdle.z-m.z)*Math.sign(hurdle.z-m.vaultStart)
      // A longer approach lets the shoulders lead the reach. Keep the
      // shorter plant window when starting directly against the rail.
      const approach=smoothstep(Math.abs(m.vaultStart-hurdle.z),.55,1.15)
      const weight=smoothstep(m.vault,0,.14+.08*approach)*(1-smoothstep(m.vault,.35,.57))
      plantHands(pose,bar,hurdle.height-m.y,weight)
    }
    corrected=applyJointLimits(pose)
    if(corrected&&(m.grounded||m.vault!==null))feet.clearFloor(pose,m)
    if(m.vault===null)copyPose(pose,prior)
  }
  return {reset,pose,path:search.path,step,crate,stats:()=>({...search.stats(),Clamped:corrected}),
    status(){
      const status=search.status()
      if(action===jump.name)return {clip:action,phase:jumpPhase,frame:Math.round(jumpFrame)}
      if(action)status.clip=action+' / '+status.clip
      return status
    }}
}
