import {CubicInterpolant,Euler,MathUtils,Quaternion,Vector3,WrapAroundEnding} from 'three'
import {boneMask,layer,lookAt,type Vec3,copyPose,createInertializer,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {createInteraction} from '@bungine/renderer/animation/interactions'
import {foregrip,grip,inHand,onTable,palm,reach,type Weapon} from '../locomotion/props.ts'
import {pedestal} from '../locomotion/course.ts'
import type {Library,Take} from './library.ts'
import type {MoveInput} from './controller.ts'

const dt=1/60,degree=Math.PI/180,up=new Vector3(0,1,0),pitchAxis=new Vector3(1,0,0)
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)
export const slashRecovery=.22

export function createCombat(pose:Pose,{required,idleTake}:Library){
  const {skeleton}=pose
  const adjustment=new Quaternion()
  const limits={soft:false,scratch:new Float32Array(12)}
  let x=0,y=0,z=0,yaw=0
  const ready=required('combatReady')
  const katana=required('katanaCarry'),guard=required('katanaGuard'),slash=required('katanaSlash')
  const raisedMask=boneMask(skeleton,{rightClavicle:.82,rightWrist:1})
  const carryMask=boneMask(skeleton,{rightClavicle:.45,rightShoulder:.82,rightElbow:.78,rightWrist:.98})
  const sword=katana.bound.sample(0),raised=guard.bound.sample(0)
  // Turn the arm about its own axis after mixing in the stride. Keep the
  // elbow soft and the edge angled down and away from the passing foot.
  const armIndex=4*skeleton.index('rightShoulder')
  const turnOut=new Quaternion().setFromAxisAngle(up,-96*degree)
  adjustment.setFromEuler(new Euler(-6*degree,0,0)).toArray(sword.rotations,4*skeleton.index('rightElbow'))
  adjustment.setFromEuler(new Euler(27*degree,-76*degree,47*degree,'ZXY')).toArray(sword.rotations,4*skeleton.index('rightWrist'))

  // Additive degrees over the live idle. The ribs open first, the shoulders
  // follow, and the free hand settles last. Keep the gaze downrange.
  const breath=3.2
  function track(bone:string,times:number[],angles:number[]){
    const curve=new CubicInterpolant(new Float32Array([...times,breath]),new Float32Array([...angles,...angles.slice(0,3)]),3)
    curve.settings={endingStart:WrapAroundEnding,endingEnd:WrapAroundEnding}
    return {index:4*skeleton.index(bone),curve}
  }
  const poise=[
    track('spine',[0,.84,1.55,2.75],[7,-5,1, 4,-6,-.5, 4.5,-5,-1, 7.2,-4,.7]),
    track('chest',[0,1.1,1.67,2.8],[2,-4,0, -.6,-6,-1, .2,-6,0, 2.1,-4,.4]),
    track('neck',[0,1.28,2.9],[-6,8,-.5, -3,10,1, -6,8,0]),
    track('rightClavicle',[0,1.25,2.95],[0,0,0, 0,1,-2, 0,-1,.2]),
    track('leftClavicle',[0,1.38,2.7],[0,-2,0, 0,-1,2.5, 0,-3,0]),
    track('leftShoulder',[0,1.4,2.65],[-7,0,0, -10,0,0, -6,0,0]),
    track('leftElbow',[0,1.65,2.93],[-27,0,0, -33,0,0, -27,0,0]),
    track('rightShoulder',[0,1.56,2.96],[-5,0,6, -8,1,11, -4,0,6]),
    track('rightWrist',[0,.35,1.72,2.8],[0,0,0, .5,0,0, -6,0,1, -1,0,0])
  ]
  let idleTime=0,idleWeight=0
  const upperBodyMask=boneMask(skeleton,{spine:1})
  const upperBlend=createInertializer(skeleton,{duration:.16})
  const upper=createPose(skeleton),over=createPose(skeleton),scratch=createPose(skeleton)
  const carbine=required('carbineAimNeutral'),neutral=carbine.bound.sample(0)
  const upAim=required('carbineAimUp').bound.sample(0),downAim=required('carbineAimDown').bound.sample(0)
  const leftHand=createInteraction(skeleton,['leftShoulder','leftElbow','leftWrist'])
  const rightHand=createInteraction(skeleton,['rightShoulder','rightElbow','rightWrist'])
  const armMask=boneMask(skeleton,{rightShoulder:1})
  const spineIndex=4*skeleton.index('spine'),chestIndex=4*skeleton.index('chest')
  const spine=new Quaternion(),chest=new Quaternion(),mid=new Quaternion()
  const pelvis=skeleton.index('pelvis'),head=skeleton.index('head')
  const idle=idleTake.bound.sample(.7,createPose(skeleton),{inPlace:'root'})
  const idleSpine=new Quaternion().fromArray(idle.rotations,4*pelvis)
    .multiply(mid.fromArray(idle.rotations,spineIndex)).invert()
  const ribs=boneMask(skeleton,{chest:1,neck:0,leftShoulder:0,rightShoulder:0})
  const stride=createPose(skeleton)
  const shoulders=['left','right'].map(side=>({
    clavicle:4*skeleton.index(side+'Clavicle'),arm:4*skeleton.index(side+'Shoulder'),
    aimed:new Quaternion(),level:new Quaternion()
  }))
  const carry=new Euler(),cross=new Euler(),delta=new Quaternion(),parent=new Quaternion()
  let weapon:Weapon|'unarmed'='unarmed',lastWeapon:Weapon='katana'
  let pickup:{id:Weapon,tick:number}|undefined
  let aiming=false,aimingLastTick=false,aimYaw=0,aimPitch=0,sprint=false
  let recoil=Infinity,upperWeight=0,shoulder=0,offset=0
  let upperSource:Take|Pose|undefined,draw=0,pendingShot=false

  function equip(id:typeof weapon){
    pendingShot=false
    weapon=id
    if(id!=='unarmed')lastWeapon=id
    recoil=Infinity
  }

  function nearTable(){
    return y<.2&&Math.abs(x-pedestal.x)<pedestal.width/2+.66&&
      Math.abs(z-pedestal.z-pedestal.depth/2)<pedestal.depth/2+.83
  }

  function command(input:MoveInput,active:boolean){
    if(!active){
      pendingShot=false
      aiming=false
      sprint=false
      recoil=Infinity
      return
    }
    sprint=input.gait==='sprint'&&!input.crouch
    aimingLastTick=aiming
    aiming=!!input.aim
    aimYaw=input.facingYaw??(aiming&&aimingLastTick?aimYaw:yaw)
    aimPitch=clamp(input.pitch??0,35*degree)
    recoil++
    if(aiming&&!aimingLastTick&&!input.equip&&!pickup&&weapon==='unarmed')equip('carbine')
    if(input.equip){
      pickup=undefined
      equip(input.equip)
    }
    if(!input.equip&&input.interact&&!pickup){
      if(nearTable()){
        const front=z<=pedestal.z+pedestal.depth/2
        const id=weapon==='katana'?'carbine':weapon==='carbine'?'katana':front?'katana':'carbine'
        pendingShot=false
        pickup={id,tick:0}
        recoil=Infinity
      }else equip(weapon==='unarmed'?lastWeapon:'unarmed')
    }
    if(pickup){
      pickup.tick++
      if(pickup.tick===16)equip(pickup.id)
      if(pickup.tick===33)pickup=undefined
    }else if(input.fire&&weapon==='carbine'&&recoil>=7)pendingShot=true
  }

  // Split the pelvis-to-target twist across two joints, preserving the exact
  // model rotation of the chest. The spine alone has a 30 degree twist stop.
  function distributeTwist(){
    spine.fromArray(pose.rotations,spineIndex)
    chest.fromArray(pose.rotations,chestIndex).premultiply(spine)
    // The spine can take 0.52 rad and the chest 0.61 rad.
    const angle=wrap(2*Math.atan2(spine.y,spine.w))
    mid.setFromAxisAngle(up,-.55*angle).multiply(spine)
    mid.toArray(pose.rotations,spineIndex)
    chest.premultiply(mid.invert()).toArray(pose.rotations,chestIndex)
  }

  function carrySword(seconds:number,resting:boolean,speed:number){
    layer(pose,sword,{mask:carryMask},pose)
    mid.fromArray(pose.rotations,armIndex).multiply(turnOut).toArray(pose.rotations,armIndex)
    // Sweep the sword arm further back during running & sprinting so the blade trails sleekly.
    const runSweep=MathUtils.smoothstep(speed,1.2,4.5)
    if(runSweep>.01){
      adjustment.setFromEuler(cross.set(22*degree*runSweep,-16*degree*runSweep,-10*degree*runSweep,'YXZ'))
      mid.fromArray(pose.rotations,armIndex).multiply(adjustment).toArray(pose.rotations,armIndex)
    }
    idleWeight+=clamp(Number(resting)-idleWeight,seconds*(resting?2.4:4))
    if(!idleWeight){
      idleTime=0
      return
    }
    idleTime=(idleTime+seconds)%breath
    const w=degree*idleWeight
    for(const {index,curve} of poise){
      const [pitch,yaw,roll]=curve.evaluate(idleTime)
      adjustment.setFromEuler(carry.set(pitch*w,yaw*w,roll*w,'YXZ'))
      mid.fromArray(pose.rotations,index).multiply(adjustment).toArray(pose.rotations,index)
    }
  }

  function compose(seconds:number,take:Take,px:number,py:number,pz:number,heading:number,speed:number){
    x=px;y=py;z=pz;yaw=heading
    // Preserve weapon hold (2-hand carbine grip & controlled katana carry) during
    // jumps and falls. Only release the hands for ledge obstacles (vault/clamber).
    const airborne=take.clip.name==='standingJump'||take.clip.name==='runningJump'||
      take.clip.name==='sprintJump'||take.clip.name==='drop'
    const active=!!take.stance||airborne
    const reaching=pickup&&pickup.tick<=18
    const next=!active?undefined:reaching?required('tablePickup'):
      weapon==='carbine'?carbine:aiming?(weapon==='katana'?guard:ready):undefined
    // Compose carry locally before the transition so the free arm and torso
    // continue their stride. Raise just the sword while clearing the table.
    const local=active&&!next&&weapon==='katana'?(nearTable()&&!airborne?raised:sword):undefined
    if(local===sword)carrySword(seconds,take.stance==='standing'&&speed<.35,speed)
    else idleWeight=idleTime=0
    if(!next){
      if(local===raised)layer(pose,raised,{mask:raisedMask},pose)
      const duration=pickup?.235:.14
      if(local!==upperSource&&active){
        // Lower the raised blade over the same arc when leaving the table.
        const lowering=local===sword&&(upperSource===slash||upperSource===raised)
        const drawing=local===sword&&!upperSource
        upperBlend.transition(pose,lowering?slashRecovery:drawing?.09:duration)
        upperWeight=1
      }
      upperSource=take===slash?slash:local
      upperBlend.update(pose,seconds,upper)
      upperWeight=active?Math.max(0,upperWeight-seconds/duration):0
      // The inertializer already fades the outgoing pose over its duration.
      if(local||upperWeight)layer(pose,upper,{weight:local?1:upperWeight,mask:upperBodyMask,space:local?'local':'model'},pose)
      if(pickup)liftFromTable(pickup)
      shoulder=offset=draw=0
      pendingShot=false
      return
    }
    // Pelvis heave already moves the whole chain. Measure spine rotation
    // above ground (including hip twist), then take local rib and shoulder
    // deltas so none of the parents' motion is added twice.
    const armed=weapon==='carbine'&&!reaching
    const lower=sprint?MathUtils.smoothstep(speed,3.2,4.5):0
    shoulder+=clamp(Number(armed&&aiming)*(1-lower)-shoulder,seconds*7)
    const sprintCarry=armed?MathUtils.smoothstep(speed,3.0,4.8)*(1-shoulder):0
    const motion=MathUtils.lerp(MathUtils.lerp(.85,1,sprintCarry),.55,shoulder)
    let lean=0
    if(armed||next===guard){
      spine.fromArray(pose.rotations,4*pelvis).multiply(mid.fromArray(pose.rotations,spineIndex))
      const depth=idle.translations[3*pelvis+1]-pose.translations[3*pelvis+1]
      const low=MathUtils.smoothstep(depth,.09,.25)
      if(armed){
        copyPose(pose,stride)
        carry.setFromQuaternion(spine.multiply(idleSpine),'YXZ')
        lean=(low*30+sprintCarry*11)*degree
        carry.x=lean+motion*(carry.x-lean)
        carry.y*=motion
        carry.z*=motion
      }else{
        carry.setFromQuaternion(spine,'YXZ')
        carry.set(clamp((carry.x-4*degree)*(.18+.72*low),.39),0,clamp(.18*carry.z,.055))
      }
    }
    next.bound.sample(pickup&&reaching?pickup.tick*dt:0,over)
    if(next!==upperSource){
      const duration=reaching?.105:pickup?.235:.16
      draw=next===carbine?duration:0
      upperBlend.transition(over,duration)
      upperSource=next
    }
    upperBlend.update(over,seconds,upper)
    upperWeight=Math.min(1,upperWeight+seconds*12)
    // Ease out of a sideways guard without snapping the stock to the hips.
    offset=aiming&&!pickup?clamp(wrap(aimYaw-yaw),45*degree):offset*Math.exp(-seconds*19)
    adjustment.setFromAxisAngle(up,offset).toArray(upper.rotations,0)
    layer(pose,upper,{weight:upperWeight,mask:upperBodyMask,space:'model',curves:false},pose)

    // Keep a single reference for both signed pitch and the recoil
    // delta. Pitch is positive looking up, whereas local +X looks down.
    if(armed){
      // Hold an early trigger through the draw. The secondary hand has
      // to reach the foregrip before either recoil or the flash can start.
      draw=Math.max(0,draw-seconds)
      if(!draw&&pendingShot){
        pendingShot=false
        recoil=0
      }
      const pitch=MathUtils.lerp((-23-7*sprintCarry)*degree,aimPitch,shoulder)
      const weight=Math.abs(pitch)/(35*degree)*upperWeight
      layer(pose,pitch>0?upAim:downAim,{additiveFrom:neutral,weight,mask:upperBodyMask},pose)
      if(sprintCarry>.01){
        // Angle the carbine across the chest during sprint so it rides with the stride.
        const rArm=4*skeleton.index('rightShoulder')
        adjustment.setFromEuler(cross.set(6*degree*sprintCarry,24*degree*sprintCarry,-8*degree*sprintCarry,'YXZ'))
        mid.fromArray(pose.rotations,rArm).multiply(adjustment).toArray(pose.rotations,rArm)
      }
      if(recoil<=14){
        required('carbineRecoil').bound.sample(recoil*dt,over)
        layer(pose,over,{additiveFrom:neutral,mask:upperBodyMask},pose)
      }
    }
    distributeTwist()
    if(armed||next===guard){
      if(armed){
        // Keep the sustained crouch angle out of the moving sight offset.
        spine.fromArray(pose.rotations,spineIndex)
        chest.fromArray(pose.rotations,chestIndex)
        delta.setFromAxisAngle(pitchAxis,lean*upperWeight)
        for(const {clavicle,aimed,level} of shoulders){
          parent.copy(chest).multiply(mid.fromArray(pose.rotations,clavicle))
          aimed.copy(spine).multiply(parent)
          level.copy(spine).multiply(delta).multiply(parent)
        }
        layer(pose,stride,{additiveFrom:idle,weight:motion*upperWeight,mask:ribs},pose)
      }
      delta.identity().slerp(adjustment.setFromEuler(carry),upperWeight)
      spine.fromArray(pose.rotations,spineIndex).multiply(delta).toArray(pose.rotations,spineIndex)
      if(armed&&shoulder){
        applyJointLimits(pose,limits)
        const walking=MathUtils.smoothstep(speed,.04,.8)
        const brace=.5+.25*(1-MathUtils.smoothstep(recoil,3,14))
        const allowance=(.35+3.45*walking)*degree
        spine.fromArray(pose.rotations,spineIndex).multiply(chest.fromArray(pose.rotations,chestIndex))
        for(const {clavicle,arm,aimed,level} of shoulders){
          parent.copy(spine).multiply(mid.fromArray(pose.rotations,clavicle))
          // Follow half the live shoulder turn, bracing through the shot.
          // Limit large cuts and idle sway independently of the recoil clip.
          const follow=Math.min((1-brace)*walking,allowance/Math.max(.0001,level.angleTo(parent)))
          delta.copy(parent).multiply(level.invert())
          adjustment.identity().slerp(delta,follow).multiply(aimed).premultiply(parent.invert())
          delta.identity().slerp(adjustment,shoulder)
          mid.fromArray(pose.rotations,arm).premultiply(delta).toArray(pose.rotations,arm)
        }
      }
    }
    if(aiming&&!pickup){
      const eye=forwardKinematics(pose,scratch).translations[3*head+1]+.078
      const gaze:Vec3=[Math.sin(offset)*20,eye+Math.tan(aimPitch)*20,Math.cos(offset)*20]
      lookAt(pose,'neck',gaze,{weight:.43*upperWeight,scratch})
      lookAt(pose,'head',gaze,{weight:upperWeight,scratch})
    }

    if(pickup)liftFromTable(pickup)
    applyJointLimits(pose,limits)
    if(armed){
      const prop=inHand(forwardKinematics(pose,scratch),'carbine')
      const weight=pickup?(pickup.tick-18)/15:upperWeight
      const {residual}=leftHand.solve(pose,prop,foregrip,{limits:true,weight})
      if(weight===1&&residual>.0001){
        // When a cross-body reach exhausts the elbow's carrying angle,
        // keep its bend plane and let the shoulder supply the missing roll.
        forwardKinematics(pose,scratch)
        const joint=(name:string)=>new Vector3().fromArray(scratch.translations,3*skeleton.index(name))
        const pole=joint('leftElbow').sub(joint('leftShoulder'))
        const rotation=new Quaternion(...prop.rotation)
        const point=new Vector3(...foregrip.position).applyQuaternion(rotation).add(new Vector3(...prop.position))
        reach(pose,'left',point,rotation.multiply(adjustment.fromArray(foregrip.rotation)),foregrip.palm!,pole)
        applyJointLimits(pose,limits)
      }
    }
  }

  // Retarget the live counter-swing after the knees have settled on the
  // surface. Leave the elbow plane and the wrist orientation intact.
  function clearKnees(){
    if(weapon!=='unarmed'||aiming||pickup)return
    const depth=idle.translations[3*pelvis+1]-pose.translations[3*pelvis+1]
    const low=MathUtils.smoothstep(depth,.09,.24)
    if(!low)return
    forwardKinematics(pose,scratch)
    const joint=(name:string)=>new Vector3().fromArray(scratch.translations,3*skeleton.index(name))
    const height=Math.max(joint('leftKnee').y,joint('rightKnee').y)
    const center=.5*(joint('leftWrist').z+joint('rightWrist').z)
    const drift=center-joint('pelvis').z-.18
    for(const side of ['left','right'] as const){
      const hand=joint(side+'Wrist'),knee=joint(side+'Knee')
      hand.z+=low*(.15*(hand.z-center)-.6*drift)
      const near=1-MathUtils.smoothstep(Math.hypot(hand.x-knee.x,hand.z-knee.z),.11,.19)
      hand.y+=low*Math.max(0,height+.04-hand.y,knee.y+.15*near-hand.y)
      const pole=joint(side+'Elbow').sub(joint(side+'Shoulder'))
      const wrist=mid.fromArray(scratch.rotations,4*skeleton.index(side+'Wrist'))
      reach(pose,side,hand,wrist,[0,0,0],pole)
    }
    applyJointLimits(pose,limits)
  }

  function liftFromTable(pickup:{id:Weapon,tick:number}){
    if(pickup.tick>=6&&pickup.tick<26){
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
  }

  function reset(heading:number){
    aiming=aimingLastTick=false
    weapon='unarmed';lastWeapon='katana';pickup=upperSource=undefined
    pendingShot=false
    draw=aimPitch=upperWeight=shoulder=offset=0;aimYaw=heading;recoil=Infinity
    upperBlend.reset()
  }
  return {
    reset,command,compose,clearKnees,
    get busy(){return !!pickup},
    get weapon(){return weapon},get aiming(){return aiming},get aimYaw(){return aimYaw},get pitch(){return aimPitch},
    get flash(){return weapon==='carbine'&&recoil<4?1-recoil/4:0},
    get action(){return pickup?'tablePickup':draw?'carbineDraw':recoil<14?'carbineRecoil':undefined}
  }
}
