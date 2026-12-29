import {MathUtils,Quaternion,Vector3} from 'three'
import {boneMask,layer,lookAt,type Vec3,copyPose,createInertializer,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {createInteraction} from '@bungine/renderer/animation/interactions'
import {foregrip,grip,inHand,onTable,palm,reach,type Weapon} from '../locomotion/props.ts'
import {pedestal} from '../locomotion/course.ts'
import type {Library,Take} from './library.ts'
import type {MoveInput} from './controller.ts'

const dt=1/60,degree=Math.PI/180,up=new Vector3(0,1,0)
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)

export function createCombat(pose:Pose,{required}:Library){
  const {skeleton}=pose
  const adjustment=new Quaternion()
  const limits={soft:false,scratch:new Float32Array(12)}
  let x=0,y=0,z=0,yaw=0
  const ready=required('combatReady')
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
  let weapon:Weapon|'unarmed'='unarmed',lastWeapon:Weapon='katana'
  let pickup:{id:Weapon,tick:number}|undefined
  let aiming=false,aimingLastTick=false,aimYaw=0,aimPitch=0
  let recoil=Infinity,upperWeight=0,shoulder=0,offset=0
  let upperTake:Take|undefined,draw=0,pendingShot=false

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
      recoil=Infinity
      return
    }
    aimingLastTick=aiming
    aiming=!!input.aim
    aimYaw=input.facingYaw??(aiming&&aimingLastTick?aimYaw:yaw)
    aimPitch=clamp(input.pitch??0,35*degree)
    recoil++
    if(aiming&&!aimingLastTick&&!input.equip&&!pickup)equip('carbine')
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

  function compose(seconds:number,active:boolean,px:number,py:number,pz:number,heading:number){
    x=px;y=py;z=pz;yaw=heading
    const reaching=pickup&&pickup.tick<=18
    const next=!active?undefined:reaching?required('tablePickup'):
      weapon==='carbine'?carbine:
      weapon==='katana'?required(aiming||nearTable()?'katanaGuard':'katanaCarry'):aiming?ready:undefined
    // Record the full body on either side of a cut, so a dash can
    // return straight to a moving guard without restarting the legs.
    if(!next){
      if(upperTake&&active){
        upperBlend.transition(pose,.14)
        upperWeight=1
      }
      upperTake=undefined
      upperBlend.update(pose,seconds,upper)
      upperWeight=active?Math.max(0,upperWeight-seconds/.14):0
      if(upperWeight)layer(pose,upper,{weight:upperWeight,mask:upperBodyMask,space:'model',curves:false},pose)
      shoulder=offset=draw=0
      pendingShot=false
      return
    }
    next.bound.sample(pickup&&reaching?pickup.tick*dt:0,over)
    if(next!==upperTake){
      const duration=reaching?.105:pickup?.235:.16
      draw=next===carbine?duration:0
      upperBlend.transition(over,duration)
      upperTake=next
    }
    upperBlend.update(over,seconds,upper)
    upperWeight=Math.min(1,upperWeight+seconds*12)
    // Ease out of a sideways guard without snapping the stock to the hips.
    offset=aiming&&!pickup?clamp(wrap(aimYaw-yaw),48*degree):offset*Math.exp(-seconds*19)
    adjustment.setFromAxisAngle(up,offset).toArray(upper.rotations,0)
    layer(pose,upper,{weight:upperWeight,mask:upperBodyMask,space:'model',curves:false},pose)

    // Keep a single reference for both signed pitch and the recoil
    // delta. Pitch is positive looking up, whereas local +X looks down.
    const armed=weapon==='carbine'&&!reaching
    shoulder+=clamp(Number(armed&&aiming)-shoulder,seconds*7)
    if(armed){
      // Hold an early trigger through the draw. The secondary hand has
      // to reach the foregrip before either recoil or the flash can start.
      draw=Math.max(0,draw-seconds)
      if(!draw&&pendingShot){
        pendingShot=false
        recoil=0
      }
      const pitch=MathUtils.lerp(-23*degree,aimPitch,shoulder)
      const weight=Math.abs(pitch)/(35*degree)*upperWeight
      layer(pose,pitch>0?upAim:downAim,{additiveFrom:neutral,weight,mask:upperBodyMask},pose)
      if(recoil<=14){
        required('carbineRecoil').bound.sample(recoil*dt,over)
        layer(pose,over,{additiveFrom:neutral,mask:upperBodyMask},pose)
      }
    }
    distributeTwist()
    if(aiming&&!pickup){
      const gaze:Vec3=[Math.sin(offset)*20,1.57+Math.tan(aimPitch)*20,Math.cos(offset)*20]
      lookAt(pose,'neck',gaze,{weight:.43*upperWeight,scratch})
      lookAt(pose,'head',gaze,{weight:upperWeight,scratch})
    }

    // Reach in model space, then derive the secondary socket from
    // the actual primary hand. The terrain pass moves both hands together.
    if(pickup&&pickup.tick>=6&&pickup.tick<26){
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
    applyJointLimits(pose,limits)
    if(armed){
      const prop=inHand(forwardKinematics(pose,scratch),'carbine')
      leftHand.solve(pose,prop,foregrip,{limits:true,weight:pickup?(pickup.tick-18)/15:upperWeight})
    }
  }

  function reset(heading:number){
    aiming=aimingLastTick=false
    weapon='unarmed';lastWeapon='katana';pickup=upperTake=undefined
    pendingShot=false
    draw=aimPitch=upperWeight=shoulder=offset=0;aimYaw=heading;recoil=Infinity
    upperBlend.reset()
  }
  return {
    reset,command,compose,
    get busy(){return !!pickup},
    get weapon(){return weapon},get aiming(){return aiming},get aimYaw(){return aimYaw},get pitch(){return aimPitch},
    get flash(){return weapon==='carbine'&&recoil<4?1-recoil/4:0},
    get action(){return pickup?'tablePickup':draw?'carbineDraw':recoil<14?'carbineRecoil':undefined}
  }
}
