import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {boneMask,layer,lookAt,type Vec3,copyPose,createInertializer,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {createInteraction} from '@bungine/renderer/animation/interactions'
import {foregrip,grip,gripReach,inHand,palm,pommel,reach,type Weapon} from './props.ts'
import type {Library,Take} from './library.ts'
import type {MoveInput} from './controller.ts'

export type PickupTable={
  near(x:number,y:number,z:number):boolean
  choose(weapon:Weapon|'unarmed',x:number,y:number,z:number):Weapon
  prop(id:Weapon):{position:Vec3,rotation:number[],front:boolean}
}

const dt=1/60,degree=Math.PI/180,up=new Vector3(0,1,0),pitchAxis=new Vector3(1,0,0)
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)
const slashBlend=.22

export function createCombat(pose:Pose,{required,idleTake}:Library,pickupTable?:PickupTable){
  const {skeleton}=pose
  const adjustment=new Quaternion()
  const limits={soft:false,scratch:new Float32Array(12)}
  let x=0,y=0,z=0,yaw=0
  const ready=required('combatReady')
  const katana=required('katanaCarry'),guard=required('katanaGuard')
  const slash=required('katanaSlash'),slash2=required('katanaSlash2')
  const tablePickup=required('tablePickup'),recoilClip=required('carbineRecoil')
  const pickupEquipTick=tablePickup.events.equip??16
  const pickupReachEnd=tablePickup.events.reachEnd??18
  const pickupEndTick=tablePickup.events.end??33
  const recoilEndTick=recoilClip.events.end??14
  const raisedMask=boneMask(skeleton,{rightClavicle:.82,rightWrist:1})
  const carryMask=boneMask(skeleton,{rightClavicle:.32,rightShoulder:.85,rightElbow:.88,rightWrist:.84})
  const sword=katana.bound.sample(0),raised=guard.bound.sample(0)
  const armIndex=4*skeleton.index('rightShoulder')
  const elbowIndex=4*skeleton.index('rightElbow')
  const wristIndex=4*skeleton.index('rightWrist')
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
  const neck=skeleton.index('neck'),pelvis=skeleton.index('pelvis'),head=skeleton.index('head')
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
  let recoil=Infinity,upperWeight=0,guardBlend=0,shoulder=0,offset=0
  let upperSource:Take|Pose|undefined,draw=0,pendingShot=false
  let lastPelY=0,lastChestY=0,wristPitchLag=0,wristYawLag=0,carryInit=false,breathTime=0

  function equip(id:typeof weapon){
    pendingShot=false
    weapon=id
    if(id!=='unarmed')lastWeapon=id
    recoil=Infinity
  }

  function nearTable(){
    return !!pickupTable&&pickupTable.near(x,y,z)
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
      if(pickupTable&&pickupTable.near(x,y,z)){
        const id=pickupTable.choose(weapon,x,y,z)
        pendingShot=false
        pickup={id,tick:0}
        recoil=Infinity
      }else equip(weapon==='unarmed'?lastWeapon:'unarmed')
    }
    if(pickup){
      pickup.tick++
      if(pickup.tick===pickupEquipTick)equip(pickup.id)
      if(pickup.tick===pickupEndTick)pickup=undefined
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

  function carrySword(seconds:number,speed:number,crouch:boolean,clearLeg=false){
    // Sample live pelvis vertical velocity and chest yaw rate before layering the carry pose
    // so the wrist reacts physically to real MotionBricks stride impacts and torso swing.
    const pelY=pose.translations[3*pelvis+1]
    spine.fromArray(pose.rotations,4*pelvis).multiply(mid.fromArray(pose.rotations,spineIndex))
      .multiply(chest.fromArray(pose.rotations,chestIndex))
    const chestY=wrap(2*Math.atan2(chest.y,chest.w))
    if(seconds>1e-4&&carryInit){
      const vy=clamp((pelY-lastPelY)/seconds,1.6)
      const wy=clamp(wrap(chestY-lastChestY)/seconds,4.5)
      const move=MathUtils.clamp(speed/1.2,.2,1)
      const alpha=1-Math.exp(-seconds*16)
      wristPitchLag+=(clamp(-vy*4.2*move,4.5)*degree-wristPitchLag)*alpha
      wristYawLag+=(clamp(-wy*1.6*move,4.5)*degree-wristYawLag)*alpha
    }else if(!carryInit){
      wristPitchLag=wristYawLag=0
      carryInit=true
    }
    lastPelY=pelY
    lastChestY=chestY
    layer(pose,sword,{mask:carryMask},pose)
    // Sekiro locomotion carry progression:
    // - Idle & Walk: relaxed poised forward-right low blade (~20 deg down) at right flank.
    // - Run (2..4.4 m/s): tucked low beside right hip, blade leading cleanly forward-low (~12 deg down).
    // - Sprint (>4.4 m/s): cohesive low-hip shallow trailing blade (~12 deg down).
    // - Crouch: low horizontal-forward predator carry beside right knee.
    if(crouch){
      adjustment.setFromEuler(cross.set(-14*degree,8*degree,-12*degree,'YXZ'))
      mid.fromArray(pose.rotations,armIndex).multiply(adjustment).toArray(pose.rotations,armIndex)
      adjustment.setFromEuler(cross.set(-22*degree,0,0,'YXZ'))
      mid.fromArray(pose.rotations,elbowIndex).multiply(adjustment).toArray(pose.rotations,elbowIndex)
      adjustment.setFromEuler(cross.set(-16*degree+wristPitchLag,-4*degree+wristYawLag,4*degree,'YXZ'))
      mid.fromArray(pose.rotations,wristIndex).multiply(adjustment).toArray(pose.rotations,wristIndex)
      return
    }
    // During a left-hand vault, hold ONE calm tucked right-arm carry independent of warped
    // vault speed spikes so the blade never jitters when vault velocity crosses run/sprint thresholds.
    if(clearLeg){
      wristPitchLag*=.85;wristYawLag*=.85
      adjustment.setFromEuler(cross.set(10*degree,-22*degree,-18*degree,'YXZ'))
      mid.fromArray(pose.rotations,armIndex).multiply(adjustment).toArray(pose.rotations,armIndex)
      adjustment.setFromEuler(cross.set(-6*degree,0,0,'YXZ'))
      mid.fromArray(pose.rotations,elbowIndex).multiply(adjustment).toArray(pose.rotations,elbowIndex)
      adjustment.setFromEuler(cross.set(18*degree,-28*degree,10*degree,'YXZ'))
      mid.fromArray(pose.rotations,wristIndex).multiply(adjustment).toArray(pose.rotations,wristIndex)
      return
    }
    const runHold=MathUtils.smoothstep(speed,1.4,3.4)*(1-MathUtils.smoothstep(speed,4.0,5.5))
    const sprintSweep=MathUtils.smoothstep(speed,4.0,5.5)
    if(runHold>.01){
      // Sekiro run: relaxed open right shoulder low beside the right hip with a soft
      // ~40-deg elbow so the blade glides cleanly forward-low (~12-18 deg down).
      adjustment.setFromEuler(cross.set(-2*runHold*degree,-8*runHold*degree,-10*runHold*degree,'YXZ'))
      mid.fromArray(pose.rotations,armIndex).multiply(adjustment).toArray(pose.rotations,armIndex)
      adjustment.setFromEuler(cross.set(-8*runHold*degree,0,0,'YXZ'))
      mid.fromArray(pose.rotations,elbowIndex).multiply(adjustment).toArray(pose.rotations,elbowIndex)
      adjustment.setFromEuler(cross.set(-4*runHold*degree,-8*runHold*degree,4*runHold*degree,'YXZ'))
      mid.fromArray(pose.rotations,wristIndex).multiply(adjustment).toArray(pose.rotations,wristIndex)
    }
    if(sprintSweep>.01){
      // Sekiro sprint: cohesive extension of the run carry — hand stays low beside the right hip
      // with a natural soft elbow, rotating the blade smoothly outward-back at a shallow ~14 deg
      // downward pitch (matching run) instead of flaring high or pitching steeply downward.
      const s=sprintSweep
      adjustment.setFromEuler(cross.set(4*s*degree,-30*s*degree,6*s*degree,'YXZ'))
      mid.fromArray(pose.rotations,armIndex).multiply(adjustment).toArray(pose.rotations,armIndex)
      adjustment.setFromEuler(cross.set(-4*s*degree,0,0,'YXZ'))
      mid.fromArray(pose.rotations,elbowIndex).multiply(adjustment).toArray(pose.rotations,elbowIndex)
      adjustment.setFromEuler(cross.set(10*s*degree,-60*s*degree,-10*s*degree,'YXZ'))
      mid.fromArray(pose.rotations,wristIndex).multiply(adjustment).toArray(pose.rotations,wristIndex)
    }
    // Apply physical blade-inertia wrist follow-through across walk, run, and sprint.
    adjustment.setFromEuler(cross.set(wristPitchLag,wristYawLag,-wristYawLag*.35,'YXZ'))
    mid.fromArray(pose.rotations,wristIndex).multiply(adjustment).toArray(pose.rotations,wristIndex)
  }

  function compose(seconds:number,take:Take,px:number,py:number,pz:number,heading:number,speed:number){
    x=px;y=py;z=pz;yaw=heading
    // Preserve weapon hold during jumps/falls, and keep right-hand weapons carried cleanly
    // during left-hand vaults where the left palm anchors on the barrier.
    const kind=take.events.actionKind
    const airborne=kind==='jump'||kind==='drop'
    const leftVault=kind==='vault'&&take.events.handSide==='left'
    const active=!!take.stance||airborne||leftVault
    const reaching=pickup&&pickup.tick<=pickupReachEnd
    // During a left-hand vault, never layer two-handed carbine across the spine and left vaulting arm:
    // carry carbine cleanly in the right hand only (just like katana) so vault bones & weapon stay smooth.
    const next=!active?undefined:reaching?tablePickup:
      weapon==='carbine'&&!leftVault?carbine:aiming&&!leftVault?(weapon==='katana'?guard:ready):undefined
    const carbineVault=leftVault&&weapon==='carbine'
    // Compose carry locally before the transition so the free arm and torso
    // continue their stride. Raise just the sword while clearing the table.
    const local=active&&!next?(weapon==='katana'?(nearTable()&&!airborne&&!leftVault?raised:sword):carbineVault?neutral:undefined):undefined
    if(local===sword)carrySword(seconds,speed,take.stance==='crouch',leftVault)
    else if(carbineVault){
      carryInit=false
      layer(pose,neutral,{mask:carryMask},pose)
      adjustment.setFromEuler(cross.set(14*degree,-18*degree,-16*degree,'YXZ'))
      mid.fromArray(pose.rotations,armIndex).multiply(adjustment).toArray(pose.rotations,armIndex)
      adjustment.setFromEuler(cross.set(-18*degree,0,0,'YXZ'))
      mid.fromArray(pose.rotations,elbowIndex).multiply(adjustment).toArray(pose.rotations,elbowIndex)
    }else carryInit=false
    breathTime+=seconds
    if(!next){
      const isSlash=take===slash||take===slash2
      if(local===raised)layer(pose,raised,{mask:raisedMask},pose)
      const enteringSlash=isSlash&&!!upperSource&&upperSource!==take
      const duration=enteringSlash?.09:pickup?.235:.14
      if((local!==upperSource&&active)||enteringSlash){
        const lowering=local===sword&&(upperSource===slash||upperSource===slash2||upperSource===raised||upperSource===guard)
        const drawing=local===sword&&!upperSource
        upperBlend.transition(pose,enteringSlash?.09:lowering?slashBlend:drawing?.09:duration)
        upperWeight=1
      }
      upperSource=isSlash?take:local
      upperBlend.update(pose,seconds,upper)
      const keepBlend=active||isSlash
      upperWeight=keepBlend?Math.max(0,upperWeight-seconds/duration):0
      // The inertializer already fades the outgoing pose over its duration.
      if(local||upperWeight)layer(pose,upper,{weight:local||isSlash?1:upperWeight,mask:upperBodyMask,space:local||isSlash?'local':'model'},pose)
      if(pickup)liftFromTable(pickup)
      guardBlend=shoulder=offset=draw=0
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
        copyPose(pose,stride)
        carry.setFromQuaternion(spine,'YXZ')
        // Let the spine carry natural stride pitch, twist, and sway so katana guard stays supple.
        carry.set(clamp((carry.x-4*degree)*(.38+.52*low),.39),clamp(.22*carry.y,.18),clamp(.42*carry.z,.11))
      }
    }
    next.bound.sample(pickup&&reaching?pickup.tick*dt:0,over)
    // Ease out of a sideways guard without snapping the stock to the hips.
    offset=aiming&&!pickup?clamp(wrap(aimYaw-yaw),45*degree):offset*Math.exp(-seconds*19)
    const isGuard=next===guard
    if(isGuard){
      // Express katanaGuard in pose's local space so carry <-> guard stays local->local
      // through upperBlend at weight=1 with zero single-tick weapon discontinuity.
      adjustment.setFromAxisAngle(up,offset).toArray(over.rotations,0)
      copyPose(pose,scratch)
      layer(scratch,over,{weight:1,mask:upperBodyMask,space:'model',curves:false},over)
      if(next!==upperSource){
        upperBlend.transition(over,.22)
        upperSource=next
        guardBlend=0
      }
      upperBlend.update(over,seconds,upper)
      guardBlend=Math.min(1,guardBlend+seconds/.22)
      upperWeight=1
      layer(pose,upper,{weight:1,mask:upperBodyMask,space:'local',curves:false},pose)
    }else{
      guardBlend=0
      if(next!==upperSource){
        const duration=reaching?.105:pickup?.235:.16
        draw=next===carbine?duration:0
        upperBlend.transition(over,duration)
        upperSource=next
      }
      upperBlend.update(over,seconds,upper)
      upperWeight=Math.min(1,upperWeight+seconds*12)
      adjustment.setFromAxisAngle(up,offset).toArray(upper.rotations,0)
      layer(pose,upper,{weight:upperWeight,mask:upperBodyMask,space:'model',curves:false},pose)
    }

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
      if(recoil<=recoilEndTick){
        recoilClip.bound.sample(recoil*dt,over)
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
      const wCarry=isGuard?guardBlend:upperWeight
      if(isGuard){
        // Keep the ribcage & shoulders alive in guard: ride live MotionBricks stride motion
        // plus subtle rhythmic breathing/poise sway (left hand re-locks cleanly via gripReach).
        layer(pose,stride,{additiveFrom:idle,weight:.65*wCarry,mask:ribs},pose)
        const breath=Math.sin(breathTime*2.15),sway=Math.sin(breathTime*1.35+.7)
        const moving=MathUtils.smoothstep(speed,.15,2.2)
        adjustment.setFromEuler(cross.set((-1.4*breath)*degree,(1.2*sway*(1-.4*moving))*degree,(.8*sway)*degree,'YXZ'))
        mid.fromArray(pose.rotations,chestIndex).multiply(adjustment).toArray(pose.rotations,chestIndex)
        const rClav=4*skeleton.index('rightClavicle'),lClav=4*skeleton.index('leftClavicle')
        adjustment.setFromEuler(cross.set((1.1*breath)*degree,0,(-1.0*breath)*degree,'YXZ'))
        mid.fromArray(pose.rotations,rClav).multiply(adjustment).toArray(pose.rotations,rClav)
        adjustment.setFromEuler(cross.set((1.1*breath)*degree,0,(1.0*breath)*degree,'YXZ'))
        mid.fromArray(pose.rotations,lClav).multiply(adjustment).toArray(pose.rotations,lClav)
        adjustment.setFromEuler(cross.set((1.6*breath)*degree,(1.4*sway)*degree,0,'YXZ'))
        mid.fromArray(pose.rotations,armIndex).multiply(adjustment).toArray(pose.rotations,armIndex)
      }
      delta.identity().slerp(adjustment.setFromEuler(carry),wCarry)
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
      if(armed){
        const eye=forwardKinematics(pose,scratch).translations[3*head+1]+.078
        const gaze:Vec3=[Math.sin(offset)*20,eye+Math.tan(aimPitch)*20,Math.cos(offset)*20]
        lookAt(pose,'neck',gaze,{weight:.43*upperWeight,scratch})
        lookAt(pose,'head',gaze,{weight:upperWeight,scratch})
      }else{
        // Keep guard/ready gaze level with the horizon without shortest-arc holonomy roll.
        const wGaze=isGuard?guardBlend:upperWeight
        delta.setFromEuler(cross.set(-aimPitch,offset,0,'YXZ'))
        for(const [bone,w] of [[neck,.45*wGaze],[head,wGaze]] as const){
          if(w<=1e-4)continue
          forwardKinematics(pose,scratch)
          mid.fromArray(scratch.rotations,4*bone).slerp(delta,Math.min(1,w))
          const p=skeleton.parents[bone]
          parent.fromArray(scratch.rotations,4*p).invert().multiply(mid).toArray(pose.rotations,4*bone)
        }
      }
    }

    if(pickup)liftFromTable(pickup)
    applyJointLimits(pose,limits)
    if((armed||next===guard)&&!leftVault){
      const id=armed?'carbine':'katana'
      const socket=armed?foregrip:pommel
      const prop=inHand(forwardKinematics(pose,scratch),id)
      const weight=pickup?(pickup.tick-pickupReachEnd)/Math.max(1,pickupEndTick-pickupReachEnd):isGuard?guardBlend:upperWeight
      if(armed){
        const {residual}=leftHand.solve(pose,prop,socket,{limits:true,weight})
        if(weight===1&&residual>.0001){
          // When a cross-body reach exhausts the elbow's carrying angle,
          // keep its bend plane and let the shoulder supply the missing roll.
          forwardKinematics(pose,scratch)
          const joint=(name:string)=>new Vector3().fromArray(scratch.translations,3*skeleton.index(name))
          const pole=joint('leftElbow').sub(joint('leftShoulder'))
          const rotation=new Quaternion(...prop.rotation)
          const point=new Vector3(...socket.position).applyQuaternion(rotation).add(new Vector3(...prop.position))
          reach(pose,'left',point,rotation.multiply(adjustment.fromArray(socket.rotation)),socket.palm!,pole)
          applyJointLimits(pose,limits)
        }
      }else if(weight>.70){
        // Let upperBlend carry the left arm monotonically to katanaGuard's baked two-handed pose
        // first, then smoothly engage the limit-aware pommel lock as the hilt settles (0.70..1).
        const gw=MathUtils.smoothstep(weight,.70,1)
        const ls=skeleton.index('leftShoulder'),le=skeleton.index('leftElbow'),lw=skeleton.index('leftWrist')
        const arm=[ls,le,lw] as const
        const base=arm.map(b=>new Quaternion().fromArray(pose.rotations,4*b))
        const rotation=new Quaternion(...prop.rotation)
        const point=new Vector3(...socket.position).applyQuaternion(rotation).add(new Vector3(...prop.position))
        const pole=new Vector3(.72,-.58,-.35).applyAxisAngle(up,offset)
        gripReach(pose,'left',point,rotation.clone().multiply(adjustment.fromArray(socket.rotation)),socket.palm!,pole,undefined,scratch)
        if(gw<.999){
          arm.forEach((b,k)=>{
            const solved=new Quaternion().fromArray(pose.rotations,4*b)
            if(base[k].dot(solved)<0)solved.set(-solved.x,-solved.y,-solved.z,-solved.w)
            base[k].slerp(solved,gw).toArray(pose.rotations,4*b)
          })
        }
      }
    }
  }

  function liftFromTable(pickup:{id:Weapon,tick:number}){
    if(!pickupTable)return
    if(pickup.tick>=6&&pickup.tick<26){
      const table=pickupTable.prop(pickup.id)
      const p=new Vector3(...table.position).sub(new Vector3(x,y,z)).applyAxisAngle(up,-yaw)
      // An approach from the side, a moving pickup or a swap across the
      // pedestal can put the socket behind the shoulder. Keep the reach
      // inside the common arm span and snap the prop to the hand there.
      const front=table.front,facing=front?0:Math.PI
      p.x=MathUtils.clamp(p.x,-.30,front?-.10:-.19)
      p.z=MathUtils.clamp(p.z,.35,.48)
      const lift=Math.max(0,pickup.tick-pickupEquipTick)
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
    draw=aimPitch=upperWeight=guardBlend=shoulder=offset=0;aimYaw=heading;recoil=Infinity
    wristPitchLag=wristYawLag=lastPelY=lastChestY=breathTime=0;carryInit=false
    upperBlend.reset()
  }
  return {
    reset,command,compose,
    get busy(){return !!pickup},
    get weapon(){return weapon},get aiming(){return aiming},get aimYaw(){return aimYaw},get pitch(){return aimPitch},
    get flash(){return weapon==='carbine'&&recoil<4?1-recoil/4:0},
    get action(){return pickup?'tablePickup':draw?'carbineDraw':recoil<recoilEndTick?'carbineRecoil':undefined}
  }
}
