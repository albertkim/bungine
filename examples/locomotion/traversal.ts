import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {blend as blendPose,copyPose,createPose,forwardKinematics,type Pose,type Vec3} from '@bungine/renderer/animation'
import {createInteraction} from '@bungine/renderer/animation/interactions'
import {createLimbSolver} from '@bungine/renderer/animation/ik'
import {createMotionWarp} from '@bungine/renderer/animation/warping'
import type {WorldQuery} from './motor.ts'
import type {Take} from './library.ts'
import {reach as solveArmReach} from './props.ts'

const dt=1/60,up=new Vector3(0,1,0),pitchAxis=new Vector3(1,0,0)
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)

export type Obstacle={
  kind:'vault'|'clamber'
  depth:number
  edge:Vec3
  height:number
  landY:number
  normal:Vec3
  clear:boolean
}

const rayAngles=[0,-.28,.28]

// Generic surface-based ledge prober: works on any solid surface too high to
// jump onto (including stairs sides, ramp sides/decks, pedestal, and blocks)
// and scales trigger reach to jumping distance.
export function probeLedge(
  world:WorldQuery,
  x:number,y:number,z:number,yaw:number,
  speed=0,dirX=Math.sin(yaw),dirZ=Math.cos(yaw),airborne=false
):Obstacle|null{
  const probeSurface=(px:number,pz:number,refY:number)=>world.sampleGround(px,pz,refY+2.2).height
  const dirLen=Math.hypot(dirX,dirZ)
  const baseX=dirLen>.05?dirX/dirLen:Math.sin(yaw)
  const baseZ=dirLen>.05?dirZ/dirLen:Math.cos(yaw)
  const maxDist=airborne
    ?MathUtils.clamp(.68+speed*.04,.68,.92)
    :MathUtils.clamp(2.15+speed*.32,2.15,3.8)
  const minH=airborne?.58:.72
  const maxH=airborne?1.75:1.95
  const floorHere=world.sampleGround(x,z,y).height
  const step=.06
  let best:Obstacle|null=null,bestScore=Infinity

  for(let r=0;r<rayAngles.length;r++){
    const a=rayAngles[r],ca=Math.cos(a),sa=Math.sin(a)
    const rdx=baseX*ca-baseZ*sa,rdz=baseX*sa+baseZ*ca
    let prevH=probeSurface(x,z,y)
    let blocked=false
    for(let d=step;d<=maxDist;d+=step){
      const px=x+rdx*d,pz=z+rdz*d
      const hSurf=probeSurface(px,pz,y)
      const rise=hSurf-prevH
      const relH=hSurf-y
      if(rise>=.45){
        if(relH<minH||relH>maxH||(airborne&&hSurf-floorHere<.72)){blocked=true;break}
        // Binary search exact edge position along the ray.
        let lo=d-step,hi=d
        for(let i=0;i<6;i++){
          const mid=(lo+hi)*.5
          if(probeSurface(x+rdx*mid,z+rdz*mid,y)-prevH>=.45)hi=mid
          else lo=mid
        }
        const edgeDist=hi
        const ex=x+rdx*edgeDist,ez=z+rdz*edgeDist
        const lipY=probeSurface(ex+rdx*.02,ez+rdz*.02,y)
        // Estimate outward wall normal from an 8-point height ring around the edge.
        let gx=0,gz=0
        for(let k=0;k<8;k++){
          const ang=k*Math.PI/4,ox=Math.cos(ang),oz=Math.sin(ang)
          if(probeSurface(ex+ox*.10,ez+oz*.10,y)>=lipY-.32){gx+=ox;gz+=oz}
        }
        const gLen=Math.hypot(gx,gz)
        if(gLen<.1){blocked=true;break}
        const nx=-gx/gLen,nz=-gz/gLen
        if(nx*rdx+nz*rdz>-.35){blocked=true;break}
        // Ensure solid shoulder-width edge support so we never grab off a corner.
        const tx=-nz,tz=nx
        const leftH=probeSurface(ex+tx*.22-nx*.14,ez+tz*.22-nz*.14,y)
        const rightH=probeSurface(ex-tx*.22-nx*.14,ez-tz*.22-nz*.14,y)
        if(Math.abs(leftH-lipY)>.30||Math.abs(rightH-lipY)>.30){blocked=true;break}
        // Measure obstacle depth inward to distinguish thin vaults from clambers.
        let depth=1.15
        for(let w=.10;w<=1.10;w+=.10){
          if(probeSurface(ex-nx*w,ez-nz*w,y)<lipY-.35){
            depth=w-.05
            break
          }
        }
        const canVault=depth<=.65&&relH>=.72&&relH<=1.06
        let kind:'vault'|'clamber'=canVault?'vault':'clamber'
        let landY=lipY
        if(kind==='vault'){
          const farDist=depth+world.capsuleRadius+.32
          const farH=probeSurface(ex-nx*farDist,ez-nz*farDist,y)
          if(farH>lipY-.25||Math.abs(farH-floorHere)>.60){
            kind='clamber'
          }else{
            landY=farH
          }
        }
        if(kind==='clamber'){
          const inset=world.capsuleRadius+.24
          const topH=probeSurface(ex-nx*inset,ez-nz*inset,y)
          if(Math.abs(topH-lipY)>.35){blocked=true;break}
          // Check headroom / no taller wall right behind the landing spot.
          const deepH=probeSurface(ex-nx*(inset+.35),ez-nz*(inset+.35),y)
          if(deepH>topH+.45){blocked=true;break}
          landY=topH
        }
        const score=edgeDist+(r===0?0:.18)
        if(score<bestScore){
          bestScore=score
          best={kind,depth,edge:[ex,lipY,ez],height:landY,landY,normal:[nx,0,nz],clear:true}
        }
        break
      }
      prevH=hSurf
      if(blocked)break
    }
  }
  return best
}

export function createCrossing(pose:Pose,world:WorldQuery){
  const {skeleton}=pose
  const probeSurface=(px:number,pz:number,refY:number)=>world.sampleGround(px,pz,refY+2.2).height
  const euler=new Euler(),joint=new Quaternion(),adjustment=new Quaternion()
  const armModel=createPose(skeleton),freeArm=createPose(skeleton)
  const limbSolve=createLimbSolver(skeleton)
  const hands=(['left','right'] as const).map(side=>({
    side,
    chain:[side+'Shoulder',side+'Elbow',side+'Wrist'] as [string,string,string],
    s:side==='left'?1:-1,clavicle:4*skeleton.index(side+'Clavicle'),
    solve:createInteraction(skeleton,[side+'Shoulder',side+'Elbow',side+'Wrist']).solve
  }))
  return (ledge:Obstacle,take:Take,x:number,y:number,z:number,yaw:number,speed=0,airborne=false)=>{
    const vault=ledge.kind==='vault'
    const ev=take.events
    const leftHandVault=ev.handSide==='left'
    const origin={x,y,z,yaw},[nx,,nz]=ledge.normal,[ex,top,ez]=ledge.edge
    const facing=yaw+wrap(Math.atan2(-nx,-nz)-yaw)
    const distance=vault?.82:.79
    // Mid-air clamber starts at the clip's airStart frame (lowest hang point, arms reaching up)
    // and maps the climb monotonically from a true overhead hang below the lip to ledge.height.
    const startFrame=airborne?(ev.airStart??(vault?14:10)):0
    const floorUnder=world.sampleGround(x,z,y).height
    const hangStartY=airborne&&!vault?Math.min(origin.y,Math.max(floorUnder+.02,top-1.50)):origin.y
    function path(frame:number){
      const [,rise,travel]=take.bound.rootMotion('root',startFrame*dt,frame*dt).translation
      return {x:origin.x+travel*Math.sin(origin.yaw),y:origin.y+rise,z:origin.z+travel*Math.cos(origin.yaw),yaw:origin.yaw}
    }
    // Finish steering before loading the palm, then keep the lip fixed.
    const plant=ev.plant??(vault?20:14)
    const touchdownFrame=ev.touchdown??46
    // When already against the wall, make room for the knees on the
    // loading step, before the free shoe swings past the near corner.
    const gap=(x-ex)*nx+(z-ez)*nz
    const approach=airborne?(vault?plant:startFrame+8):MathUtils.lerp(10,plant,MathUtils.smoothstep(gap,world.capsuleRadius,distance))
    const entry=path(approach)
    const gripDist=airborne&&!vault?.48:distance
    const offset=Math.hypot(entry.x-x,entry.z-z)-gripDist
    const align=createMotionWarp(startFrame,approach,entry,{x:ex-nx*offset,y:entry.y,z:ez-nz*offset,yaw:facing})

    // Preserve incoming momentum smoothly through the entire vault:
    // - Unhurried athletic air arc (1.0x-1.24x) carrying extra distance while airborne
    // - Springy speed-matched landing stride (up to 1.88x on sprint) around touchdown so
    //   horizontal velocity never drops before blending into locomotion.
    const vaultEntrySpeed=vault?Math.max(3.2,speed*.96):0
    const vaultRate=vault?MathUtils.clamp(1+(vaultEntrySpeed-3.0)*.065,1.0,1.24):1
    const vaultExitRate=vault?MathUtils.clamp(vaultEntrySpeed/3.35,1.0,1.88):1
    const baseClear=ledge.depth+world.capsuleRadius+.85
    let clearance=ledge.depth+world.capsuleRadius+.35
    if(vault){
      const extraCarry=MathUtils.clamp((vaultEntrySpeed-2.4)*.32,0,1.35)
      const maxClear=baseClear+extraCarry
      // Probe forward in steps so we bound as far past the barrier as open floor allows.
      for(let tryClear=clearance+.25;tryClear<=maxClear+.01;tryClear+=.25){
        const c=Math.min(tryClear,maxClear)
        const farX=ex-nx*c,farZ=ez-nz*c
        const farH=probeSurface(farX,farZ,ledge.landY)
        if(Math.abs(farH-ledge.landY)>=.25)break
        clearance=c
      }
    }
    const settle=vault?createMotionWarp(plant+2,touchdownFrame,align(touchdownFrame,path(touchdownFrame)),
      {x:ex-nx*clearance,y:ledge.landY,z:ez-nz*clearance,yaw:facing}):undefined
    // Smoothly warp clamber vertical climb so any ledge height (0.72..1.95 m)
    // lands exactly on the target surface instead of floating or sinking.
    const clipRise=path(take.ticks).y-origin.y
    const deltaY=vault?0:(ledge.height-origin.y)-clipRise
    const vaultLift=vault?Math.max(0,(top-origin.y)-.9):0
    // For far-range triggers, slow the approach slightly and add a clean
    // athletic hop arc so the character leaps onto the lip instead of zipping.
    const extraGap=Math.max(0,gap-distance)
    const targetSpeed=Math.max(3.6,speed+.8)
    const naturalApproach=extraGap>0?(extraGap/targetSpeed)/dt:0
    const approachRate=airborne?1:extraGap>.25?MathUtils.clamp(plant/(plant+naturalApproach*.65),.48,1):1
    const hopHeight=airborne?0:MathUtils.clamp(extraGap*.16,0,.32)
    // Incoming-momentum wall-slam intensity: calm when standing/walking, punchy Uncharted-style
    // wall impact + arm-catch dip + trailing-leg pendulum when running, sprinting, or catching mid-air.
    const slam=vault?0:MathUtils.clamp((speed-.8)/4.2,0,1)
    const catchSlam=airborne?Math.max(.65,slam):slam
    const clamberRate=1+slam*.26
    // Sweep the unloaded knee out around the lip before bringing the trailing foot up,
    // and add momentum-scaled wall-impact crunch + trailing-leg pendulum swing on palm catch.
    function clearLip(tick:number,target:Pose){
      if(vault)return
      const lHip=4*skeleton.index('leftHip'),rHip=4*skeleton.index('rightHip')
      const lKnee=4*skeleton.index('leftKnee'),rKnee=4*skeleton.index('rightKnee')
      const shoulder=4*skeleton.index('rightShoulder')
      const spine=4*skeleton.index('spine'),chest=4*skeleton.index('chest'),head=4*skeleton.index('head')
      const hit=MathUtils.smoothstep(tick,airborne?10:11,airborne?16:16)*(1-MathUtils.smoothstep(tick,21,34))
      if(airborne){
        // Mid-air hanging catch: lower pelvis into a true overhead hang with knees tucked off
        // the floor, then pull cleanly up into the mantle.
        const hang=1-MathUtils.smoothstep(tick,16,34)
        if(hang>.01){
          const pelvis=3*skeleton.index('pelvis')+1
          target.translations[pelvis]-=.30*hang
          adjustment.setFromAxisAngle(pitchAxis,-.48*hang)
          joint.fromArray(target.rotations,lHip).premultiply(adjustment).toArray(target.rotations,lHip)
          joint.fromArray(target.rotations,rHip).premultiply(adjustment).toArray(target.rotations,rHip)
          adjustment.setFromAxisAngle(pitchAxis,.98*hang)
          joint.fromArray(target.rotations,lKnee).multiply(adjustment).toArray(target.rotations,lKnee)
          joint.fromArray(target.rotations,rKnee).multiply(adjustment).toArray(target.rotations,rKnee)
        }
      }
      if(hit>.001&&catchSlam>.05){
        // Brief torso crunch & head nod as hands arrest forward momentum against the wall.
        const crunch=(.07+.13*catchSlam)*hit
        adjustment.setFromAxisAngle(pitchAxis,crunch*.55)
        joint.fromArray(target.rotations,spine).multiply(adjustment).toArray(target.rotations,spine)
        adjustment.setFromAxisAngle(pitchAxis,crunch*.45)
        joint.fromArray(target.rotations,chest).multiply(adjustment).toArray(target.rotations,chest)
        adjustment.setFromAxisAngle(pitchAxis,.10*catchSlam*hit)
        joint.fromArray(target.rotations,head).multiply(adjustment).toArray(target.rotations,head)
      }
      // Trailing leg pendulums forward into the wall on impact, then kicks back to counterbalance the pull-up.
      const swingFwd=-(.20+.32*catchSlam)*hit
      const swingBack=(.14+.18*catchSlam)*MathUtils.smoothstep(tick,25,35)*(1-MathUtils.smoothstep(tick,39,50))
      const legPitch=swingFwd+swingBack
      if(Math.abs(legPitch)>.001){
        adjustment.setFromAxisAngle(pitchAxis,legPitch)
        joint.fromArray(target.rotations,lHip).premultiply(adjustment).toArray(target.rotations,lHip)
      }
      const sweep=MathUtils.smoothstep(tick,48,60)*(1-MathUtils.smoothstep(tick,64,74))
      adjustment.setFromAxisAngle(up,.68*sweep)
      joint.fromArray(target.rotations,lHip).premultiply(adjustment).toArray(target.rotations,lHip)
      euler.setFromQuaternion(joint.fromArray(target.rotations,shoulder),'YXZ')
      if(euler.x>0){
        euler.x*=.48
        joint.setFromEuler(euler).toArray(target.rotations,shoulder)
      }
    }

    function support(tick:number,x:number,y:number,z:number,yaw:number,vy:number){
      const forward=(ex-x)*Math.sin(yaw)+(ez-z)*Math.cos(yaw)
      const across=(ex-x)*Math.cos(yaw)-(ez-z)*Math.sin(yaw)
      const prop={position:[across,top-y,forward],rotation:new Quaternion().setFromAxisAngle(up,facing-yaw).toArray()} as const
      for(const hand of hands){
        const {s,clavicle,solve,side,chain}=hand
        if(vault&&(leftHandVault?s===-1:s===1))continue
        // Release the right palm early as the right knee rises past the lip,
        // keeping the left hand supporting the mantle until the hips drive up.
        const contact=plant+(s===1?-1:0),release=vault?(ev.release??28):(s===1?(ev.leftRelease??57):(ev.rightRelease??37))
        const fade=vault||s===1?11:8
        const weight=MathUtils.smoothstep(tick,1,contact-2)*(1-MathUtils.smoothstep(tick,release,release+fade))
        if(!weight)continue
        copyPose(pose,freeArm)
        const load=weight*clamp((vy+.9)*.05,.1)
        joint.fromArray(pose.rotations,clavicle).multiply(adjustment.setFromEuler(euler.set(-.3*load,0,-s*load)))
          .toArray(pose.rotations,clavicle)
        const palm=new Quaternion().setFromEuler(euler.set(-Math.PI/2,0,s*Math.PI/2,'ZXY'))
        const reach=1-MathUtils.smoothstep(tick,contact-7,contact)
        const push=MathUtils.smoothstep(tick,release-1,release+9)
        const clearance=.14*reach+(vault?.24:.14)*push
        const width=vault||s===1?.28:.342,depth=(vault?.163:.095)-reach*.32
        const propRot=new Quaternion(...prop.rotation)
        if(vault){
          // Smooth position-only 2-bone IK for high-speed vault palm contact: preserves the
          // clip's natural wrist roll and completely eliminates 50-75 deg shoulder/wrist branch flips.
          const wristPt=new Vector3(s*width,.065+clearance,depth-.04).applyQuaternion(propRot).add(new Vector3(...prop.position))
          const polePt=new Vector3(s*(width+.45),-.22,depth-.55).applyQuaternion(propRot).add(new Vector3(...prop.position))
          limbSolve(pose,chain,wristPt.toArray(),{pole:polePt.toArray(),limits:true})
        }else{
          const wrist=new Vector3(s*width,.047+clearance,depth-.07).applyQuaternion(propRot).add(new Vector3(...prop.position))
          solveArmReach(pose,side,wrist,propRot.clone().multiply(palm),[0,0,0],new Vector3(s*.54,-.27,-.55))
          // Roll onto the fingertips when the forearm approaches vertical.
          // The wrist stops at its own range, so shift the socket by the
          // remaining projected finger length instead of forcing more flexion.
          const socket={position:[s*width,.036+clearance,depth],rotation:palm.toArray(),palm:[0,-.07,0]} as const
          solve(pose,prop,socket,{limits:true,softZone:.01})
          forwardKinematics(pose,armModel)
          const end=skeleton.index(side+'Wrist')
          const finger=new Vector3(0,-.165,0).applyQuaternion(joint.fromArray(armModel.rotations,4*end))
          const height=Math.max(.025,.017-finger.y*.60)+clearance
          solve(pose,prop,{position:[s*width-finger.x*.43,height,depth-finger.z*.43],rotation:palm.toArray()},
            {limits:true,softZone:.01})
        }
        blendPose(freeArm,pose,weight,pose)
      }
    }
    return {vault,touchdownFrame,support,clearLip,
      rate(frame:number){
        if(vault){
          const air=Math.max(vaultRate,frame<plant?approachRate*vaultRate:vaultRate)
          return MathUtils.lerp(air,vaultExitRate,MathUtils.smoothstep(frame,touchdownFrame-3,touchdownFrame+3))
        }
        // Blend smoothly across the grip frame instead of stepping rate abruptly at plant.
        const blend=MathUtils.smoothstep(frame,plant-4,plant+4)
        return MathUtils.lerp(approachRate*clamberRate,clamberRate,blend)
      },
      advance(frame:number){
      const aligned=align(frame,path(frame))
      if(hopHeight>0&&frame<plant){
        // Smooth sin^2 hop bell: zero vertical velocity at both launch and palm-catch (no sharp kink at plant).
        const sHop=Math.sin(Math.PI*MathUtils.clamp(frame/plant,0,1))
        aligned.y+=hopHeight*sHop*sHop
      }
      if(settle){
        const root=settle(frame,aligned)
        // Keep the far heel off the cap until the extended flight clears the barrier and descends to touchdown.
        root.y+=(.10+vaultLift)*MathUtils.smoothstep(frame,10,19)*(1-MathUtils.smoothstep(frame,32,touchdownFrame-1))
        return root
      }
      // Smooth wall-catch surge without pulling root.y downward against the authored climb.
      const hit=MathUtils.smoothstep(frame,airborne?10:12,airborne?18:20)*(1-MathUtils.smoothstep(frame,22,38))
      if(airborne){
        // Monotonic hang-to-top climb: starts cleanly at hangStartY below the lip and never overshoots ledge.height.
        const u=MathUtils.clamp((aligned.y-origin.y)/Math.max(.1,clipRise),0,1)
        aligned.y=MathUtils.lerp(hangStartY,ledge.height,u)
      }else{
        aligned.y+=deltaY*MathUtils.smoothstep(frame,12,62)
      }
      // Surge forward into the wall on grip from running/jump momentum without ever bouncing
      // backward afterward (mid-air catches already align right at the wall face).
      const surge=(airborne?.02+.04*catchSlam:.04+.08*catchSlam)*hit
      const space=(airborne?.02:.05)*MathUtils.smoothstep(frame,28,38)*(1-MathUtils.smoothstep(frame,46,56))
      aligned.x+=nx*(space-surge)
      aligned.z+=nz*(space-surge)
      return aligned
    }}
  }

}
