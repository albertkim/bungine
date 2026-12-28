import {createContactLock} from '@bungine/renderer/animation/contacts'
import {createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {pivotContact,pelvisOffset,sampleGround,softenReach} from '@bungine/renderer/animation/ik'
import {MathUtils,Quaternion,Vector3} from 'three'
import {dt,ground,platform,stairs,type Motor} from './motor.ts'
import {rig,sides} from './rig.ts'
import {placeFoot} from './posture.ts'

const {clamp,smoothstep}=MathUtils
export const sole=[[0,-.081,-.052],[0,-.081,.12],[1,-.03,.014],[1,-.022,.069]]
const up=new Vector3(0,1,0)
export function createFeet(){
  const world=createPose(rig)
  const feet=sides.map((name,i)=>({
    joint:rig.index(name+'Foot'),pivot:rig.index(name+'ToeBase'),sign:i===0?1 as const:-1 as const,
    contact:createContactLock({confidence:[.59,.8],engageRate:24,releaseRate:8.1,reach:[.4,.69],turn:[.38,1.1]}),
    step:new Vector3(),level:0,entry:new Vector3(),flat:0,roll:0,weight:0,fitGround:0,target:new Vector3(),orientation:new Quaternion()
  }))
  const supports=feet.map(f=>({
    root:rig.parents[rig.parents[f.joint]],hip:pointTuple(),target:pointTuple(),reach:.834,weight:0
  }))
  function pointTuple():[number,number,number]{return [0,0,0]}
  const pelvis={maxDrop:.17,response:-60*Math.log(.62)}
  let offset=0,shorten=0,settle=0
  let support=0,placing=false
  let swing=-1,tick=0,side=0

  function reset(){
    placing=false
    swing=-1;side=0
    offset=shorten=settle=0
    for(const f of feet){f.contact.reset();f.roll=f.flat=f.level=f.fitGround=0}
  }
  function sample(p:Pose){forwardKinematics(p,world)}
  function land(p:Pose,m:Motor){
    sample(p)
    const f=feet[p.curves[0]>p.curves[1]?0:1]
    const a=f.target.fromArray(world.translations,3*f.joint)
    const c=Math.cos(m.yaw),s=Math.sin(m.yaw)
    f.contact.seed([m.x+c*a.x+s*a.z,0,m.z-s*a.x+c*a.z],m.yaw)
  }
  // A crossover clip cannot reverse midway through a step. Leave one shoe
  // planted while the other travels to a new stance beside the moving hips.
  function shuffle(m:Motor,c:number,s:number){
    if(swing>=0){
      const f=feet[swing]
      const ahead=(14-tick)/60
      const x=m.x+c*.19*f.sign+m.vx*ahead,z=m.z-s*.19*f.sign+m.vz*ahead
      const gain=(1+Math.min(1,tick*.45))/(11-tick)
      f.step.x+=clamp((x-f.step.x)*gain,-.083,.083)
      f.step.z+=clamp((z-f.step.z)*gain,-.083,.083)
      if(++tick<10)return
    }
    let far=.13
    swing=-1
    for(const [i,f] of feet.entries()){
      const x=m.x+c*.19*f.sign+m.vx*.12,z=m.z-s*.19*f.sign+m.vz*.12
      const distance=Math.hypot(f.step.x-x,f.step.z-z)
      if(distance>far){
        far=distance
        swing=i
        tick=0
      }
    }
  }
  function fit(p:Pose,m:Motor,contact:Float32Array,adapt:number,width:number,crouch:number,recoveryLift=0){
    settle=clamp(settle+(m.handling?.12:-.065),0,1)
    if(m.handling<0&&!placing){
      // Finish the swing first. Transfer weight before gathering the support foot.
      support=feet[0].target.y<feet[1].target.y?0:1
      for(const f of feet)f.entry.copy(f.target)
    }
    placing=m.handling<0
    const steps=stairs(m.x,m.z)
    shorten+=.09*(Number(steps&&Math.hypot(m.vx,m.vz)<1.25)-shorten)
    // Ease the pelvis along the stair slope while soles follow individual treads.
    let slopeOffset=0
    if(steps){
      const progress=(m.z-platform.end)/platform.tread
      const slope=platform.height*(1-Math.max(0,Math.min(1,(progress+.6)/platform.steps)))
      slopeOffset=slope-m.y
      // Keep the hips high over the loaded tread. The reach check below
      // lowers them when the next foot takes weight on the lower step.
      const onFlight=smoothstep(progress,-.85,.25)*(1-smoothstep(progress,platform.steps-1.4,platform.steps))
      p.translations[1]+=slopeOffset+.04*shorten*onFlight
    }
    const gap=Math.hypot(m.x-m.crateX,m.z-m.crateZ)-.59
    const approach=m.handling>0&&gap<.35
    const progress=clamp((.34-gap)/.31,0,1)
    const c=Math.cos(m.yaw),s=Math.sin(m.yaw)
    if(width){
      if(!side){
        swing=-1
        for(const f of feet){
          const a=f.target.fromArray(world.translations,3*f.joint)
          const {planted,anchor:[x,,z]}=f.contact.state
          if(planted&&Math.hypot(x-m.x,z-m.z)<.4)f.step.set(x,.081,z)
          else f.step.set(m.x+c*a.x+s*a.z,.081,m.z-s*a.x+c*a.z)
        }
      }
      shuffle(m,c,s)
    }
    const leaving=width<side
    side=width
    const baseHeight=ground(m.x,m.z)
    for(const [i,f] of feet.entries()){
      const a=f.target.fromArray(world.translations,3*f.joint)
      a.z*=1-.48*shorten
      // Keep a high recovery foot below the lowered hip during crouch entry.
      a.y=Math.min(a.y,Math.max(.16,p.translations[1]-.31-slopeOffset))
      if(placing){
        const phase=smoothstep(1+m.handling,i===support?.24:0,i===support?.48:.24)
        a.set(f.sign*.12,.081,f.sign*.09).lerp(f.entry,1-phase)
        a.y+=.065*Math.sin(phase*Math.PI)
      }else if(settle){
        const drop=smoothstep(settle,0,1)
        a.z+=(f.sign*.09-a.z)*drop
        a.y+=(.081-a.y)*drop
      }
      const x=m.x+c*a.x+s*a.z,z=m.z-s*a.x+c*a.z
      const signal=leaving?f.contact.state.planted:placing?false:approach?(i===1?m.handling>.97||m.handling<.72:progress===1):contact[i]
      const {anchor,planted:stance,release,lock,weight,headingDelta}=f.contact.update([x,0,z],[m.x,0,m.z],m.yaw,signal,dt)
      let w=weight*(1-settle)
      // When a cut outlasts the available stride, roll off the old contact
      // and clear the ground during the transfer to the incoming clip.
      const travel=release*(1-release)*4*lock*(1-settle)*(1-width)*Number(stance)
      a.y+=.06*travel
      p.curves[i]*=1-travel
      if(approach){
        if(i===0)a.z+=(.09-a.z)*progress
        const phase=i===0?progress:Math.min(1,Math.max(0,(.98-m.handling)/.26))
        const stride=phase*phase*(3-2*phase)
        w=i===0?0:1-stride
        a.y+=(.081+.106*Math.sin(Math.PI*stride)-a.y)*settle
      }
      const dx=(anchor[0]-x)*w,dz=(anchor[2]-z)*w
      let wx=x+dx,wz=z+dz
      a.x+=c*dx-s*dz
      a.z+=s*dx+c*dz
      if(width){
        const t=i===swing?tick/10:0
        const shiftX=(f.step.x-wx)*width
        const shiftZ=(f.step.z-wz)*width
        wx+=shiftX;wz+=shiftZ
        a.x+=c*shiftX-s*shiftZ
        a.z+=s*shiftX+c*shiftZ
        a.y+=(.081+.075*Math.sin(Math.PI*t)**2-a.y)*width
        p.curves[i]+=((1-smoothstep(Math.min(t,1-t),0,.3))-p.curves[i])*width
        if(width===1)f.contact.seed([wx,0,wz],m.yaw,i!==swing||tick>=8)
      }
      const leg=supports[i]
      leg.weight=0
      const {height:terrain,level,normal,uneven}=sampleGround(ground,wx,wz,{
        baseHeight,yaw:m.yaw,radius:.075,maxOffset:.24,maxDifference:.105,
        // Ease down the riser at a walk, lifting faster to clear upward steps.
        slew:steps?{previous:f.level,origin:m.y,rise:2.4,drop:2.4-1.68*shorten,snap:.31,dt}:undefined
      })
      f.level=level
      // Let toe-off and recovery follow the captured arc, even on a hill.
      const nearGround=1-smoothstep(a.y,.11,.3)
      const lift=Math.max(0,recoveryLift*f.sign)*(1-w)
      const fit=steps?1:Math.max(width,adapt,lift,smoothstep(shorten,0,.45),settle,uneven?nearGround:0)
      f.fitGround=clamp(fit,f.fitGround-.12,f.fitGround+.18)
      f.weight=Math.max(f.fitGround,w)
      if(!f.weight){f.roll=f.flat=0;continue}
      f.orientation.setFromUnitVectors(up,point.fromArray(normal))
      const natural=new Quaternion().fromArray(world.rotations,4*f.joint)
      // Retain heel lift at toe-off and toe lift at heel strike.
      const flat=placing?1-smoothstep(a.y,.09,.16):m.handling?settle:clamp((.16-a.y)/.07,0,1)*w
      // Keep the toe heading when levelling the sole. Fading the correction
      // avoids twisting the ankle on the frame when a stance ends.
      const toe=new Vector3(0,0,1).applyQuaternion(natural)
      f.orientation.multiply(new Quaternion().setFromAxisAngle(up,(1-width)*Math.atan2(toe.x,toe.z)+clamp(headingDelta,-.38,.38)*w*(1-width)))
      f.flat=clamp(flat+(1-flat)*width,f.flat-.18,f.flat+.18)
      f.orientation.slerp(natural,1-f.flat)
      const floorY=terrain+.081
      a.y=Math.max(floorY,a.y+terrain*nearGround+(steps?(slopeOffset*(1-nearGround)):0))
      if(!approach)a.y+=(floorY-a.y)*flat*(1-width)*(1-travel)
      // Roll around the ball of the trailing shoe, keeping the toe pad flat.
      const travelWeight=smoothstep(m.vz*c+m.vx*s,.04,.44)*(1-width)*(1-settle)
      const behind=smoothstep(p.translations[2]-a.z,0,.21)
      const roll=steps?0:crouch*travelWeight*behind*lock
      f.roll=clamp(roll,f.roll-.12,f.roll+.12)
      if(f.roll>0){
        const rolled=pivotContact(p,f.joint,f.pivot,a.toArray(),f.orientation.toArray(),[1,0,0],.85*f.roll,
          {scale:world.scales[3*f.joint],restWeight:f.roll})
        a.fromArray(rolled.position)
        f.orientation.fromArray(rolled.rotation)
      }
      a.y+=.085*lift
      a.toArray(leg.target)
      if(stance||width){
        // Reference hips precede crouch and stair adjustments to the root.
        point.fromArray(world.translations,3*leg.root).toArray(leg.hip)
        leg.hip[1]+=p.translations[1]-world.translations[1]
        leg.weight=f.weight
      }
    }
    offset=pelvisOffset(supports,offset,dt,pelvis)
    p.translations[1]+=offset
    forwardKinematics(p,world)
    for(const [i,f] of feet.entries())if(f.weight){
      const leg=supports[i]
      point.fromArray(world.translations,3*leg.root).toArray(leg.hip)
      const ankle=softenReach(leg.hip,leg.target,.851,.019)
      f.target.fromArray(ankle)
      placeFoot(p,f.sign,ankle,f.orientation,f.weight,
        [.15*f.sign,.55,1.2])
    }
  }
  // Final sole clearance after landing and upper-body pose constraints.
  // Samples follow the heel, ball and toe geometry of this runner.
  const point=new Vector3(),rotation=new Quaternion()
  function soleHeight(ankle:number){
    let low=Infinity
    for(const [joint,y,z] of sole){
      const j=ankle+joint
      rotation.fromArray(world.rotations,j*4)
      point.set(0,y,z).applyQuaternion(rotation)
      low=Math.min(low,world.translations[3*j+1]+point.y)
    }
    return low
  }
  function clearFloor(p:Pose,m:Motor){
    if(stairs(m.x,m.z))return
    forwardKinematics(p,world)
    const low=Math.min(soleHeight(feet[0].joint),soleHeight(feet[1].joint))
    p.translations[1]+=Math.max(0,-low-(m.grounded?0:m.y))
  }
  function clearSwing(p:Pose,sign:1|-1,height:number,weight:number){
    forwardKinematics(p,world)
    const ankle=feet[sign===1?0:1].joint,i=ankle*3,t=world.translations
    const raise=height-soleHeight(ankle)
    if(raise>0)placeFoot(p,sign,[t[i],t[i+1]+raise,t[i+2]],rotation.fromArray(world.rotations,ankle*4),weight,[.15*sign,.5,1])
  }
  function planted(i:number){
    const state=feet[i].contact.state
    return state.planted&&state.weight>.8
  }
  return {sample,land,fit,clearFloor,clearSwing,reset,planted}
}
