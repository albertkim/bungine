import {createContactLock} from '@bungine/renderer/animation/contacts'
import {createAnimator,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {warpStride} from '@bungine/renderer/animation/warping'
import type {Stride} from './library.ts'
import {supportContact,transportPole,pivotContact,pelvisOffset,sampleGround,softenReach} from '@bungine/renderer/animation/ik'
import {MathUtils,Quaternion,Vector3} from 'three'
import {dt,forecast,ground,platform,uneven,stairs,stairTop,stairBottom,type Motor} from './motor.ts'
import {rig,sides} from './rig.ts'
import {placeFoot} from './posture.ts'

const {clamp,smoothstep}=MathUtils
export const sole=[[0,-.081,-.052],[0,-.081,.12],[1,-.03,.014],[1,-.022,.069]]
export const heelSole=[[0,-.1305,.0145],[1,-.022,0],[1,-.015,.076]]
export const footwear={
  trainers:{shape:sole,pitch:0,height:.081},
  heels:{shape:heelSole,pitch:25,height:.1244}
}
export function shoeProbes(side:string,shape=sole){
  return shape.map(([toe,y,z])=>({bone:rig.index(side+(toe?'ToeBase':'Foot')),offset:[0,y,z] as const}))
}
export const soles=sides.map(side=>shoeProbes(side))
const up=new Vector3(0,1,0)
const bottomRiser=stairBottom-platform.tread
function stairBlend(m:Motor){
  const side=Math.max(platform.left-m.x,m.x-platform.right)
  // Only the lowest step can be approached from the side.
  if(side>0&&m.z<bottomRiser)return 0
  return 1-smoothstep(Math.max(stairTop-m.z,m.z-stairBottom,side),0,platform.tread)
}
// Include the stride crossing either end of the ramp, but exclude its vertical sides.
function onRamp(m:Motor){
  return m.x>=platform.left&&m.x<=platform.right&&m.z>platform.start-1&&m.z<platform.top+1
}
function nearTerrain(m:Motor){
  return onRamp(m)||m.x>uneven.left-1&&m.x<uneven.right+1&&m.z>uneven.start-1&&m.z<uneven.end+1
}
export function createFeet(shoe=footwear.trainers){
  let probes=sides.map(side=>shoeProbes(side,shoe.shape))
  const incline=new Quaternion().setFromAxisAngle(new Vector3(1,0,0),shoe.pitch*Math.PI/180)
  const counter=incline.clone().invert()
  let rise=shoe.height-footwear.trainers.height
  const world=createPose(rig),working=createPose(rig)
  const player=createAnimator(rig)
  const feet=sides.map((name,i)=>({
    joint:rig.index(name+'Foot'),pivot:rig.index(name+'ToeBase'),sign:i===0?1 as const:-1 as const,
    leavingRest:false,carry:0,release:0,from:new Quaternion(),tangent:new Vector3(),heading:new Quaternion(),
    contact:createContactLock({confidence:[.59,.8],engageRate:24,releaseRate:8.1,reach:[.4,.69],turn:[.46,1.04],compliance:{maxCorrection:.18,maxTwist:.35}}),
    yielding:false,step:new Vector3(),level:0,entry:new Vector3(),flat:0,roll:0,weight:0,fitGround:0,depth:0,clearance:0,lastZ:0,advance:0,target:new Vector3(),orientation:new Quaternion()
  }))
  const supports=feet.map(f=>({
    root:rig.parents[rig.parents[f.joint]],hip:pointTuple(),target:pointTuple(),reach:.834,weight:0
  }))
  const shoeLimits={bones:feet.flatMap(f=>[f.joint,f.pivot])}
  function pointTuple():[number,number,number]{return [0,0,0]}
  const pelvis={maxDrop:.17,response:-60*Math.log(.62)}
  let steer=0,stretch=1,lead=0
  let offset=0,shorten=0,settle=0
  let support=0,placing=false
  let swing=-1,tick=0,side=0
  let previous:Stride['role']|undefined,gather=0,launch=0

  function reset(){
    previous=undefined;gather=launch=0
    lead=steer=0;stretch=1
    placing=false
    swing=-1;side=0
    offset=shorten=settle=0
    for(const f of feet){f.contact.reset();f.yielding=f.leavingRest=false;f.roll=f.flat=f.level=f.fitGround=f.clearance=f.lastZ=f.advance=0}
  }
  // Finish the incoming swing before taking the support foot off the floor.
  // The motor is still braking, so aim both steps at the final rest position.
  function gatherSteps(m:Motor,stride:Stride,c:number,s:number){
    const stop=forecast(m,{x:0,z:0,yaw:m.yaw,walk:true,strafe:false,crouch:false,
      sprint:false,jump:false,vault:false,interact:false},36)
    player.sample(stride.clip,0,working)
    forwardKinematics(working,working)
    support=world.curves[0]>world.curves[1]?0:1
    for(const f of feet){
      const a=f.target
      f.entry.set(m.x-m.vx*dt+c*a.x+s*a.z,a.y,m.z-m.vz*dt-s*a.x+c*a.z)
      // Carry the free shoe's incoming velocity into the braking step.
      const v=point.fromArray(world.translations,3*f.joint)
      f.tangent.set(m.x+c*v.x+s*v.z,v.y,m.z-s*v.x+c*v.z).sub(f.entry).multiplyScalar(16)
      const b=point.fromArray(working.translations,3*f.joint)
      f.step.set(stop.x+c*b.x+s*b.z,b.y,stop.z-s*b.x+c*b.z)
      f.tangent.clampLength(0,2.7*f.entry.distanceTo(f.step))
      // A dragging toe can be moving as fast as a lifted foot.
      const speed=f.tangent.dot(point.subVectors(f.step,f.entry).normalize())/(16*dt)
      f.carry=f===feet[support]?0:Math.max(smoothstep(f.entry.y-shoe.height,.02,.07),
        smoothstep(speed,.35,1.5))
      f.from.fromArray(world.rotations,4*f.joint)
      f.heading.fromArray(working.rotations,4*f.joint)
    }
  }
  function sample(p:Pose){forwardKinematics(p,world)}
  // Keep the toe orientation and sole clearance when fitting a take to new shoes.
  function dress(p:Pose){
    if(!shoe.pitch)return p
    return refit(p,soles,incline,counter,rise)
  }
  function refit(p:Pose,from:typeof probes,pitch:Quaternion,reverse:Quaternion,lift:number){
    forwardKinematics(p,working)
    const low=Math.min(supportContact(working,from[0]).distance,supportContact(working,from[1]).distance)
    for(const f of feet){
      rotation.fromArray(p.rotations,4*f.joint).multiply(pitch).toArray(p.rotations,4*f.joint)
      rotation.fromArray(p.rotations,4*f.pivot).premultiply(reverse).toArray(p.rotations,4*f.pivot)
    }
    applyJointLimits(p,shoeLimits)
    forwardKinematics(p,working)
    const dressed=Math.min(supportContact(working,probes[0]).distance,supportContact(working,probes[1]).distance)
    p.translations[1]+=MathUtils.lerp(low-dressed,lift,smoothstep(low,.02,.14))
    return p
  }
  function change(next:typeof shoe,p:Pose,m:Motor){
    const from=probes,lift=next.height-shoe.height
    forwardKinematics(p,world)
    const gaps=feet.map((_,i)=>soleHeight(i))
    const pitch=counter.clone()
    shoe=next
    probes=sides.map(side=>shoeProbes(side,shoe.shape))
    rise=shoe.height-footwear.trainers.height
    incline.setFromAxisAngle(new Vector3(1,0,0),shoe.pitch*Math.PI/180)
    counter.copy(incline).invert()
    pitch.multiply(incline)
    const y=p.translations[1]
    const reverse=pitch.clone().invert()
    const adapt=(sample:Pose)=>refit(sample,from,pitch,reverse,lift)
    adapt(p)
    // Preserve the planar contact anchors. Only ankle heights and angles change.
    for(const f of feet){
      f.depth=f.clearance=0
      f.target.y+=lift
      f.entry.y+=lift
      f.step.y+=lift
      f.from.multiply(pitch)
      f.heading.multiply(pitch)
    }
    // With a hand target, move the legs instead of displacing the held object.
    if(m.weapon||m.carrying||m.handling||m.clamber||m.vault!==null){
      p.translations[1]=y
      forwardKinematics(p,world)
      for(const [i,f] of feet.entries()){
        const j=f.joint
        const ankle=point.fromArray(world.translations,3*j)
        ankle.y+=gaps[i]-soleHeight(i)
        placeFoot(p,f.sign,ankle.toArray(),rotation.fromArray(world.rotations,4*j),1,
          new Vector3().fromArray(world.translations,3*rig.parents[j]).toArray())
      }
    }
    return adapt
  }
  function restToe(p:Pose,bone:string|number,weight:number){
    const k=4*(typeof bone==='string'?rig.index(bone):bone)
    rotation.fromArray(p.rotations,k).slerp(counter,weight).toArray(p.rotations,k)
  }
  function seedStep(i:number,x:number,z:number,yaw:number,planted:boolean){
    feet[i].contact.seed([x,0,z],yaw,planted)
  }
  function land(p:Pose,m:Motor,index=p.curves[0]>p.curves[1]?0:1){
    sample(p)
    const f=feet[index]
    const a=f.target.fromArray(world.translations,3*f.joint)
    const c=Math.cos(m.yaw),s=Math.sin(m.yaw)
    seedStep(index,m.x+c*a.x+s*a.z,m.z-s*a.x+c*a.z,m.yaw,true)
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
  function fit(p:Pose,m:Motor,contact:Float32Array,adapt:number,width:number,crouch:number,stride:Stride,cut:number,pivoting:number,recoveryLift=0){
    settle=clamp(settle+(m.handling?.12:-.065),0,1)
    if(m.handling<0&&!placing){
      // Finish the swing first. Transfer weight before gathering the support foot.
      support=feet[0].target.y<feet[1].target.y?0:1
      for(const f of feet)f.entry.copy(f.target)
    }
    placing=m.handling<0
    const steps=stairs(m.x,m.z)
    const blend=stairBlend(m)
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
    // Keep the contact and take poses in their own frames.
    const speed=Math.hypot(m.vx,m.vz)
    const straight=Math.abs(stride.x)<.01&&!steps&&!settle&&!width&&m.runningJump<0
    const forward=straight&&stride.z>0
    const backward=straight&&stride.z<0
    const along=m.vz*c+m.vx*s
    const across=m.vx*c-m.vz*s
    // The authored walks pivot around heel and ball. Locking the ankle
    // instead would drag the planted point across the floor.
    const authored=stride.style&&!blend&&!nearTerrain(m)
    const free=authored&&!adapt&&!width&&!settle&&!cut&&!m.weapon&&!m.cover&&m.runningJump<0&&Math.abs(m.yawRate)<.1
    if(!free||stride.role!=='idle')gather=0
    else if(previous==='gait'){
      gatherSteps(m,stride,c,s)
      gather=1
    }else if(gather)gather=gather<48?gather+1:0
    if(!free||stride.role!=='gait')launch=0
    else if(previous==='idle'){
      launch=1
      support=contact[0]>contact[1]?0:1
    }else if(launch)launch=launch<16?launch+1:0
    if(launch===1)for(const f of feet)f.release=0
    for(const f of feet)f.leavingRest=!!free&&stride.role==='gait'&&(launch===1||f.leavingRest)
    previous=free?stride.role:undefined
    if(gather){
      const transfer=Math.sin(Math.PI*gather/17)
      const shift=feet[support].sign*(shoe.pitch?.035:.05)
      const load=smoothstep(gather,0,11)*(1-smoothstep(gather,29,48))
      const balance=shift*(1-2*smoothstep(gather,7,27))
      p.translations[0]=MathUtils.lerp(p.translations[0],balance,load)
      if(gather<=34)p.translations[1]-=.022*transfer**2
    }
    const lockAmount=authored?Math.max(adapt,width,settle,pivoting,cut,
      smoothstep(Math.hypot(along-stride.z,across),.01,.32),smoothstep(Math.abs(m.yawRate),0,.5)):1
    const yaw=forward&&along>.3?Math.atan2(across,along):0
    steer+=.22*(clamp(yaw,-.35,.35)-steer)
    stretch+=.18*((forward&&!free?clamp(speed/stride.z,.78,1.1):1)-stretch)
    // Step out before a diagonal backpedal plant so the hips can travel
    // sideways through stance without dragging the ankle across the midline.
    lead+=.22*((backward?clamp(across*.18,-.26,.26):0)-lead)
    const warp=Math.min(1,(Math.abs(steer)+Math.abs(stretch-1))*8)
    if(width){
      if(!side){
        swing=-1
        for(const f of feet){
          const a=f.target.fromArray(world.translations,3*f.joint)
          const {planted,anchor:[x,,z]}=f.contact.state
          if(planted&&Math.hypot(x-m.x,z-m.z)<.4)f.step.set(x,shoe.height,z)
          else f.step.set(m.x+c*a.x+s*a.z,shoe.height,m.z-s*a.x+c*a.z)
        }
      }
      shuffle(m,c,s)
    }
    const leaving=width<side
    side=width
    const baseHeight=ground(m.x,m.z)
    // During a braking pivot the motor may stop mid-flight in the source run.
    // Transfer weight to the lower shoe while the other one comes through.
    const plant=pivoting*(1-smoothstep(speed,1,2.6))
    const low=Math.min(world.translations[3*feet[0].joint+1],world.translations[3*feet[1].joint+1])
    forwardKinematics(p,working)
    for(const [i,f] of feet.entries()){
      const a=f.target.fromArray(world.translations,3*f.joint)
      if(gather){
        const phase=clamp((gather-(i===support?18:0))/16,0,1)
        const carry=f.carry
        const t=MathUtils.lerp(smoothstep(phase,.16,.84),smoothstep(phase,0,1),carry)
        const lift=Math.sin(Math.PI*phase)
        const span=f.entry.distanceTo(f.step)
        a.lerpVectors(f.entry,f.step,t).addScaledVector(f.tangent,carry*phase*(1-phase)**2)
        seedStep(i,a.x,a.z,m.yaw,lift<.2)
        p.curves[i]=1-smoothstep(lift,0,.35)
        const x=a.x-m.x,z=a.z-m.z
        a.set(c*x-s*z,a.y+Math.min(.062,span*.28)*lift**2*(1-smoothstep(f.entry.y-shoe.height,0,.07)),s*x+c*z)
        f.orientation.copy(f.from).slerp(f.heading,t)
        restToe(p,f.pivot,t)
        const leg=supports[i]
        a.toArray(leg.target)
        point.fromArray(working.translations,3*leg.root).toArray(leg.hip)
        leg.reach=.853
        leg.weight=f.weight=1
        continue
      }
      if(warp>.001){
        const target=warpStride(a.toArray(),[f.sign*.1,0,0],{
          heading:0,yaw:steer,maxYaw:.35,scale:stretch,scaleRange:[.78,1.1]})
        a.fromArray(target)
      }
      a.x+=f.sign*Math.max(0,lead*f.sign)*smoothstep(-a.z,-.12,.25)
      a.x+=f.sign*.073*cut*smoothstep(a.y-rise,.074,.16)
      a.z*=1-.48*shorten
      // Keep a high recovery foot below the lowered hip during crouch entry.
      a.y=Math.min(a.y,Math.max(.16,p.translations[1]-.31-slopeOffset))
      if(placing){
        const phase=smoothstep(1+m.handling,i===support?.24:0,i===support?.48:.24)
        a.set(f.sign*.12,shoe.height,f.sign*.09).lerp(f.entry,1-phase)
        a.y+=.065*Math.sin(phase*Math.PI)
      }else if(settle){
        const drop=smoothstep(settle,0,1)
        a.z+=(f.sign*.09-a.z)*drop
        a.y+=(shoe.height-a.y)*drop
      }
      const x=m.x+c*a.x+s*a.z,z=m.z-s*a.x+c*a.z
      const signal=leaving?f.contact.state.planted:placing?false:approach?(i===1?m.handling>.97||m.handling<.72:progress===1):contact[i]
      const natural=new Quaternion().fromArray(world.rotations,4*f.joint)
      const toe=new Vector3(0,0,1).applyQuaternion(natural)
      const heading=Math.atan2(toe.x,toe.z)*(1-width)+steer
      // Commit the lock style on touchdown. Switching an existing brake plant
      // to a short leash in mid-stance can pull the shoe back in a single tick.
      if(!f.contact.state.planted)f.yielding=cut>.025||width>0||Math.abs(m.yawRate)>.5
      const compliant=!steps&&!settle&&!approach&&f.yielding
      // Begin the long backstep as soon as the shoe unloads. Waiting for
      // the normal release threshold leaves too little time for the swing.
      const {anchor,planted:stance,lock,weight,swivelDelta}=f.contact.update(
        [x,0,z],[m.x,0,m.z],m.yaw+heading,backward?contact[i]>=.8:signal,dt,
        compliant?[0,0,MathUtils.lerp(-.05,.13,smoothstep(-toe.y,-.32,-.05))]:undefined)
      let w=backward&&!stance?weight*weight*(2-weight):weight*(1-settle)
      let advance=0
      if(f.leavingRest){
        // Keep the original stance until the foot comes through. The walk
        // sample can be behind that stance when the crossfade finishes.
        // Let the ankle advance around the ball as this heel comes up.
        if(i===support)advance=point.fromArray(p.translations,3*f.pivot).applyQuaternion(incline).z-
          (world.translations[3*f.pivot+2]-world.translations[3*f.joint+2])
        const delta=(x-anchor[0])*s+(z-anchor[2])*c-advance
        if(stance)f.release=0
        else{
          if(delta>(i===support?-.025:-.18)||f.release)f.release=Math.min(1,f.release+dt/.14)
          w=Math.max(lock,1-smoothstep(f.release,0,1))
        }
        if(!w)f.leavingRest=false
      }else w*=lockAmount
      if(approach){
        if(i===0)a.z+=(.09-a.z)*progress
        const phase=i===0?progress:Math.min(1,Math.max(0,(.98-m.handling)/.26))
        const stride=phase*phase*(3-2*phase)
        w=i===0?0:1-stride
        a.y+=(shoe.height+.106*Math.sin(Math.PI*stride)-a.y)*settle
      }
      const dx=(anchor[0]+advance*s-x)*w,dz=(anchor[2]+advance*c-z)*w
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
        a.y+=(shoe.height+.075*Math.sin(Math.PI*t)**2-a.y)*width
        p.curves[i]+=((1-smoothstep(Math.min(t,1-t),0,.3))-p.curves[i])*width
        if(width===1)seedStep(i,wx,wz,m.yaw,i!==swing||tick>=8)
      }
      // A straight stride would sweep the extended leg across the turn.
      // Gather both shoes under the hips, allowing the sole to swivel and slip.
      if(pivoting>0){
        const gatherWeight=pivoting*(1-w)
        const along=a.z-p.translations[2]
        const side=a.x-p.translations[0]
        const gather=(.22*Math.tanh(along/.29)-along)*gatherWeight
        const widen=(f.sign*.155-side)*gatherWeight*.64
        a.z+=gather;a.x+=widen
        wx+=s*gather+c*widen;wz+=c*gather-s*widen
      }
      // A stale lock can drag a knee across the opposite leg. Preserve
      // deliberate crossover already present in the authored stride.
      const edge=stride.style?Math.min(.042,world.translations[3*f.joint]*f.sign):.042
      if(!steps&&a.x*f.sign<edge){
        const correction=edge*f.sign-a.x
        a.x+=correction;wx+=c*correction;wz-=s*correction
        f.fitGround=1
      }
      // Leave room for the toe when the uphill shoe lands near a riser.
      if(blend&&m.vz<0&&wz>platform.end&&wz<stairBottom){
        const t=(wz-platform.end)%platform.tread
        const shift=.06*smoothstep(t,.08,.2)*(1-smoothstep(t,.2,.42))*smoothstep(-m.vz,0,.8)
        wz+=shift;a.z+=c*shift;a.x-=s*shift
      }
      // A fast recovering shoe needs space to pass the support leg before
      // touchdown. Use the animated foot speed, independent of the prop.
      const passing=forward&&along>1.8&&!stance?smoothstep((wz-f.lastZ)/dt,1.6,5):0
      f.clearance=clamp(passing,f.clearance-.25,f.clearance+.25)
      f.advance=clamp(smoothstep(f.lastZ-wz,.001,.03),f.advance-.16,f.advance+.25)
      f.lastZ=wz
      const leg=supports[i]
      leg.weight=0
      // A descending shoe must clear the upper tread until its heel passes the edge.
      const heelZ=wz-.052*c
      const probe=steps||blend>0&&m.z<platform.end
      let heel=probe?Math.max(ground(wx-.052*s,heelZ),ground(wx+.17*s,wz+.17*c)):0
      // The shortening stride can take the heel just past the lip and back.
      if(steps&&heelZ>=platform.end&&heelZ<platform.end+.04){
        heel=Math.max(heel,platform.height*(1-smoothstep(heelZ,platform.end,platform.end+.04)/platform.steps))
      }
      const {height:terrain,level,normal,uneven}=sampleGround(probe?(x,z)=>Math.max(heel,ground(x,z)):ground,wx,wz,{
        baseHeight,yaw:m.yaw,radius:.075,maxOffset:.24,maxDifference:.105,
        // Ease down the riser at a walk, lifting faster to clear upward steps.
        slew:steps?{previous:f.level,origin:m.y,rise:2.4,drop:2.4-1.68*shorten,snap:.31,dt}:undefined
      })
      f.level=level
      // Let toe-off and recovery follow the captured arc, even on a hill.
      const nearGround=1-smoothstep(a.y-rise,.11,.3)
      const first=launch&&i!==support?Math.sin(Math.PI*launch/16)**2:0
      const lift=Math.max(0,recoveryLift*f.sign)*(1-w)
      const fit=Math.max(f.clearance,blend,warp,smoothstep(Math.abs(lead),.001,.1),width,adapt,lift,smoothstep(shorten,0,.45),settle,uneven?nearGround:0)
      f.fitGround=clamp(fit,f.fitGround-.12,f.fitGround+.18)
      // The backstep target already includes the release curve. Blending
      // it a second time lets the toe scrape the floor as the leg swings.
      f.weight=backward?1:Math.max(f.fitGround,w,first)
      if(!f.weight){f.roll=f.flat=0;continue}
      f.orientation.setFromUnitVectors(up,point.fromArray(normal))
      // Retain heel lift at toe-off and toe lift at heel strike.
      // Keep a heel strike or toe roll already supported by the floor.
      const supported=steps||uneven?0:(1-smoothstep(Math.abs(soleHeight(i)),.002,.025))*(1-Math.max(adapt,width,settle,pivoting,blend))
      const flat=steps?1:placing?1-smoothstep(a.y-rise,.09,.16):m.handling?settle:clamp((.16+rise-a.y)/.07,0,1)*w*(1-supported)
      // Keep the toe heading when levelling the sole. Fading the correction
      // avoids twisting the ankle on the frame when a stance ends.
      f.orientation.multiply(new Quaternion().setFromAxisAngle(up,heading+clamp(swivelDelta,-.43,.43)*w*(1-width)))
      f.orientation.multiply(incline)
      f.flat=clamp(Math.max(blend,flat+(1-flat)*width),f.flat-.18,f.flat+.18)
      const levelWeight=1-(1-f.flat)*(1-pivoting*smoothstep(.25+rise-a.y,0,.16))
      f.orientation.slerp(natural,1-levelWeight)
      const floorY=terrain+shoe.height
      const pivotSupport=plant*(1-smoothstep(world.translations[3*f.joint+1]-low,0,.055))
      a.y=Math.max(floorY,a.y+terrain*nearGround+(steps?(slopeOffset*(1-nearGround)):0))
      if(!approach&&!steps)a.y+=(floorY-a.y)*Math.max(flat,pivotSupport)*(1-width)
      // Roll around the ball of the trailing shoe, keeping the toe pad flat.
      const travelWeight=smoothstep(m.vz*c+m.vx*s,.04,.44)*(1-width)*(1-settle)
      const behind=smoothstep(p.translations[2]-a.z,0,.21)
      const pushOff=Math.max(0,-recoveryLift*f.sign)*smoothstep(-a.z,.02,.19)
      const roll=steps?0:Math.max(.52*pushOff,crouch*travelWeight*behind*lock)
      f.roll=clamp(roll,f.roll-.12,f.roll+.12)
      restToe(p,f.pivot,Math.max(levelWeight*f.weight,f.roll))
      if(f.roll>0){
        const rolled=pivotContact(p,f.joint,f.pivot,a.toArray(),f.orientation.toArray(),[1,0,0],.85*f.roll,
          {scale:world.scales[3*f.joint]})
        a.fromArray(rolled.position)
        f.orientation.fromArray(rolled.rotation)
      }
      a.y+=.085*lift+.039*f.clearance*(1-w)+.032*first
      if(backward&&!stance)a.y+=.024*(1-smoothstep(contact[i],.2,1))
      a.toArray(leg.target)
      // Preserve the extension the animator used on the source limb.
      const hip=point.fromArray(world.translations,3*leg.root)
      const extension=hip.distanceTo(referenceAnkle.fromArray(world.translations,3*f.joint))
      leg.reach=MathUtils.lerp(.834,clamp(extension,.834,.8555),supported)
      if(stance||width){
        point.fromArray(working.translations,3*leg.root).toArray(leg.hip)
        // Fitting the sole early does not put weight on it before touchdown.
        const entry=blend*(1-smoothstep(m.z,stairTop,platform.end))
        leg.weight=MathUtils.lerp(f.weight,w,entry)
      }
    }
    // Reach the downhill shoe promptly, then ease up as it leaves the ramp.
    const next=pelvisOffset(supports,offset,dt,pelvis)
    offset=next>offset&&onRamp(m)?MathUtils.lerp(offset,next,.3):next
    p.translations[1]+=offset
    for(const [i,f] of feet.entries())if(f.weight){
      const leg=supports[i]
      point.fromArray(working.translations,3*leg.root).toArray(leg.hip)
      leg.hip[1]+=offset
      const end=Math.min(.856,leg.reach+.017)
      const ankle=softenReach(leg.hip,leg.target,end,end-leg.reach)
      f.target.fromArray(ankle)
      const source=(joint:number)=>point.fromArray(world.translations,3*joint).toArray()
      const pole=transportPole(source(leg.root),source(rig.parents[f.joint]),source(f.joint),ankle,[.15*f.sign,.55,1.2])
      placeFoot(p,f.sign,ankle,f.orientation,f.weight,pole)
    }
  }
  // Final sole clearance after landing and upper-body pose constraints.
  // Samples follow the heel, ball and toe geometry of this runner.
  const referenceAnkle=new Vector3(),point=new Vector3(),rotation=new Quaternion()
  function soleHeight(i:number){return supportContact(world,probes[i]).distance}
  function clearFloor(p:Pose,m:Motor,floor=m.grounded?m.y:0){
    if(!m.grounded&&stairs(m.x,m.z))return
    const blend=stairBlend(m)
    forwardKinematics(p,world)
    if(m.grounded&&(blend||nearTerrain(m))){
      const c=Math.cos(m.yaw),s=Math.sin(m.yaw)
      const rise=platform.height/platform.steps*smoothstep(-m.vz,0,.8)
      for(const f of feet){
        let depth=0
        for(const [joint,y,along] of shoe.shape){
          const j=f.joint+joint
          rotation.fromArray(world.rotations,4*j)
          point.set(0,y,along).applyQuaternion(rotation).add(f.target.fromArray(world.translations,3*j))
          const x=m.x+c*point.x+s*point.z,z=m.z-s*point.x+c*point.z
          // Lift only the advancing shoe as it approaches each riser.
          const edge=Math.min(bottomRiser,platform.end+Math.floor((z-platform.end)/platform.tread)*platform.tread)
          const distance=Math.max(z-edge,platform.left-x,x-platform.right)
          const height=ground(x,z)+(blend&&edge>=platform.end&&z>edge?rise*(1-smoothstep(distance,0,.4))*f.advance:0)
          depth=Math.max(depth,height-m.y-point.y)
        }
        f.depth=depth
      }
      // Transfer the whole-body lift to the legs on the flat approach.
      const lift=blend?(1-blend)*Math.max(feet[0].depth,feet[1].depth):0
      p.translations[1]+=lift
      for(const f of feet){
        if(f.depth-lift>.001){
          const j=f.joint,t=world.translations,i=j*3
          const knee=rig.parents[j]
          const source=(joint:number)=>point.fromArray(t,3*joint).toArray()
          const pole=blend?transportPole(source(rig.parents[knee]),source(knee),source(j),
            [t[i],t[i+1]+f.depth-lift,t[i+2]],[.15*f.sign,.55,1.2]):source(knee)
          placeFoot(p,f.sign,[t[i],t[i+1]+f.depth,t[i+2]],rotation.fromArray(world.rotations,j*4),1,
            [pole[0],pole[1]+lift,pole[2]])
        }
      }
      return
    }
    const low=Math.min(soleHeight(0),soleHeight(1))
    p.translations[1]+=Math.max(0,floor-m.y-low)
  }
  function clearSwing(p:Pose,sign:1|-1,height:number,weight:number){
    forwardKinematics(p,world)
    const ankle=feet[sign===1?0:1].joint,i=ankle*3,t=world.translations
    const raise=height-soleHeight(sign===1?0:1)
    if(raise>0)placeFoot(p,sign,[t[i],t[i+1]+raise,t[i+2]],rotation.fromArray(world.rotations,ankle*4),weight,[.15*sign,.5,1])
  }
  function planted(i:number){
    const state=feet[i].contact.state
    return state.planted&&state.weight>.8
  }
  return {get shoe(){return shoe},incline,get probes(){return probes},change,dress,restToe,sample,land,seedStep,fit,clearFloor,clearSwing,reset,planted}
}
