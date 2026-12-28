import {copyPose,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {supportContact,pivotContact} from '@bungine/renderer/animation/ik'
import {MathUtils,Quaternion,Vector3} from 'three'
import {dt,forecast,ground,type Motor,type MotorInput} from './motor.ts'
import {rig} from './rig.ts'
import {bank,placeFoot} from './posture.ts'
import {footwear,type createFeet} from './feet.ts'

const {clamp,lerp,smoothstep}=MathUtils
const up=new Vector3(0,1,0),right=new Vector3(1,0,0)
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))

// Short, planted steps on the training floor. An input change redirects the
// next landing. It never runs a previous foot trajectory backwards.
export function createFootwork(feet:ReturnType<typeof createFeet>){
  const model=createPose(rig),exit=createPose(rig),q=new Quaternion(),next=new Quaternion()
  let remaining=0,landing=0,entry=0
  const shoes=[1,-1].map(sign=>({
    sign:sign as 1|-1,point:new Vector3(),goal:new Vector3(),orientation:new Quaternion(),ankle:new Quaternion(),toe:new Quaternion(),yaw:0,angle:0
  }))
  const from=new Vector3(),to=new Vector3()
  let active=false,swing=-1,last=-1,tick=0,load=0,duration=0,heading=0
  let shift=0,depth=0,height=0,vx=0,vz=0,vy=0
  function reset(){
    remaining=0
    active=false
    swing=last=-1
    tick=shift=depth=vx=vz=vy=0
  }
  function fit(p:Pose,prior:Pose,m:Motor,input:MotorInput,crouch:number){
    const {shoe,incline,probes}=feet
    const rise=shoe.height-footwear.trainers.height
    const speed=Math.hypot(m.vx,m.vz)
    const onFloor=m.grounded&&m.y===0&&ground(m.x,m.z)===0&&
      (m.x>8.7||m.z< -6.65&&m.x> -2.2)
    if(!onFloor||(!m.weapon&&!m.cover)||speed>2.15||!active&&speed>1.85){
      if(active){
        reset()
        copyPose(prior,exit)
        remaining=12
      }
      return false
    }
    const c=Math.cos(m.yaw),s=Math.sin(m.yaw)
    if(!active){
      forwardKinematics(prior,model)
      entry=speed>.35?1:0
      let highest=.012
      for(const [i,f] of shoes.entries()){
        const j=rig.index(i?'RightFoot':'LeftFoot')
        f.ankle.fromArray(model.rotations,j*4)
        f.toe.fromArray(prior.rotations,(j+1)*4)
        f.point.fromArray(model.translations,j*3).applyAxisAngle(up,m.yaw).add(m)
        f.point.x-=m.vx*dt
        f.point.z-=m.vz*dt
        // A high ankle can still be supporting the runner on the toe.
        const gap=supportContact(model,probes[i]).distance
        f.point.y=Math.max(0,gap)
        if(gap>highest){highest=gap;swing=i}
        f.yaw=m.yaw+.13*f.sign
      }
      if(swing>=0){
        tick=load=0
        duration=10
        from.copy(shoes[swing].point)
        to.copy(from).setY(0)
        heading=landing=m.yaw
      }
      for(const [i,f] of shoes.entries())if(i!==swing){
        // Store the flat landing under the incoming ball of the foot.
        if(entry){
          const toe=new Vector3().fromArray(prior.translations,3*rig.index(i?'RightToeBase':'LeftToeBase'))
          f.point.add(toe.clone().applyQuaternion(f.ankle).applyAxisAngle(up,m.yaw))
            .sub(toe.applyQuaternion(incline).applyAxisAngle(up,f.yaw))
        }
        f.point.y=0
      }
      remaining=0
      shift=prior.translations[0]
      depth=prior.translations[2]+.129*crouch
      height=prior.translations[1]
      active=true
    }
    const entering=smoothstep(entry,0,1)
    entry=Math.max(0,entry-.125)
    const guard=m.weapon==='sabre'
    const leading=guard?1:0
    const moving=smoothstep(speed,.1,1.55)
    const brace=m.cover?1:m.exchange?0:smoothstep(m.aim,0,.6)
    // Look ahead through the same acceleration and braking law as the motor.
    const sideways=Math.abs(m.vx*c-m.vz*s)>.42
    const ahead=forecast(m,{...input,interact:false,cover:false,jump:false,vault:false},sideways?13:18)
    const lateral=(ahead.x-m.x)*c-(ahead.z-m.z)*s
    const sideStep=Math.abs(lateral)>.18
    const across=Math.cos(ahead.yaw),along=Math.sin(ahead.yaw)
    for(const [i,f] of shoes.entries()){
      const front=i===leading
      const width=lerp(.132,m.cover?(i?.17:.18):.168,brace)+(.128-.06*brace)*smoothstep(Math.abs(lateral),.09,.34)
      const stagger=m.cover?(i?-.26:.225):front?(m.weapon==='sabre'?.315:.249):m.weapon==='sabre'?-.305:-.233
      const z=lerp(.115*f.sign,stagger,brace)*(1-.72*moving)
      f.goal.set(ahead.x+across*f.sign*width+along*z,0,ahead.z-along*f.sign*width+across*z)
      f.angle=ahead.yaw+f.sign*lerp(.13,m.cover?(i?.46:.19):front?.07:.51,brace)
    }
    if(swing<0){
      let best=.087
      for(const [i,f] of shoes.entries()){
        const distance=f.point.distanceTo(f.goal)
        const score=Math.max(distance,Math.abs(wrap(f.angle-f.yaw))*.24)
          +(sideStep&&f.sign*lateral>0?.14:0)+(i===leading&&brace&&last<0?.08:0)
          -(i===last?.08:0)
        if(score>best&&distance>.06){best=score;swing=i}
      }
      if(swing>=0){
        const f=shoes[swing]
        tick=0
        load=speed<.35?6:speed<.85?2:0
        duration=sideStep?11:speed>.8?13:15
        from.copy(f.point)
        heading=f.yaw
        landing=f.angle
        to.copy(f.goal)
      }
    }
    let arc=0
    if(swing>=0){
      tick++
      const f=shoes[swing]
      const t=clamp((tick-load)/duration,0,1)
      // Commit the foothold before touchdown so braking cannot drag the toe.
      if(t<.48)to.lerp(f.goal,.23*(1-smoothstep(t,0,.48)))
      const u=t*t*t*(10+t*(6*t-15))
      arc=Math.sin(Math.PI*t)**2
      f.point.lerpVectors(from,to,u)
      f.point.y+=arc*clamp(.046+.055*from.distanceTo(to),.045,.102)
      f.yaw=heading+wrap(landing-heading)*u
    }
    const local=shoes.map(f=>{
      const x=f.point.x-m.x,z=f.point.z-m.z
      return new Vector3(c*x-s*z,shoe.height+f.point.y,s*x+c*z)
    })
    // Weight travels ahead of the free foot and settles through flexed knees.
    const support=swing<0?null:local[1-swing]
    const bias=support?(1-.58*moving)*(1-smoothstep(tick-load,.56*duration,duration)):0
    const targetX=support?clamp(support.x*.88,-.14,.14)*bias:0
    const targetZ=support?clamp(support.z*.56,-.12,.12)*bias:0
    vx+=.081*(targetX-shift)-.49*vx
    vz+=.081*(targetZ-depth)-.49*vz
    shift+=vx;depth+=vz
    p.translations[0]=shift
    p.translations[2]=depth-.129*crouch
    bank(p,shift*.56)
    const low=m.cover?1-crouch:1
    const base=.991+rise-.37*crouch-(m.weapon==='sabre'?.1:.073)*brace*low
    const wanted=base-.058*moving*(1-crouch)-(swing<0?0:.026*(1-arc))
    vy+=.12*(wanted-height)-.58*vy
    height+=vy
    p.translations[1]=height
    for(const [i,f] of shoes.entries()){
      const planted=f.point.y<.003
      feet.seedStep(i,f.point.x,f.point.z,f.yaw,planted)
      p.curves[i]=Number(planted)
      const yaw=clamp(wrap(f.yaw-m.yaw),-.64,.64)
      const pivot=rig.index(i?'RightToeBase':'LeftToeBase')
      feet.restToe(p,pivot,1)
      q.fromArray(p.rotations,(pivot-3)*4).slerp(next.setFromAxisAngle(right,-.45),crouch).toArray(p.rotations,(pivot-3)*4)
      q.fromArray(p.rotations,(pivot-2)*4).slerp(next.setFromAxisAngle(right,.9),crouch).toArray(p.rotations,(pivot-2)*4)
      q.setFromAxisAngle(up,yaw).multiply(incline)
      const roll=crouch*smoothstep(-local[i].z,.1,.24)
      if(roll){
        const lifted=pivotContact(p,pivot-1,pivot,local[i].toArray(),q.toArray(),[1,0,0],.39*roll)
        local[i].fromArray(lifted.position)
        q.fromArray(lifted.rotation)
      }
      if(entering){
        q.slerp(f.ankle,entering)
        next.fromArray(p.rotations,pivot*4).slerp(f.toe,entering).toArray(p.rotations,pivot*4)
        // Roll down around the lowest sole probe as the incoming gait settles.
        const tip=next.premultiply(q)
        const ball=new Vector3().fromArray(p.translations,3*pivot).applyQuaternion(q)
        const low=Math.min(...shoe.shape.map(([child,y,z])=>
          new Vector3(0,y,z).applyQuaternion(child?tip:q).y+(child?ball.y:0)))
        if(planted){
          const flat=new Vector3().fromArray(p.translations,3*pivot).applyQuaternion(incline).applyAxisAngle(up,yaw)
          local[i].add(flat).sub(ball)
        }
        local[i].y=f.point.y-low
      }
      f.orientation.copy(q)
    }
    forwardKinematics(p,model)
    for(const [i,a] of local.entries()){
      const j=3*rig.index(i?'RightLeg':'LeftLeg'),h=model.translations
      const span=(h[j]-a.x)**2+(h[j+2]-a.z)**2
      p.translations[1]=Math.min(p.translations[1],height+a.y+Math.sqrt(Math.max(.26,(.837+.018*entering)**2-span))-h[j+1])
    }
    if(p.translations[1]<height){
      height=p.translations[1]
      vy=Math.min(0,vy)
    }
    for(const [i,f] of shoes.entries()){
      const yaw=clamp(wrap(f.yaw-m.yaw),-.64,.64)
      placeFoot(p,f.sign,local[i].toArray(),f.orientation,1,[.29*f.sign+.56*yaw-(i?.12:.33)*crouch,.49,1])
    }
    if(swing>=0&&tick>=load+duration){last=swing;swing=-1}
    return true
  }
  // Retain the last leg pose as the stride takes over. Torso and hands stay live.
  function release(p:Pose){
    if(!remaining)return
    const weight=smoothstep(--remaining/12,0,1)
    for(let i=0;i<3;i++)p.translations[i]=lerp(p.translations[i],exit.translations[i],weight)
    for(const f of shoes){
      const leg=rig.index(f.sign===1?'LeftLeg':'RightLeg')
      for(let j=leg;j<leg+4;j++){
        q.fromArray(p.rotations,4*j).slerp(next.fromArray(exit.rotations,4*j),weight).toArray(p.rotations,4*j)
      }
    }
  }
  function change(p:Pose){
    if(active)height=p.translations[1]
    if(remaining)copyPose(p,exit)
  }
  return {fit,reset,release,change}
}
