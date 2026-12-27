import {Quaternion,Vector3} from 'three'
import {createPose,forwardKinematics,type Pose,type Vec3} from '@bungine/renderer/animation'
import {createLimbSolver} from '@bungine/renderer/animation/ik'
import {fingers,rig,sides} from './rig.ts'
import {crateGrip} from './motor.ts'

const world=createPose(rig),axisX=new Vector3(1,0,0),axisZ=new Vector3(0,0,1)
const q=new Quaternion(),r=new Quaternion()
function rotate(p:Pose,name:string,angle:number,axis=axisX){
  const j=4*rig.index(name)
  q.fromArray(p.rotations,j).multiply(r.setFromAxisAngle(axis,angle)).toArray(p.rotations,j)
}

// Positive lateral acceleration is toward the runner's left (+X).
export function bank(p:Pose,angle:number){
  rotate(p,'Hips',-.4*angle,axisZ)
  for(const joint of ['Spine1','Spine2','Chest'])rotate(p,joint,-.2*angle,axisZ)
  rotate(p,'Neck1',.32*angle,axisZ)
  rotate(p,'Neck2',.4*angle,axisZ)
}

// The eyes lead a change of direction, then the chest follows the hips.
const axisY=new Vector3(0,1,0)
export function anticipate(p:Pose,turn:number,lookDown:number){
  rotate(p,'Spine2',turn*.12,axisY)
  rotate(p,'Chest',turn*.22,axisY)
  rotate(p,'Neck1',turn*.16,axisY)
  rotate(p,'Neck2',turn*.24,axisY)
  rotate(p,'Head',turn*.26,axisY)
  rotate(p,'Neck2',lookDown*.5)
  rotate(p,'Head',lookDown*.5)
}

const forward=new Vector3()
export function settleGaze(p:Pose){
  forwardKinematics(p,world)
  q.fromArray(world.rotations,4*rig.index('Head'))
  forward.copy(axisZ).applyQuaternion(q)
  // Leave downward looks alone and retain a little of the original head bob.
  const elevation=Math.asin(Math.max(-1,Math.min(1,forward.y)))
  const down=Math.min(.49,.88*Math.max(0,elevation+.105))
  rotate(p,'Neck1',.2*down)
  rotate(p,'Neck2',.4*down)
  rotate(p,'Head',.4*down)
}
const solve=createLimbSolver(rig)

export function lean(p:Pose,angle:number){
  rotate(p,'Hips',angle*.42)
  for(const name of ['Spine1','Spine2','Chest'])rotate(p,name,angle*.58/3)
  rotate(p,'Neck1',-.42*Math.min(angle,1.1))
  rotate(p,'Neck2',-.32*Math.min(angle,1.1))
}
export function placeFoot(p:Pose,s:1|-1,ankle:Vec3,orientation:Quaternion,weight=1,pole?:Vec3){
  const side=s===1?'Left':'Right'
  solve(p,[side+'Leg',side+'Shin',side+'Foot'],ankle,{pole,weight,orientation:orientation.toArray()})
}

export function reach(p:Pose,s:1|-1,target:Vec3,weight:number,grip?:'rail'|'crate',angle=0){
  const side=s===1?'Left':'Right'
  if(grip==='rail'){
    // Keep a small bend as the wrist reaches the rail. A fully straight
    // arm otherwise snaps into flexion as soon as the target is reachable.
    forwardKinematics(p,world)
    const j=rig.index(side+'Arm')*3,t=world.translations
    const dx=target[0]-t[j],dy=target[1]-t[j+1],dz=target[2]-t[j+2]
    const length=Math.hypot(dx,dy,dz)
    const soft=Math.max(0,.052-Math.abs(.555-length))
    const scale=(Math.min(.555,length)-soft*soft/.208)/Math.max(length,1e-6)
    target=[t[j]+dx*scale,t[j+1]+dy*scale,t[j+2]+dz*scale]
  }
  const orientation=new Quaternion().setFromAxisAngle(axisZ,-s*Math.PI/2)
  if(grip==='rail')orientation.setFromAxisAngle(new Vector3(0,1,0),-s*Math.PI/2)
    .premultiply(new Quaternion().setFromAxisAngle(axisX,.125))
  else if(grip==='crate')orientation.premultiply(new Quaternion().setFromAxisAngle(axisX,-angle))
  solve(p,[side+'Arm',side+'ForeArm',side+'Hand'],target,{
    pole:[.41*s,grip==='crate'?.29:.22,-.24],weight,orientation:grip?orientation.toArray():undefined
  })
}

export function hold(p:Pose,box:Vec3,grip:number){
  const angle=.63+.92*Math.min(1,box[1]/.76)
  for(const side of sides){
    const s=side==='Left'?1:-1
    reach(p,s,[box[0]+s*(crateGrip.x+.038),box[1]+crateGrip.y+.085*Math.cos(angle),box[2]+crateGrip.z-.085*Math.sin(angle)],grip,'crate',angle)
  }
  fingers(p,.16+.84*grip)
}
