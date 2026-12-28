import {Quaternion,Vector3,MathUtils} from 'three'
import {createPose,forwardKinematics,type Pose,type Vec3} from '@bungine/renderer/animation'
import {createLimbSolver} from '@bungine/renderer/animation/ik'
import {createInteraction,type InteractionTransform} from '@bungine/renderer/animation/interactions'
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
  rotate(p,'Spine1',turn*.085,axisY)
  rotate(p,'Spine2',turn*.16,axisY)
  rotate(p,'Chest',turn*.22,axisY)
  rotate(p,'Neck1',turn*.16,axisY)
  rotate(p,'Neck2',turn*.24,axisY)
  rotate(p,'Head',turn*.26,axisY)
  rotate(p,'Neck2',lookDown*.5)
  rotate(p,'Head',lookDown*.5)
}

const forward=new Vector3()
export function settleGaze(p:Pose,weight=1){
  forwardKinematics(p,world)
  q.fromArray(world.rotations,4*rig.index('Head'))
  forward.copy(axisZ).applyQuaternion(q)
  // Leave downward looks alone and retain a little of the original head bob.
  const elevation=Math.asin(Math.max(-1,Math.min(1,forward.y)))
  const down=weight*Math.min(.49,.88*Math.max(0,elevation+.105))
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

// Keep the unloaded arms folded relative to the chest. A footstep must
// not redirect the elbows or swing a hand into the knee.
export function tuckArm(p:Pose,s:1|-1,weight:number){
  const side=s===1?'Left':'Right'
  function bend(joint:string,y:number,z:number,x=0){
    const j=rig.index(side+joint)*4
    const target=r.setFromAxisAngle(axisY,-s*y).multiply(q.setFromAxisAngle(axisZ,-s*z))
    target.premultiply(q.setFromAxisAngle(axisX,x))
    q.fromArray(p.rotations,j).slerp(target,weight).toArray(p.rotations,j)
  }
  bend('Shoulder',.36,.04)
  bend('Arm',.46,.85,-.98)
  bend('ForeArm',1.62,0,-.72)
  bend('Hand',0,0)
}

export function reach(p:Pose,s:1|-1,target:Vec3,weight:number){
  const side=s===1?'Left':'Right'
  solve(p,[side+'Arm',side+'ForeArm',side+'Hand'],target,{pole:[.41*s,.22,-.24],weight})
}

const hands=sides.map(side=>{
  const s=side==='Left'?1:-1
  const hand=createInteraction(rig,[side+'Arm',side+'ForeArm',side+'Hand'])
  const rail=q.setFromAxisAngle(axisY,-s*2.12).toArray()
  return {s,hand,rail}
})

export type ObserveReach=(bone:string,solve:{target:Vec3,overflow:number,residual:number})=>void

export function plantHand(p:Pose,bar:number,height:number,weight:number,side:1|-1,release:number,observe?:ObserveReach){
  const prop:InteractionTransform={position:[0,height,bar],rotation:[0,0,0,1]}
  const {s,hand,rail}=hands[side===1?1:0]
  const result=hand.solve(p,prop,{position:[s*.39,.028+.35*(1-weight)+.52*release*weight,-.066-.09*release],rotation:rail},
    {pole:[.68*s,.22,-.24],weight,maxReach:.555,softZone:.05})
  if(weight===1&&!release)observe?.(s===1?'LeftHand':'RightHand',result)
  // As pressure comes off the palm, let the wrist follow the forearm.
  const i=4*rig.index(s===1?'LeftHand':'RightHand')
  q.fromArray(p.rotations,i).slerp(r.identity(),MathUtils.smoothstep(release,0,.52)*weight).toArray(p.rotations,i)
}

export function hold(p:Pose,box:InteractionTransform,grip:number,lift:number,observe?:ObserveReach){
  const angle=.63+.92*Math.min(1,box.position[1]/.76)
  for(const {s,hand} of hands){
    // Reach down around the case, then draw the shoulders back as it rises.
    const shoulder=s===1?'LeftShoulder':'RightShoulder'
    rotate(p,shoulder,-s*grip*(.18-.125*lift),axisY)
    rotate(p,shoulder,s*grip*(.12*lift-.067),axisZ)
    const rotation=q.setFromAxisAngle(axisX,-angle).multiply(r.setFromAxisAngle(axisZ,-s*Math.PI/2)).toArray()
    const result=hand.solve(p,box,{position:[s*crateGrip.x,crateGrip.y,crateGrip.z],rotation,palm:[s*.085,-.038,0]},
      {pole:[.41*s,.29,-.24],weight:grip})
    if(grip===1)observe?.(s===1?'LeftHand':'RightHand',result)
  }
  fingers(p,.16+.84*grip)
}
