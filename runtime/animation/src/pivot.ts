import {checkOutput,interpolateRotation,type Pose} from './core.ts'
import {multiply,rotate} from './math.ts'
import type {Bone,Vec3} from './rig.ts'

/** Roll a model-space target about a direct child. Counter-rotate that child
 * in the local pose before IK. Axis is local, angle in radians, scale cumulative. */
export function pivotContact(pose:Pose,effector:Bone,pivot:Bone,position:Vec3,
  orientation:readonly [number,number,number,number],axis:Vec3,angle:number,
  {scale=1,restWeight=0}={}){
  const rig=pose.skeleton
  checkOutput(rig,pose)
  const parent=typeof effector==='number'?effector:rig.index(effector)
  const child=typeof pivot==='number'?pivot:rig.index(pivot)
  if(!(parent>=0&&rig.parents[child]===parent))throw Error('Pivot must be a direct child of the effector')
  const length=Math.hypot(...axis)
  if(!(length>0&&scale>0&&restWeight>=0&&restWeight<=1))throw new RangeError('Invalid pivot')
  const sin=Math.sin(angle/2)/length
  const delta=new Float32Array([axis[0]*sin,axis[1]*sin,axis[2]*sin,Math.cos(angle/2)])
  const rotation=new Float32Array(orientation)
  const offset=new Float32Array(6)
  rotate(offset,0,rotation,0,pose.translations,3*child)
  multiply(rotation,0,rotation,0,delta,0)
  rotate(offset,3,rotation,0,pose.translations,3*child)
  const target:Vec3=[
    position[0]+scale*(offset[0]-offset[3]),
    position[1]+scale*(offset[1]-offset[4]),
    position[2]+scale*(offset[2]-offset[5])
  ]
  const i=4*child,q=pose.rotations
  if(restWeight)interpolateRotation(q,i,q,i,rig.rest.rotations,i,restWeight)
  multiply(q,i,delta,0,q,i,true)
  const result:[number,number,number,number]=[rotation[0],rotation[1],rotation[2],rotation[3]]
  return {position:target,rotation:result}
}
