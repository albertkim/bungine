import {createContactLock,type ContactOptions} from './contacts.ts'
import {checkOutput,createPose,normalizeRotation,type Pose,type Skeleton} from './core.ts'
import {createLimbSolver,softenReach} from './ik.ts'
import {multiply,rotate} from './math.ts'
import {forwardKinematics,type Bone,type Vec3} from './rig.ts'

type Rotation=readonly [number,number,number,number]
export type InteractionTransform={position:Vec3,rotation:Rotation}
/** Desired tip orientation in prop space and the contact point in tip-local metres. */
export type InteractionSocket=InteractionTransform & {palm?:Vec3}
type ReachOptions={pole?:Vec3,maxReach?:number,softZone?:number,limits?:boolean}

function quaternion(q:Float32Array):Rotation{return [q[0],q[1],q[2],q[3]]}
function localPoint(frame:InteractionTransform,q:Float32Array,point:Vec3,v:Float32Array):Vec3{
  for(let i=0;i<3;i++)v[i]=point[i]-frame.position[i]
  rotate(v,0,q,0,v,0,true)
  return [v[0],v[1],v[2]]
}

/** Express a rigid world transform in the actor's model space. */
export function relativeTransform(actor:InteractionTransform,prop:InteractionTransform):InteractionTransform{
  const q=new Float32Array(actor.rotation),r=new Float32Array(prop.rotation)
  normalizeRotation(q,0)
  multiply(r,0,q,0,r,0,true)
  return {position:localPoint(actor,q,prop.position,new Float32Array(3)),rotation:quaternion(r)}
}

/** One per limb. Supply a model-space prop and prop-local socket each tick.
 * solve uses authored weights. update locks in prop space, so rigid motion
 * carries the contact without lag while confidence controls engagement. */
export function createInteraction(rig:Skeleton,chain:readonly [Bone,Bone,Bone],contact?:ContactOptions){
  const limb=createLimbSolver(rig,chain),model=createPose(rig)
  const lock=contact&&createContactLock(contact)
  const [root,mid,end]=chain.map(b=>typeof b==='string'?rig.index(b):b)
  if(!(root>=0&&rig.parents[mid]===root&&rig.parents[end]===mid))throw Error('Expected an IK chain')
  const q=new Float32Array(4),r=new Float32Array(4),v=new Float32Array(3)
  function apply(pose:Pose,prop:InteractionTransform,socket:InteractionSocket,
    options:ReachOptions & ({weight?:number}|{signal:number|boolean,dt:number})){
    checkOutput(rig,pose)
    forwardKinematics(pose,model)
    const t=model.translations,j=3*root
    const origin:Vec3=[t[j],t[j+1],t[j+2]]
    q.set(prop.rotation)
    normalizeRotation(q,0)
    let point=socket.position,weight
    if('signal' in options){
      if(!lock)throw Error('Tracking requires contact settings')
      const shoulder=localPoint(prop,q,origin,v)
      v.set([0,0,1])
      rotate(v,0,q,0,v,0,true)
      const state=lock.update(point,shoulder,Math.atan2(v[0],v[2]),options.signal,options.dt)
      if(state.lock)point=state.anchor
      weight=state.weight
    }else weight=options.weight??1
    r.set(socket.rotation)
    multiply(r,0,q,0,r,0)
    const orientation=quaternion(r)
    v.set(point)
    rotate(v,0,q,0,v,0)
    const contactPoint:[number,number,number]=[prop.position[0]+v[0],prop.position[1]+v[1],prop.position[2]+v[2]]
    const target:[number,number,number]=[...contactPoint]
    if(socket.palm){
      v.set(socket.palm)
      rotate(v,0,r,0,v,0)
      for(let i=0;i<3;i++)target[i]-=v[i]*model.scales[3*end]
    }
    const offsets=pose.translations
    const a=Math.hypot(...offsets.subarray(3*mid,3*mid+3))*model.scales[j]
    const b=Math.hypot(...offsets.subarray(3*end,3*end+3))*model.scales[3*mid]
    const min=Math.abs(a-b),max=Math.min(options.maxReach??a+b,a+b)
    const {softZone=0,pole}=options
    if(!(max>=min&&softZone>=0&&softZone<=max-min))throw new RangeError('Invalid interaction reach')
    const distance=Math.hypot(target[0]-origin[0],target[1]-origin[1],target[2]-origin[2])
    const overflow=Math.max(0,distance-max,min-distance)
    let goal:Vec3=target
    if(softZone)goal=softenReach(origin,target,max,softZone)
    else if(distance>max){
      const s=max/distance
      goal=[origin[0]+(target[0]-origin[0])*s,origin[1]+(target[1]-origin[1])*s,origin[2]+(target[2]-origin[2])*s]
    }
    // Shift contactPoint by any reach-softening delta so limb.contact tracks the exact softened palm target.
    const contactGoal:Vec3=[
      contactPoint[0]+goal[0]-target[0],
      contactPoint[1]+goal[1]-target[1],
      contactPoint[2]+goal[2]-target[2]
    ]
    const solved=limb.contact(pose,{position:contactGoal,rotation:orientation,offset:socket.palm},
      {pole,weight,limits:options.limits??false})
    return {target,orientation,weight,distance,overflow,residual:solved.positionError}
  }
  function solve(pose:Pose,prop:InteractionTransform,socket:InteractionSocket,options:ReachOptions & {weight?:number}={}){
    return apply(pose,prop,socket,options)
  }
  function update(pose:Pose,prop:InteractionTransform,socket:InteractionSocket,options:ReachOptions & {signal:number|boolean,dt:number}){
    return apply(pose,prop,socket,options)
  }
  return {solve,update,reset(){lock?.reset();limb.reset()}}
}
