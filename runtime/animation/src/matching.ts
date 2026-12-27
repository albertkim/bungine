import type {Clip} from './clip.ts'
import {createPose,type Pose} from './core.ts'
import {createScorer,weight} from './scoring.ts'
import {forwardKinematics} from './rig.ts'

/** Use the same skeleton, coordinate frame and feature order for every sample and query. */
export type MotionQuery={pose:Pose,trajectory:ArrayLike<number>,velocity:ArrayLike<number>}
export type MotionSample=MotionQuery & {clip:Clip,time:number}
export type MotionWeights={pose?:number,trajectory?:number,velocity?:number}
export type MotionDatabaseOptions={
  bones?:readonly (string|number)[]
  weights?:MotionWeights
  /** Relative to positions within the pose cost. Zero (default) omits rotation features. */
  rotationWeight?:number
}
export type MotionMatch={clip:Clip,time:number,index:number,cost:number}
export type MotionDatabase={
  readonly size:number
  search(query:MotionQuery,weights?:MotionWeights):MotionMatch
}

// A full rotation basis gives equal distances around all axes and is identical for q and -q.
function packRotation(out:Float32Array,i:number,q:Float32Array,r:number){
  const x=q[r],y=q[r+1],z=q[r+2],w=q[r+3],s=2/(x*x+y*y+z*z+w*w)
  out[i]=1-s*(y*y+z*z)
  out[i+1]=s*(x*y-z*w)
  out[i+2]=s*(x*z+y*w)
  out[i+3]=s*(x*y+z*w)
  out[i+4]=1-s*(x*x+z*z)
  out[i+5]=s*(y*z-x*w)
  out[i+6]=s*(x*z-y*w)
  out[i+7]=s*(y*z+x*w)
  out[i+8]=1-s*(x*x+y*y)
}

/** Snapshot model-space positions and optional orientations plus caller-defined trajectory and velocity.
 * Search weights override individual database weights. Equal costs favour the first sample. */
export function createMotionDatabase(samples:readonly MotionSample[],options:MotionDatabaseOptions={}):MotionDatabase{
  if(!samples.length)throw new RangeError('Motion database needs at least one sample')
  const first=samples[0],skeleton=first.pose.skeleton
  const bones=(options.bones??skeleton.names).map(bone=>{
    const index=typeof bone==='number'?bone:skeleton.index(bone)
    if(!Number.isInteger(index)||index<0||index>=skeleton.names.length)throw new RangeError('Invalid motion bone '+bone)
    return index
  })
  const rotationWeight=weight(options.rotationWeight??0)
  const positionEnd=bones.length*3,poseEnd=positionEnd+(rotationWeight?bones.length*9:0)
  const velocityStart=poseEnd+first.trajectory.length,stride=velocityStart+first.velocity.length
  if(!stride)throw new RangeError('Motion database needs at least one feature')
  const model=bones.length?createPose(skeleton):null
  const data=new Float32Array(samples.length*stride),query=new Float32Array(stride)
  function pack(out:Float32Array,row:number,{pose,trajectory,velocity}:MotionQuery){
    if(pose.skeleton!==skeleton)throw new Error('Motion pose skeleton mismatch')
    if(trajectory.length!==velocityStart-poseEnd||velocity.length!==stride-velocityStart)throw new RangeError('Motion feature length mismatch')
    if(model){
      const {translations,rotations}=forwardKinematics(pose,model)
      for(let i=0;i<bones.length;i++){
        const bone=bones[i],t=bone*3,j=row+i*3
        out[j]=translations[t]
        out[j+1]=translations[t+1]
        out[j+2]=translations[t+2]
        if(rotationWeight)packRotation(out,row+positionEnd+i*9,rotations,bone*4)
      }
    }
    out.set(trajectory,row+poseEnd)
    out.set(velocity,row+velocityStart)
    for(let i=row;i<row+stride;i++)if(!Number.isFinite(out[i]))throw new RangeError('Invalid motion feature or bone rotation')
  }
  const frames=samples.map((sample,index)=>{
    const {clip,time}=sample
    if(!Number.isFinite(time)||time<0||time>clip.duration)throw new RangeError('Motion sample time outside clip')
    pack(data,index*stride,sample)
    return {clip,time}
  })
  const scorer=createScorer(data,stride,[
    {name:'trajectory',start:poseEnd,end:velocityStart},
    {name:'velocity',start:velocityStart,end:stride},
    {name:'pose',start:0,end:positionEnd},
    {name:'rotation',start:positionEnd,end:poseEnd},
  ])
  const poseWeight=weight(options.weights?.pose)
  const trajectoryWeight=weight(options.weights?.trajectory)
  const velocityWeight=weight(options.weights?.velocity)
  const applied={pose:0,rotation:0,trajectory:0,velocity:0}
  return {
    size:frames.length,
    search(input,weights){
      pack(query,0,input)
      applied.pose=weights?.pose??poseWeight
      applied.rotation=applied.pose*rotationWeight
      applied.trajectory=weights?.trajectory??trajectoryWeight
      applied.velocity=weights?.velocity??velocityWeight
      const {index,cost}=scorer.search(query,applied)!
      return {...frames[index],index,cost}
    },
  }
}

export {loadMotionDatabase} from './database.ts'
export type {MotionSelection,SearchSettings} from './database.ts'
export type {MotionSchema,MotionInput,TrajectoryPoint} from './features.ts'
