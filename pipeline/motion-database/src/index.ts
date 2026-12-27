import {createAnimator,type Clip} from '../../../runtime/animation/src/clip.ts'
import {createPose,type Skeleton} from '../../../runtime/animation/src/core.ts'
import {clipSignature,compileFeatures,motionRange,rigSignature,
  type MotionHeader,type MotionSchema,type TrajectoryPoint} from '../../../runtime/animation/src/features.ts'
import {rotate} from '../../../runtime/animation/src/math.ts'

export type MotionSource={
  clip:Clip
  loop:boolean
  /** For in-place clips, return XYZ displacement and optional XZ facing relative to the frame at time, including any loop crossings. */
  travel?:(time:number,horizon:number)=>Omit<TrajectoryPoint,'horizon'>
}

const forward=new Float32Array([0,0,1])
function facingXZ(rotation:Float32Array){
  const direction=new Float32Array(3)
  rotate(direction,0,rotation,0,forward,0)
  if(Math.hypot(direction[0],direction[2])<1e-6)throw Error('Vertical root direction has no horizontal facing')
  return [direction[0],direction[2]]
}

/** Cook fixed-step feature rows in source order. Equal-cost matches prefer earlier rows. */
export function buildMotionDatabase(skeleton:Skeleton,schema:MotionSchema,sources:readonly MotionSource[],rate=30):Uint8Array<ArrayBuffer>{
  if(!sources.length)throw Error('Expected at least one motion source')
  if(!Number.isFinite(rate)||rate<=0)throw Error('Expected a positive finite motion sample rate')
  const {stride,pack}=compileFeatures(skeleton,schema)
  const {root,horizons=[]}=schema
  const animator=createAnimator(skeleton),names=new Set<string>()
  const clips:MotionHeader['clips']=[]
  const ranges=sources.map(({clip,loop,travel})=>{
    const {name,duration}=clip
    if(!name.trim()||names.has(name))throw Error('Missing or duplicate motion clip name: '+name)
    names.add(name)
    if(root!==undefined&&travel)throw Error('Cannot combine root motion and supplied travel for '+name)
    if(horizons.length&&root===undefined&&!travel)throw Error('Missing trajectory for '+name)
    const bound=animator.bind(clip)
    const steps=Math.ceil(duration*rate)
    const range=motionRange(schema,duration,loop,steps)
    clips.push({name,signature:clipSignature(clip),loop,steps})
    return {bound,steps,...range}
  })
  const header:MotionHeader={schema,rig:rigSignature(skeleton),clips}
  const encoder=new TextEncoder(),json=encoder.encode(JSON.stringify(header))
  let offset=8+Math.ceil(json.length/4)*4
  const rows=ranges.reduce((sum,range)=>sum+range.count,0)
  const bytes=new Uint8Array(offset+rows*stride*4),view=new DataView(bytes.buffer)
  bytes.set(encoder.encode('BMM1'))
  view.setUint32(4,json.length,true)
  bytes.set(json,8)

  const row=new Float32Array(stride)
  let pose=createPose(skeleton),previous=createPose(skeleton)
  sources.forEach(({clip,loop,travel},index)=>{
    const {first,count,step,steps,bound,timeAt}=ranges[index]
    if(schema.velocities?.length)bound.sample(loop?(steps-1)*step:0,previous)
    for(let i=first;i<first+count;i++){
      const time=timeAt(i)
      bound.sample(time,pose)
      const trajectory=horizons.map(horizon=>{
        if(travel){
          const {position,facing}=travel(time,horizon)
          return {horizon,position:Array.from(position),facing:facing&&Array.from(facing)}
        }
        const {translation,rotation}=bound.rootMotion(root!,time,time+horizon,loop)
        return {horizon,position:translation,facing:schema.facing?facingXZ(rotation):undefined}
      })
      pack({pose,previous,dt:step,trajectory},row,0)
      for(const value of row){
        view.setFloat32(offset,value,true)
        offset+=4
      }
      const swap=previous
      previous=pose
      pose=swap
    }
  })
  return bytes
}
