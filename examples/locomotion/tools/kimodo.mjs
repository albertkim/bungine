import {readFileSync} from 'node:fs'
import {join} from 'node:path'
import {Quaternion,Vector3} from 'three'
import {createSkeleton,createPose,forwardKinematics} from '@bungine/renderer/animation'

import {rig as athlete} from '../rig.ts'

// Use the demo's bind offsets so contact estimates match the rendered character.
const rig=createSkeleton(athlete.names.slice(0,30).map((name,i)=>({
  name,parent:athlete.parents[i],translation:athlete.rest.translations.subarray(3*i,3*i+3)
})))
const width=4*rig.names.length
const feet=['LeftFoot','LeftToeBase','RightFoot','RightToeBase'].map(name=>rig.index(name))

/** Read a single raw SOMA30 kmd-generate output folder. Flat frame-major XYZ and local XYZW. */
export function readKimodo(folder){
  function load(file){
    const bytes=readFileSync(join(folder,file))
    if(!bytes.length||bytes.length%4)throw Error('Invalid float data in '+file)
    const data=new Float32Array(bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.length))
    if(!data.every(Number.isFinite))throw Error('Nonfinite values in '+file)
    return data
  }
  const roots=load('root_positions.f32'),rotations=load('local_rotations_xyzw.f32')
  const frames=roots.length/3
  if(!Number.isInteger(frames)||rotations.length!==frames*width)throw Error('Inconsistent SOMA30 frame counts')
  const q=new Quaternion()
  for(let i=0;i<rotations.length;i+=4){
    q.fromArray(rotations,i)
    if(Math.abs(q.length()-1)>0.01)throw Error('Invalid joint quaternion at float '+i)
    q.normalize().toArray(rotations,i)
  }
  return {fps:30,frames,roots,rotations}
}

function footPoints({frames,roots,rotations}){
  const pose=createPose(rig),world=createPose(rig)
  return Array.from({length:frames},(_,i)=>{
    pose.translations.set(roots.subarray(i*3,i*3+3))
    pose.rotations.set(rotations.subarray(i*width,(i+1)*width))
    forwardKinematics(pose,world)
    return feet.map((bone,j)=>{
      const p=new Vector3().fromArray(world.translations,3*bone)
      // Approximate the sole under the ankle and toe using the rest foot slope.
      if(j%2===0){
        const sole=new Vector3(0,rig.rest.translations[3*feet[j+1]+1],0)
        p.add(sole.applyQuaternion(new Quaternion().fromArray(world.rotations,4*bone)))
      }
      return p
    })
  })
}

function chooseStride(take,minSeconds,maxSeconds,pad){
  const {frames,fps,roots,rotations}=take,points=footPoints(take)
  const hips=points.map((_,i)=>new Vector3().fromArray(roots,3*i))
  const separation=points.map(([left,,right])=>left.clone().sub(right))
  const q=new Quaternion(),r=new Quaternion(),delta=new Vector3()
  let best
  for(let start=pad;start<frames-pad;start++){
    const last=Math.min(frames-pad-1,start+Math.floor(maxSeconds*fps))
    for(let end=start+Math.ceil(minSeconds*fps);end<=last;end++){
      const travel=hips[end].clone().sub(hips[start]).setY(0)
      const distance=travel.length()
      if(distance<0.1)continue
      const direction=travel.clone().normalize()
      // Count one overtake by each foot, with hysteresis near the passing position.
      const initial=separation[start].dot(direction),final=separation[end].dot(direction)
      if(initial*final<0&&Math.min(Math.abs(initial),Math.abs(final))>0.05)continue
      let first=0,side=0,passes=0
      for(let i=start;i<end;i++){
        const gap=separation[i].dot(direction)
        if(Math.abs(gap)<0.05)continue
        if(!first)first=Math.sign(gap)
        if(side&&side!==Math.sign(gap))passes++
        side=Math.sign(gap)
      }
      if(passes+Number(first!==side)!==2)continue

      // Match both pose and motion around the cut after removing horizontal travel.
      // Treat one radian of local joint error as 20 cm of endpoint error.
      let score=0
      for(let k=-pad;k<=pad;k++){
        const a=start+k,b=end+k
        score+=delta.subVectors(hips[b],hips[a]).sub(travel).lengthSq()
        for(let j=0;j<feet.length;j++){
          score+=delta.subVectors(points[b][j],points[a][j]).sub(travel).lengthSq()/feet.length
        }
        for(let j=0;j<width;j+=4){
          q.fromArray(rotations,a*width+j)
          r.fromArray(rotations,b*width+j)
          score+=(0.2*q.angleTo(r))**2/rig.names.length
        }
      }
      score=Math.sqrt(score/(2*pad+1))
      if(!best||score<best.score)best={start,end,travel,score}
    }
  }
  if(!best)throw Error('No complete travelling stride with enough frames around the cut')
  return best
}

function groundTake(stride,loop){
  const {frames,fps,speed,roots}=stride,points=footPoints(stride)
  const ground=Math.min(...points.flat().map(p=>p.y))
  const contacts=new Float32Array(frames*2)
  for(let i=0;i<frames;i++){
    roots[3*i+1]-=ground
    const before=points[i===0?(loop?frames-2:0):i-1]
    const after=points[i===frames-1?(loop?1:i):i+1]
    const dt=!loop&&(i===0||i===frames-1)?1/fps:2/fps
    points[i].forEach((p,j)=>{
      const velocity=after[j].clone().sub(before[j]).multiplyScalar(1/dt)
      velocity.z+=speed
      if(p.y-ground<0.045&&velocity.length()<0.55)contacts[i*2+Math.floor(j/2)]=1
    })
  }
  return {...stride,ground,contacts,loop}
}

/** Straight travel along +Z. Includes a duplicate endpoint. XZ sway is centred,
 * Y is hips above ground, speed is m/s, contacts are [left,right] per frame.
 * Lower score means a closer match across the seam. Source start and end are inclusive. */
export function extractStride(take,{minSeconds=0.45,maxSeconds=1.6}={}){
  const {fps}=take,pad=Math.round(fps*0.1)
  if(!(minSeconds*fps>2*pad&&maxSeconds>=minSeconds))throw Error('Invalid stride duration range')
  const {start,end,travel,score}=chooseStride(take,minSeconds,maxSeconds,pad)
  return loopTake(take,start,end,pad,travel,score)
}

export function extractIdle(take){
  const pad=Math.round(take.fps*.35)
  return loopTake(take,pad,take.frames-pad-1,pad,new Vector3(),0)
}

function loopTake(take,start,end,pad,travel,score){
  const {fps}=take
  const steps=end-start,frames=steps+1,speed=travel.length()*fps/steps
  const align=new Quaternion().setFromAxisAngle(new Vector3(0,1,0),-Math.atan2(travel.x,travel.z))
  const roots=new Float32Array(frames*3),rotations=new Float32Array(frames*width)
  const centre=new Vector3(),q=new Quaternion(),r=new Quaternion()
  function position(i){
    return new Vector3().fromArray(take.roots,3*(start+i)).addScaledVector(travel,-i/steps).applyQuaternion(align)
  }
  for(let i=0;i<=steps;i++){
    // Overscan on both sides lets the blend pass through the cut at full speed.
    const other=i<steps/2?i+steps:i-steps
    const t=Math.max(0,1-Math.min(i,steps-i)/pad)/2
    const weight=t*t*(3-2*t)
    const p=position(i)
    if(weight)p.lerp(position(other),weight)
    if(i<steps)centre.add(p)
    p.toArray(roots,i*3)
    for(let j=0;j<width;j+=4){
      q.fromArray(take.rotations,(start+i)*width+j)
      if(weight)q.slerp(r.fromArray(take.rotations,(start+other)*width+j),weight)
      if(j===0)q.premultiply(align)
      const index=i*width+j
      if(i&&q.dot(r.fromArray(rotations,index-width))<0)q.set(-q.x,-q.y,-q.z,-q.w)
      q.toArray(rotations,index)
    }
  }
  centre.divideScalar(steps)
  for(let i=0;i<frames;i++){
    roots[3*i]-=centre.x
    roots[3*i+2]-=centre.z
  }
  return groundTake({fps,frames,roots,rotations,start,end,speed,score},true)
}

// Detect plants in world space before handing forward movement to the motor.
export function transition(take){
  const result=groundTake({...take,speed:0},false)
  for(let i=0;i<result.frames;i++)result.roots[i*3+2]=0
  return result
}

export function leftStrike(stride,mirrored=false){
  const {frames,contacts}=stride,steps=frames-1
  const offset=Math.floor(contacts.findIndex((v,i)=>i%2===Number(mirrored)&&v&&!contacts[(i+steps*2-2)%(steps*2)])/2)
  if(offset<0)throw Error('Missing foot strike')
  function rotate(data,size){
    const result=new Float32Array(data.length)
    for(let i=0;i<frames;i++){
      const start=((i+offset)%steps)*size
      result.set(data.subarray(start,start+size),i*size)
    }
    return result
  }
  return {...stride,contacts:rotate(contacts,2),roots:rotate(stride.roots,3),rotations:rotate(stride.rotations,width)}
}
