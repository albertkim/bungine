import {jointLimit,type JointLimit,type JointProfile} from './joint.ts'
import {multiply,normalizeRotation} from './math.ts'
export {normalizeRotation}
export type {JointLimit,JointProfile} from './joint.ts'
/** Local transforms, metres, right-handed Y up, +Z forward, XYZW quaternions. */
export type BoneSpec={
  name:string
  parent:number
  limit?:JointLimit
  translation?:ArrayLike<number>
  rotation?:ArrayLike<number>
  scale?:ArrayLike<number>
}
export type Skeleton={
  readonly names:readonly string[]
  readonly parents:Int32Array
  readonly curves:readonly string[]
  readonly limits:readonly (JointLimit|undefined)[]
  readonly missingLimits:readonly string[]
  readonly rest:Pose
  index(name:string):number
}
export type Pose={
  readonly skeleton:Skeleton
  readonly translations:Float32Array
  readonly rotations:Float32Array
  readonly scales:Float32Array
  readonly curves:Float32Array
}

function allocate(skeleton:Skeleton):Pose{
  const n=skeleton.names.length
  return {skeleton,translations:new Float32Array(3*n),rotations:new Float32Array(4*n),
    scales:new Float32Array(3*n),curves:new Float32Array(skeleton.curves.length)}
}
function indices(names:readonly string[]){
  const result=new Map<string,number>()
  names.forEach((name,i)=>{
    if(!name?.trim()||result.has(name))throw Error('Missing or duplicate channel name: '+name)
    result.set(name,i)
  })
  return result
}
export function createSkeleton(bones:readonly BoneSpec[],curves:readonly string[]=[],profile:JointProfile={}):Skeleton{
  if(!bones.length)throw Error('Expected at least one joint')
  const names=Object.freeze(bones.map(b=>b.name)),lookup=indices(names)
  indices(curves)
  const parents=new Int32Array(bones.length)
  for(const name of Object.keys(profile))if(!lookup.has(name))throw Error('Unknown joint in limit profile: '+name)
  const limits=Object.freeze(bones.map(b=>jointLimit(b.name,Object.hasOwn(profile,b.name)?profile[b.name]:b.limit)))
  const missingLimits=Object.freeze(names.filter((_,i)=>limits[i]===undefined))
  const skeleton:Skeleton={names,parents,limits,missingLimits,curves:Object.freeze([...curves]),get rest(){return rest},
    index(name){
      const i=lookup.get(name)
      if(i===undefined)throw Error('Unknown joint: '+name)
      return i
    }}
  const rest=allocate(skeleton)
  bones.forEach(({name,parent,translation=[0,0,0],rotation=[0,0,0,1],scale=[1,1,1]},i)=>{
    if(!Number.isInteger(parent)||parent< -1||parent>=i)throw Error('Expected parent before '+name)
    if(translation.length!==3||scale.length!==3||rotation.length!==4)throw Error('Invalid transform for '+name)
    parents[i]=parent
    rest.translations.set(translation,3*i)
    rest.scales.set(scale,3*i)
    rest.rotations.set(rotation,4*i)
    normalizeRotation(rest.rotations,4*i)
  })
  if(!rest.translations.every(Number.isFinite)||!rest.scales.every(Number.isFinite))throw Error('Nonfinite rest transform')
  return skeleton
}
export function createPose(skeleton:Skeleton):Pose{
  return copyPose(skeleton.rest,allocate(skeleton))
}
export function checkOutput(skeleton:Skeleton,out:Pose){
  if(out.skeleton!==skeleton||out===skeleton.rest)throw Error('Expected a writable pose for the same skeleton')
}
export function copyPose(source:Pose,out:Pose):Pose{
  checkOutput(source.skeleton,out)
  out.translations.set(source.translations)
  out.rotations.set(source.rotations)
  out.scales.set(source.scales)
  out.curves.set(source.curves)
  return out
}
// Shortest-arc spherical interpolation. The destination can alias either input.
export function interpolateRotation(out:Float32Array,i:number,a:Float32Array,j:number,b:Float32Array,k:number,t:number){
  const dot=a[j]*b[k]+a[j+1]*b[k+1]+a[j+2]*b[k+2]+a[j+3]*b[k+3]
  const d=Math.abs(dot),angle=d>.9995?0:Math.acos(d)
  const inv=angle?1/Math.sin(angle):0
  const u=angle?Math.sin((1-t)*angle)*inv:1-t
  const v=(angle?Math.sin(t*angle)*inv:t)*(dot<0?-1:1)
  for(let n=0;n<4;n++)out[i+n]=u*a[j+n]+v*b[k+n]
  if(!angle)normalizeRotation(out,i)
}

export type BoneMask={readonly skeleton:Skeleton,readonly weights:Float32Array}
/** Inherit each selected weight down its branch, unless overridden. */
export function boneMask(skeleton:Skeleton,roots:Readonly<Record<string,number>>,descendants=true):BoneMask{
  const weights=new Float32Array(skeleton.names.length).fill(-1)
  for(const [name,w] of Object.entries(roots)){
    if(!(w>=0&&w<=1))throw Error('Invalid mask weight on '+name)
    weights[skeleton.index(name)]=w
  }
  for(let i=0;i<weights.length;i++){
    const parent=skeleton.parents[i]
    if(weights[i]<0)weights[i]=descendants&&parent>=0?weights[parent]:0
  }
  return {skeleton,weights}
}

export type LayerOptions={
  weight?:number
  mask?:BoneMask
  /** Rotation space for non-additive layers. Translation and scale stay local. */
  space?:'local'|'model'
  /** Supply a reference for additive translation, relative rotation and scale ratio. */
  additiveFrom?:Pose
  /** Masked layers leave scalar channels alone unless explicitly enabled. */
  curves?:boolean
}
export function blend(a:Pose,b:Pose,weight:number,out=createPose(a.skeleton)){
  return layer(a,b,{weight},out)
}

// Rotation-only forward kinematics. Cache all three parent chains so the
// output can alias either local input, even across a gap in the mask.
const layerBuffers=new WeakMap<Skeleton,{a:Float32Array,b:Float32Array,result:Float32Array}>()
function modelBuffers(rig:Skeleton){
  let buffers=layerBuffers.get(rig)
  if(!buffers){
    const n=4*rig.names.length
    buffers={a:new Float32Array(n),b:new Float32Array(n),result:new Float32Array(n)}
    layerBuffers.set(rig,buffers)
  }
  return buffers
}
export function layer(base:Pose,over:Pose,options:LayerOptions={},out=createPose(base.skeleton)):Pose{
  const {weight=1,mask,additiveFrom:ref,curves=!mask}=options
  const rig=base.skeleton
  checkOutput(rig,out)
  if(over.skeleton!==rig||mask&&mask.skeleton!==rig||ref&&ref.skeleton!==rig)throw Error('Mismatched skeleton')
  if(!Number.isFinite(weight)||weight<0||weight>1)throw Error('Layer weight must be in [0,1]')
  const model=options.space==='model'?modelBuffers(rig):undefined
  if(model&&ref)throw Error('Additive layers require local space')
  for(let i=0;i<rig.names.length;i++){
    const t=weight*(mask?mask.weights[i]:1)
    for(let k=3*i;k<3*i+3;k++){
      const p=base.translations[k],s=base.scales[k]
      out.translations[k]=p+t*(over.translations[k]-(ref?ref.translations[k]:p))
      if(ref&&t&&ref.scales[k]===0)throw Error('Additive reference scale cannot be zero')
      out.scales[k]=ref?(t?s*(1+t*(over.scales[k]/ref.scales[k]-1)):s):s+t*(over.scales[k]-s)
    }
    const j=4*i
    if(model){
      const {a,b,result}=model,p=4*rig.parents[i]
      if(p<0){
        for(let k=j;k<j+4;k++){a[k]=base.rotations[k];b[k]=over.rotations[k]}
      }else{
        multiply(a,j,a,p,base.rotations,j)
        multiply(b,j,b,p,over.rotations,j)
      }
      if(!t&&p>=0){
        // Unmasked joints inherit the newly composed parent.
        multiply(result,j,result,p,base.rotations,j)
        for(let k=j;k<j+4;k++)out.rotations[k]=base.rotations[k]
      }else{
        interpolateRotation(result,j,a,j,b,j,t)
        if(p>=0)multiply(out.rotations,j,result,p,result,j,true)
        else for(let k=j;k<j+4;k++)out.rotations[k]=result[k]
      }
    }else if(ref)addRotation(out.rotations,j,base.rotations,over.rotations,ref.rotations,t)
    else interpolateRotation(out.rotations,j,base.rotations,j,over.rotations,j,t)
  }
  for(let i=0;i<out.curves.length;i++){
    const x=base.curves[i]
    out.curves[i]=curves?x+weight*(over.curves[i]-(ref?ref.curves[i]:x)):x
  }
  return out
}

// base * slerp(identity, inverse(reference) * over, weight)
function addRotation(out:Float32Array,i:number,a:Float32Array,b:Float32Array,r:Float32Array,t:number){
  const x=r[i+3]*b[i]-r[i]*b[i+3]-r[i+1]*b[i+2]+r[i+2]*b[i+1]
  const y=r[i+3]*b[i+1]+r[i]*b[i+2]-r[i+1]*b[i+3]-r[i+2]*b[i]
  const z=r[i+3]*b[i+2]-r[i]*b[i+1]+r[i+1]*b[i]-r[i+2]*b[i+3]
  const w=r[i+3]*b[i+3]+r[i]*b[i]+r[i+1]*b[i+1]+r[i+2]*b[i+2]
  const angle=Math.atan2(Math.hypot(x,y,z),Math.abs(w))
  const f=(w<0?-1:1)*(angle?Math.sin(t*angle)/Math.sin(angle):t)
  const u=x*f,v=y*f,h=z*f,c=Math.cos(t*angle)
  const ax=a[i],ay=a[i+1],az=a[i+2],aw=a[i+3]
  out[i]=aw*u+ax*c+ay*h-az*v
  out[i+1]=aw*v-ax*h+ay*c+az*u
  out[i+2]=aw*h+ax*v-ay*u+az*c
  out[i+3]=aw*c-ax*u-ay*v-az*h
  normalizeRotation(out,i)
}
