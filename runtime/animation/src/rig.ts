import {applyJointLimits} from './limits.ts'
import {multiply, rotate} from './math.ts'
import {checkOutput, copyPose, createPose, interpolateRotation, type JointLimit, type Pose, type Skeleton} from './core.ts'

export type Bone = string | number
export type Vec3 = readonly [number,number,number]

export function index(skeleton:Skeleton, bone:Bone){
  const i = typeof bone === 'string' ? skeleton.index(bone) : bone
  if(!Number.isInteger(i) || i < 0 || i >= skeleton.names.length) throw new RangeError(`Unknown bone ${bone}`)
  return i
}

export function validateScale(pose:Pose){
  const s = pose.scales
  for(let i=0; i<s.length; i+=3){
    if(!Number.isFinite(s[i]) || s[i]<=0 || s[i]!==s[i+1] || s[i]!==s[i+2]){
      throw new RangeError(`Rig operations require positive uniform scale on ${pose.skeleton.names[i/3]}`)
    }
  }
}

// The parent must already be in model space. Local and model may alias.
export function composeBone(pose:Pose,out:Pose,bone:number){
  const parent=pose.skeleton.parents[bone]
  const {translations:t, rotations:q, scales:s} = out
  const i = bone*3, p = parent*3, r = parent*4
  rotate(t,i,q,r,pose.translations,i)
  for(let k=0;k<3;k++) t[i+k] = t[p+k]+s[p]*t[i+k]
  s[i] = s[i+1] = s[i+2] = s[p]*pose.scales[i]
  multiply(q,bone*4,q,r,pose.rotations,bone*4)
}

/** Compose parent-first local TRS into model space. */
export function forwardKinematics(pose:Pose, out=createPose(pose.skeleton)):Pose {
  validateScale(pose)
  copyPose(pose,out)
  const {parents} = pose.skeleton
  for(let bone=0; bone<parents.length; bone++){
    if(parents[bone]>=0) composeBone(out,out,bone)
  }
  return out
}

function position(pose:Pose, i:number):Vec3 {
  const t = pose.translations
  return [t[i*3],t[i*3+1],t[i*3+2]]
}

function addScaled(a:Vec3, b:Vec3, s:number):Vec3 {
  return [a[0]+s*b[0],a[1]+s*b[1],a[2]+s*b[2]]
}

function dot(a:Vec3, b:Vec3){
  return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
}

function cross(a:Vec3, b:Vec3):Vec3 {
  return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
}

function unit(v:Vec3):Vec3 {
  const n = Math.hypot(...v)
  if(!Number.isFinite(n) || !n) throw new RangeError('Expected a finite nonzero direction')
  return [v[0]/n,v[1]/n,v[2]/n]
}

function perpendicular(v:Vec3){
  return unit(cross(v,Math.abs(v[0])<0.8 ? [1,0,0] : [0,1,0]))
}

// Aim a local axis using the shortest swing. Keep the full solution in the
// scratch model pose so the next joint can solve before blending.
function aim(pose:Pose, model:Pose, i:number, forward:Vec3, direction:Vec3, weight:number, limit=Math.PI){
  if(!(weight>=0 && weight<=1 && limit>=0)) throw new RangeError('Expected weight in [0,1] and a nonnegative angle')
  const q = model.rotations, r = 4*i
  const a = unit(forward)
  const delta = new Float32Array(4)
  delta.set(unit(direction))
  rotate(delta,0,q,r,delta,0,true)
  const b:Vec3 = [delta[0],delta[1],delta[2]]
  const normal = cross(a,b), sine = Math.hypot(...normal)
  const axis = sine>1e-7 ? unit(normal) : perpendicular(a)
  const half = Math.min(limit,Math.atan2(sine,dot(a,b)))/2
  function swing(out:Float32Array, angle:number){
    const s = Math.sin(angle)
    delta[0] = s*axis[0]
    delta[1] = s*axis[1]
    delta[2] = s*axis[2]
    delta[3] = Math.cos(angle)
    multiply(out,r,out,r,delta,0)
  }
  swing(q,half)
  if(weight) swing(pose.rotations,half*weight)
}

/** Aim local +Z (or forward) at a model-space point. maxAngle is in radians. */
export function lookAt(pose:Pose, bone:Bone, target:Vec3, {forward=[0,0,1],weight=1,maxAngle=Math.PI,scratch}:{
  forward?:Vec3, weight?:number, maxAngle?:number, scratch?:Pose
}={}):Pose {
  const i = index(pose.skeleton,bone)
  checkOutput(pose.skeleton,pose)
  if(scratch===pose)throw Error('Aim scratch must be distinct from the local pose')
  const model = forwardKinematics(pose,scratch)
  const direction = addScaled(target,position(model,i),-1)
  if(dot(direction,direction)!==0) aim(pose,model,i,forward,direction,weight,maxAngle)
  return pose
}

// In the hinge rest frame the cosine between links is C + A cos(t) + B sin(t).
// Solve both branches, including extrema when the desired radius is impossible.
function hingeRotation(pose:Pose,mid:number,hinge:Extract<JointLimit,{kind:'hinge'}>,upper:Vec3,lower:Vec3,cosine:number){
  const rest=pose.skeleton.rest.rotations,i=4*mid,k=hinge.axis
  const q=new Float32Array(4)
  q.set(unit(upper))
  rotate(q,0,rest,i,q,0,true)
  const u:Vec3=[q[0],q[1],q[2]],v=unit(lower)
  const c=dot(u,k)*dot(v,k),a=dot(u,v)-c,b=dot(u,cross(k,v))
  const radius=Math.hypot(a,b),phase=Math.atan2(b,a)
  const {min,max}=hinge
  multiply(q,0,rest,i,pose.rotations,i,true)
  const current=2*Math.atan2(q[0]*k[0]+q[1]*k[1]+q[2]*k[2],q[3])
  const reference=Math.atan2(Math.sin(current),Math.cos(current))
  let angle=Math.max(min,Math.min(max,reference)),error=Infinity
  function consider(t:number){
    const gap=Math.abs(c+a*Math.cos(t)+b*Math.sin(t)-cosine)
    if(gap<error-1e-10||Math.abs(gap-error)<1e-10&&Math.abs(t-reference)<Math.abs(angle-reference)){
      angle=t
      error=gap
    }
  }
  if(radius>1e-8){
    consider(min)
    consider(max)
    const spread=Math.acos(Math.max(-1,Math.min(1,(cosine-c)/radius)))
    for(const t of [phase-spread,phase+spread]){
      const wrapped=t+2*Math.PI*Math.ceil((min-t)/(2*Math.PI))
      if(wrapped<=max)consider(wrapped)
    }
  }
  const s=Math.sin(angle/2)
  q.set([k[0]*s,k[1]*s,k[2]*s,Math.cos(angle/2)])
  multiply(q,0,rest,i,q,0)
  return q
}

// The hinge fixes the shape of the triangle. Aim the whole triangle at the
// target, then roll it about the reach axis to put the elbow toward the pole.
function aimHinge(pose:Pose,model:Pose,root:number,mid:number,upper:Vec3,lower:Vec3,
  a:number,b:number,axis:Vec3,side:Vec3,hinge:Float32Array,weight:number){
  const v=new Float32Array(4),q=model.rotations,i=4*root
  v.set(unit(lower))
  rotate(v,0,hinge,0,v,0)
  const offset=addScaled(addScaled([0,0,0],unit(upper),a),[v[0],v[1],v[2]],b)
  if(Math.hypot(...offset)<1e-7)aim(pose,model,root,upper,side,0)
  else{
    aim(pose,model,root,offset,axis,0)
    v.set(unit(upper))
    rotate(v,0,q,i,v,0)
    const arm:Vec3=[v[0],v[1],v[2]]
    const x=dot(arm,side),y=dot(cross(arm,side),axis)
    if(Math.hypot(x,y)>1e-6){
      const half=Math.atan2(y,x)/2,s=Math.sin(half)
      v.set([axis[0]*s,axis[1]*s,axis[2]*s,Math.cos(half)])
      multiply(q,i,v,0,q,i)
    }
  }
  const parent=pose.skeleton.parents[root],local=pose.rotations
  if(parent<0)v.set(q.subarray(i,i+4))
  else multiply(v,0,q,4*parent,q,i,true)
  interpolateRotation(local,i,local,i,v,0,weight)
  interpolateRotation(local,4*mid,local,4*mid,hinge,0,weight)
}

/** Reach for a model-space target, bending toward a model-space pole point. */
export function solveTwoBoneIK(pose:Pose, chain:readonly [Bone,Bone,Bone], target:Vec3, {pole,weight=1,scratch,limits=false}:{
  pole?:Vec3, weight?:number, scratch?:Pose, limits?:boolean
}={}):Pose {
  const [root,mid,end] = chain.map(bone=>index(pose.skeleton,bone))
  const {parents} = pose.skeleton
  if(parents[mid]!==root || parents[end]!==mid) throw new Error('IK requires three consecutive bones')
  checkOutput(pose.skeleton,pose)
  if(scratch===pose)throw Error('IK scratch must be distinct from the local pose')
  const model = forwardKinematics(pose,scratch)
  const origin = position(model,root)
  const upper = position(pose,mid), lower = position(pose,end)
  const a = Math.hypot(...upper)*model.scales[3*root]
  const b = Math.hypot(...lower)*model.scales[3*mid]
  if(!(a>0 && b>0)) throw new RangeError('IK requires nonzero bone lengths')
  const offset = addScaled(target,origin,-1)
  const length = Math.hypot(...offset)
  const current = addScaled(position(model,mid),origin,-1)
  const hint = pole ? addScaled(pole,origin,-1) : current
  const axis = length===0 ? perpendicular(unit(dot(hint,hint) ? hint : current)) : unit(offset)
  const distance = Math.max(Math.abs(a-b),Math.min(a+b,length))

  let bend = addScaled(hint,axis,-dot(hint,axis))
  if(Math.hypot(...bend)<1e-7) bend = addScaled(current,axis,-dot(current,axis))
  const side = Math.hypot(...bend)<1e-7 ? perpendicular(axis) : unit(bend)
  const hinge=limits&&pose.skeleton.limits[mid]
  if(hinge&&hinge.kind==='hinge'){
    if(!(weight>=0&&weight<=1))throw new RangeError('Expected weight in [0,1]')
    const rotation=hingeRotation(pose,mid,hinge,upper,lower,(distance*distance-a*a-b*b)/(2*a*b))
    aimHinge(pose,model,root,mid,upper,lower,a,b,axis,side,rotation,weight)
  }else{
    const along = distance===0 ? 0 : (a*a-b*b+distance*distance)/(2*distance)
    const height = Math.sqrt(Math.max(0,a*a-along*along))
    const reach = addScaled([0,0,0],axis,distance)
    const first = addScaled(addScaled([0,0,0],axis,along),side,height)
    const second = addScaled(reach,first,-1)
    aim(pose,model,root,upper,first,weight)
    multiply(model.rotations,4*mid,model.rotations,4*root,pose.rotations,4*mid)
    aim(pose,model,mid,lower,second,weight)
  }
  if(limits)applyJointLimits(pose,{bones:[root,mid],soft:false})
  return pose
}

/** Transfer model-space rest-relative rotations, root displacement and matching curves.
 * Mapping keys are source names. Explicit pairs take priority over matching names.
 * Child offsets and scales stay at target rest values. */
export function createRetargeter(source:Skeleton, target:Skeleton, {mapping={},rootScale=1}:{
  mapping?:Readonly<Record<string,string>>, rootScale?:number
}={}){
  if(!Number.isFinite(rootScale) || rootScale<0) throw new RangeError('Invalid root scale')
  const indices = new Int32Array(target.names.length).fill(-1)
  for(const [from,to] of Object.entries(mapping)){
    const i = target.index(to)
    if(indices[i]>=0) throw new Error(`Duplicate target bone ${to}`)
    indices[i] = source.index(from)
  }
  target.names.forEach((name,i)=>{
    if(indices[i]<0 && !Object.hasOwn(mapping,name)) indices[i] = source.names.indexOf(name)
  })
  const curves = target.curves.map(name=>source.curves.indexOf(name))
  const model = forwardKinematics(source.rest)
  const world = forwardKinematics(target.rest).rotations
  const correction = new Float32Array(world.length)
  for(let i=0;i<indices.length;i++){
    const j = indices[i]
    if(j>=0) multiply(correction,4*i,model.rotations,4*j,world,4*i,true)
  }
  return (pose:Pose, out=createPose(target)):Pose=>{
    if(pose.skeleton!==source) throw new Error('Mismatched retarget source')
    forwardKinematics(pose,model)
    copyPose(target.rest,out)
    for(let i=0;i<indices.length;i++){
      const j = indices[i], p = target.parents[i], r = 4*i
      if(j<0){
        if(p>=0) multiply(world,r,world,4*p,out.rotations,r)
        continue
      }
      // Target global = source global * inverse(source bind) * target bind.
      multiply(world,r,model.rotations,4*j,correction,r)
      if(p>=0) multiply(out.rotations,r,world,4*p,world,r,true)
      else {
        for(let k=0;k<4;k++) out.rotations[r+k] = world[r+k]
        if(source.parents[j]<0){
          for(let k=0;k<3;k++){
            out.translations[3*i+k] += rootScale*(model.translations[3*j+k]-source.rest.translations[3*j+k])
          }
        }
      }
    }
    for(let i=0;i<curves.length;i++) if(curves[i]>=0) out.curves[i] = model.curves[curves[i]]
    return out
  }
}

/** One-off conversion. Reuse createRetargeter for a rig pair during playback. */
export function retarget(pose:Pose,source:Skeleton,target:Skeleton,options?:Parameters<typeof createRetargeter>[2]){
  return createRetargeter(source,target,options)(pose)
}
