import {checkOutput,copyPose,createPose,interpolateRotation,type Pose,type Skeleton} from './core.ts'
import {applyJointLimits} from './limits.ts'
import {multiply,rotate} from './math.ts'
import {composeBone,forwardKinematics,index,type Bone,type Vec3} from './rig.ts'

type Options={iterations?:number,tolerance?:number,weight?:number,limits?:boolean,pole?:Vec3}

/** CCD on consecutive bones. Target and optional straight-chain bend hint are
 * model-space points. The last bone supplies the tip, preserving its local rotation. */
export function createChainSolver(rig:Skeleton,bones:readonly Bone[]){
  const chain=bones.map(b=>index(rig,b))
  if(chain.length<2||chain.some((b,i)=>i&&rig.parents[b]!==chain[i-1])){
    throw Error('IK requires at least two consecutive bones')
  }
  const joints=chain.slice(0,-1),root=joints[0],end=chain[joints.length],tip=3*end
  const work=createPose(rig),model=createPose(rig),best=new Float32Array(work.rotations.length)
  const {translations:t,rotations:q}=model,local=work.rotations
  const a=new Float32Array(3),b=new Float32Array(3),delta=new Float32Array(4)
  const hint:[number,number,number]=[0,0,0]
  const scratch=new Float32Array(12),all={bones:joints,scratch},one={bones:[0],scratch}

  function updateRotation(j:number,source:Float32Array){
    const parent=rig.parents[j],r=4*j
    if(parent<0)for(let k=r;k<r+4;k++)q[k]=source[k]
    else multiply(q,r,q,4*parent,source,r)
  }

  function refresh(pose:Pose,target:Vec3){
    updateRotation(root,pose.rotations)
    for(let i=1;i<chain.length;i++)composeBone(pose,model,chain[i])
    return Math.hypot(t[tip]-target[0],t[tip+1]-target[1],t[tip+2]-target[2])
  }

  // Descendants have moved, but this joint's frame is still current.
  // Update only the tip during the backward sweep, then refresh the chain once.
  function turn(j:number,target:Vec3,limits:boolean,pole?:Vec3,bend=0,endpoint=tip){
    const spec=limits?rig.limits[j]:undefined
    if(spec?.kind==='fixed')return
    const p=3*j,r=4*j
    for(let k=0;k<3;k++){
      a[k]=t[endpoint+k]-t[p+k]
      b[k]=target[k]-t[p+k]
    }
    rotate(a,0,q,r,a,0,true)
    rotate(b,0,q,r,b,0,true)
    const [u,v,w]=a,[U,V,W]=b
    let x=v*W-w*V,y=w*U-u*W,z=u*V-v*U
    const dot=u*U+v*V+w*W
    let length=Math.hypot(x,y,z),angle=Math.atan2(length,dot)
    if(bend||spec?.kind!=='hinge'&&length<=1e-7*Math.abs(dot)){
      if(!bend&&dot>=0)return
      // Rotate the distal half away from the pole so the elbow moves toward it.
      if(pole){
        for(let k=0;k<3;k++)b[k]=t[p+k]-pole[k]
        rotate(b,0,q,r,b,0,true)
        x=v*b[2]-w*b[1];y=w*b[0]-u*b[2];z=u*b[1]-v*b[0]
      }
      if(!pole||Math.hypot(x,y,z)<1e-8){
        if(Math.abs(u)>Math.abs(w)){x=-v;y=u;z=0}
        else{x=0;y=-w;z=v}
      }
      length=Math.hypot(x,y,z)
      angle=Math.abs(bend)||Math.PI
      if(bend<0){x=-x;y=-y;z=-z}
    }
    if(spec?.kind==='hinge'){
      // The input is already projected, so the local axis equals the rest axis.
      const [i,h,k]=spec.axis,sine=x*i+y*h+z*k
      const cosine=dot-(u*i+v*h+w*k)*(U*i+V*h+W*k)
      if(bend)angle*=spec.max<=0||spec.min<0&&sine<0?-1:1
      else{
        if(Math.hypot(sine,cosine)<=1e-7*Math.hypot(u,v,w)*Math.hypot(U,V,W))return
        angle=Math.atan2(sine,cosine)
      }
      x=i;y=h;z=k;length=1
    }
    if(!length||!angle)return
    const s=Math.sin(angle/2)/length
    delta[0]=x*s;delta[1]=y*s;delta[2]=z*s;delta[3]=Math.cos(angle/2)
    multiply(local,r,local,r,delta,0)
    if(spec&&spec.kind!=='free'){
      one.bones[0]=j
      applyJointLimits(work,one)
    }
    updateRotation(j,local)
    rotate(a,0,q,r,a,0)
    for(let k=0;k<3;k++)t[endpoint+k]=t[p+k]+a[k]
  }

  return function solve(pose:Pose,target:Vec3,{iterations=24,tolerance=.001,weight=1,limits=true,pole}:Options={}){
    checkOutput(rig,pose)
    if(target.length!==3||!target.every(Number.isFinite)||pole&&(pole.length!==3||!pole.every(Number.isFinite))){
      throw new RangeError('IK requires finite model-space points')
    }
    if(!Number.isSafeInteger(iterations)||iterations<1||!Number.isFinite(tolerance)||tolerance<0||!(weight>=0&&weight<=1)){
      throw new RangeError('Invalid IK iterations, tolerance or weight')
    }
    copyPose(pose,work)
    if(limits&&weight)applyJointLimits(work,all)
    forwardKinematics(work,model)
    const p=3*root,x=target[0]-t[p],y=target[1]-t[p+1],z=target[2]-t[p+2]
    const distance=Math.hypot(x,y,z)
    let reach=0,projected=0,mid=-1,upper=0
    for(let i=1;i<chain.length;i++){
      const m=3*chain[i],k=3*chain[i-1],v=pose.translations
      const length=Math.hypot(v[m],v[m+1],v[m+2])*model.scales[k]
      if(!(length>0&&Number.isFinite(length)))throw new RangeError('IK requires nonzero finite bone lengths')
      reach+=length
      projected+=Math.abs(x*(t[m]-t[k])+y*(t[m+1]-t[k+1])+z*(t[m+2]-t[k+2]))
    }
    let residual=Math.hypot(t[tip]-target[0],t[tip+1]-target[1],t[tip+2]-target[2]),count=0
    if(!weight)return {residual,iterations:0}
    best.set(local)
    // A folded chain can have every segment on the target line but no CCD
    // gradient. Aim each individual segment along the line before bending.
    const folded=projected>=(1-1e-6)*reach*distance&&
      Math.hypot(t[tip]-t[p],t[tip+1]-t[p+1],t[tip+2]-t[p+2])<(1-1e-6)*reach
    const extended=distance>=(1-1e-6)*reach
    if(residual>tolerance&&distance>0&&(extended||folded)){
      for(let i=0;i<joints.length;i++){
        const m=3*joints[i],next=chain[i+1]
        composeBone(work,model,next)
        hint[0]=t[m]+x;hint[1]=t[m+1]+y;hint[2]=t[m+2]+z
        turn(joints[i],hint,limits,pole,0,3*next)
        updateRotation(next,local)
      }
      refresh(work,target)
    }
    // A straight chain can only flip when aiming along itself. Seed one bend
    // using the triangle formed by the root, middle joint and desired tip.
    const span=Math.hypot(t[tip]-t[p],t[tip+1]-t[p+1],t[tip+2]-t[p+2])
    const along=x*(t[tip]-t[p])+y*(t[tip+1]-t[p+1])+z*(t[tip+2]-t[p+2])
    const straight=Math.abs(span-reach)<1e-6*reach&&
      (extended||span*distance-Math.abs(along)<=1e-12*reach**2)
    if(straight&&!extended){
      const base=limits?rig.limits[root]:undefined
      if(!pole&&base?.kind==='hinge'){
        // Choose a bend the root hinge can counter-rotate.
        a.set(base.axis)
        rotate(a,0,q,4*root,a,0)
        const dx=t[tip]-t[p],dy=t[tip+1]-t[p+1],dz=t[tip+2]-t[p+2],sign=base.max<=0?-1:1
        hint[0]=t[p]+sign*(a[1]*dz-a[2]*dy)
        hint[1]=t[p+1]+sign*(a[2]*dx-a[0]*dz)
        hint[2]=t[p+2]+sign*(a[0]*dy-a[1]*dx)
        pole=hint
      }
      for(let i=1;i<joints.length;i++){
        const j=joints[i],m=3*j,spec=limits?rig.limits[j]:undefined
        if(spec?.kind==='fixed')continue
        if(spec?.kind==='hinge'){
          const k=3*chain[i+1],v=pose.translations,[dx,dy,dz]=spec.axis
          if(spec.min===spec.max||Math.abs(v[k]*dx+v[k+1]*dy+v[k+2]*dz)>=(1-1e-7)*Math.hypot(v[k],v[k+1],v[k+2]))continue
        }
        const length=Math.hypot(t[m]-t[p],t[m+1]-t[p+1],t[m+2]-t[p+2])
        if(Math.abs(length-reach/2)<Math.abs(upper-reach/2)){mid=j;upper=length}
      }
    }
    let previous=residual
    while(count<iterations&&residual>tolerance){
      if(!count&&straight&&(mid>=0||extended)){
        if(mid>=0){
          const lower=reach-upper
          const cosine=(distance**2-upper**2-lower**2)/(2*upper*lower)
          // Avoid folding flat when the triangle alone cannot reach the target.
          const bend=cosine< -1-1e-6 ? .8*Math.PI : Math.acos(Math.max(-1,Math.min(1,cosine)))
          turn(mid,target,limits,pole,along<0?-bend:bend)
        }
        turn(root,target,limits,pole)
      }else{
        for(let i=joints.length-1;i>=0;i--)turn(joints[i],target,limits,pole)
      }
      count++
      const error=refresh(work,target),gain=previous-error
      previous=error
      if(error<residual){residual=error;best.set(local)}
      if(gain<=1e-7*reach&&!(straight&&count===1))break
    }
    const out=pose.rotations
    for(const j of joints)interpolateRotation(out,4*j,out,4*j,best,4*j,weight)
    if(limits)applyJointLimits(pose,all)
    return {residual:refresh(pose,target),iterations:count}
  }
}
