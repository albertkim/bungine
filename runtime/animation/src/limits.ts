import {checkOutput,type Pose,type Skeleton} from './core.ts'
import {multiply} from './math.ts'
export type {JointLimit,JointProfile} from './joint.ts'

export function validateRig(rig:Skeleton){
  const warnings=rig.missingLimits.map(name=>'Missing joint limit: '+name)
  rig.limits.forEach((limit,i)=>{
    if(!limit||limit.kind==='fixed'||limit.kind==='free')return
    const s=limit.kind==='swingTwist'?limit.swing:undefined
    if(limit.min>0||limit.max<0||s&&typeof s!=='number'&&(s.u[0]>0||s.u[1]<0||s.v[0]>0||s.v[1]<0)){
      warnings.push('Rest outside joint limit: '+rig.names[i])
    }
  })
  return warnings
}
type Report=(bone:string,value:number,limit:number,axis:'fixed'|'twist'|'swing'|'u'|'v')=>void
type Options={
  bones?:readonly number[],soft?:boolean
  /** At least 12 floats, disjoint from all pose and skeleton buffers. */
  scratch?:Float32Array
}
const epsilon=1e-6
function clamp(x:number,lo:number,hi:number,margin:number){
  if(!margin)return Math.min(hi,Math.max(lo,x))
  if(x<lo+margin)return lo+margin*Math.exp((x-lo-margin)/margin)
  if(x>hi-margin)return hi-margin*Math.exp((hi-margin-x)/margin)
  return x
}
function project(pose:Pose,write:boolean,options?:Options,report?:Report){
  const {skeleton:rig,rotations:q}=pose,rest=rig.rest.rotations,bones=options?.bones
  const tmp=options?.scratch??new Float32Array(12)
  if(tmp.length<12)throw Error('Expected 12 floats for joint limit scratch')
  let count=0
  for(let n=0;n<(bones?.length??rig.names.length);n++){
    const j=bones?bones[n]:n,k=j*4
    if(bones&&(!Number.isInteger(j)||j<0||j>=rig.names.length))throw Error('Invalid limit joint')
    const spec=rig.limits[j]
    if(!spec||spec.kind==='free')continue
    // q = rest * swing * twist. Canonicalize antipodes, including exact half turns.
    multiply(tmp,0,rest,k,q,k,true)
    if((tmp[3]||tmp[0]||tmp[1]||tmp[2])<0)for(let i=0;i<4;i++)tmp[i]*=-1
    if(spec.kind==='fixed'){
      const angle=2*Math.atan2(Math.hypot(tmp[0],tmp[1],tmp[2]),tmp[3])
      if(angle>epsilon){
        report?.(rig.names[j],angle,0,'fixed')
        if(write)for(let i=0;i<4;i++)q[k+i]=rest[k+i]
        count++
      }
      continue
    }
    const {axis:[x,y,z],min,max}=spec
    const margin=options?.soft?spec.softMargin??0:0
    const dot=x*tmp[0]+y*tmp[1]+z*tmp[2],len=Math.hypot(dot,tmp[3])
    // At a perpendicular half turn twist is indeterminate. Choose zero.
    const sin=len<1e-8?0:dot/len,cos=len<1e-8?1:tmp[3]/len
    let twist=2*Math.atan2(sin,cos)
    // Use the equivalent angle closest to the permitted arc across the ±π seam.
    const center=(min+max)/2
    if(twist-center>Math.PI)twist-=2*Math.PI
    else if(twist-center< -Math.PI)twist+=2*Math.PI
    const next=clamp(twist,min,max,margin)
    let changed=Math.abs(next-twist)>epsilon
    if(twist<min-epsilon||twist>max+epsilon)report?.(rig.names[j],twist,twist<min?min:max,'twist')
    tmp[4]=-x*sin;tmp[5]=-y*sin;tmp[6]=-z*sin;tmp[7]=cos
    multiply(tmp,8,tmp,0,tmp,4)
    const length=Math.hypot(tmp[8],tmp[9],tmp[10])
    const angle=2*Math.atan2(length,Math.max(0,tmp[11]))
    const swing=spec.kind==='hinge'?0:spec.swing
    let sx=tmp[8],sy=tmp[9],sz=tmp[10],a=angle
    if(typeof swing==='number'){
      if(angle>swing+epsilon)report?.(rig.names[j],angle,swing,'swing')
      a=clamp(angle,-swing,swing,spec.kind==='hinge'?0:margin)
      changed||=Math.abs(a-angle)>epsilon
      const scale=length>0?a/length:0
      sx*=scale;sy*=scale;sz*=scale
    }else{
      const [u,v,w]=swing.along,b=y*w-z*v,c=z*u-x*w,d=x*v-y*u
      const scale=length>0?angle/length:0
      const i=(sx*u+sy*v+sz*w)*scale,h=(sx*b+sy*c+sz*d)*scale
      const U=clamp(i,...swing.u,margin),V=clamp(h,...swing.v,margin)
      if(i<swing.u[0]-epsilon||i>swing.u[1]+epsilon)report?.(rig.names[j],i,i<swing.u[0]?swing.u[0]:swing.u[1],'u')
      if(h<swing.v[0]-epsilon||h>swing.v[1]+epsilon)report?.(rig.names[j],h,h<swing.v[0]?swing.v[0]:swing.v[1],'v')
      changed||=Math.abs(i-U)>epsilon||Math.abs(h-V)>epsilon
      sx=u*U+b*V;sy=v*U+c*V;sz=w*U+d*V
      a=Math.hypot(U,V)
    }
    if(!changed)continue
    count++
    if(!write)continue
    const scale=a>0?Math.sin(a/2)/a:0,t=Math.sin(next/2)
    tmp[0]=sx*scale;tmp[1]=sy*scale;tmp[2]=sz*scale;tmp[3]=Math.cos(a/2)
    tmp[4]=x*t;tmp[5]=y*t;tmp[6]=z*t;tmp[7]=Math.cos(next/2)
    multiply(tmp,8,tmp,0,tmp,4)
    multiply(q,k,rest,k,tmp,8)
  }
  return count
}

/** Reports hard violations without modifying the pose. Returns affected joint count. */
export function inspectJointLimits(pose:Pose,report:Report){
  return project(pose,false,undefined,report)
}

/** Project local rotations in place. Apply soft resistance only once to a fresh pose. */
export function applyJointLimits(pose:Pose,options?:Options){
  checkOutput(pose.skeleton,pose)
  return project(pose,true,options)
}
