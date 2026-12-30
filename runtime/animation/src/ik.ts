import {applyJointLimits} from './limits.ts'
import {forwardKinematics,solveTwoBoneIK,type Vec3,type Bone} from './rig.ts'
import {checkOutput,copyPose,createPose,interpolateRotation,normalizeRotation,type Pose,type Skeleton} from './core.ts'
import {multiply,rotate} from './math.ts'

export {pivotContact} from './pivot.ts'
export {createChainSolver} from './chain.ts'

type Quat=readonly [number,number,number,number]
export type LimbReachOptions={pole?:Vec3,weight?:number,limits?:boolean}
export type LimbContactTarget={position:Vec3,rotation:Quat,offset?:Vec3}
export type LimbContactOptions={
  pole?:Vec3,weight?:number,limits?:boolean,tolerance?:number,angleTolerance?:number,
  swivelRange?:number,iterations?:number,continuity?:number
}
export type LimbContactResult={positionError:number,orientationError:number,pole:Vec3,swivel:number}
export type BoundLimbSolver={
  reach(pose:Pose,target:Vec3,options?:LimbReachOptions):Pose
  contact(pose:Pose,target:LimbContactTarget,options?:LimbContactOptions):LimbContactResult
  reset():void
}
type LegacyLimbSolve=(pose:Pose,chain:readonly [Bone,Bone,Bone],target:Vec3,
  options?:{pole?:Vec3,weight?:number,limits?:boolean,orientation?:Quat})=>Pose

// Build orthonormal basis quaternion from unit Z (primary) and hint Y (plane normal side):
// X = normalize(Y x Z), Y' = Z x X, Z = Z. Written into out[0..3] as XYZW.
function basisFromZH(out:Float32Array,zx:number,zy:number,zz:number,hx:number,hy:number,hz:number){
  const zl=Math.hypot(zx,zy,zz)||1
  const z0=zx/zl,z1=zy/zl,z2=zz/zl
  let x0=hy*z2-hz*z1,x1=hz*z0-hx*z2,x2=hx*z1-hy*z0
  let xl=Math.hypot(x0,x1,x2)
  if(xl<1e-6){
    const ax=Math.abs(z0)<.9?1:0,ay=Math.abs(z0)<.9?0:1
    x0=ay*z2;x1=-ax*z2;x2=ax*z1-ay*z0
    xl=Math.hypot(x0,x1,x2)||1
  }
  x0/=xl;x1/=xl;x2/=xl
  const y0=z1*x2-z2*x1,y1=z2*x0-z0*x2,y2=z0*x1-z1*x0
  // Rotation matrix columns: [x, y, z] -> quaternion XYZW
  const m00=x0,m01=y0,m02=z0,m10=x1,m11=y1,m12=z1,m20=x2,m21=y2,m22=z2
  const tr=m00+m11+m22
  if(tr>0){
    const s=2*Math.sqrt(tr+1)
    out[0]=(m21-m12)/s;out[1]=(m02-m20)/s;out[2]=(m10-m01)/s;out[3]=.25*s
  }else if(m00>m11&&m00>m22){
    const s=2*Math.sqrt(1+m00-m11-m22)
    out[0]=.25*s;out[1]=(m01+m10)/s;out[2]=(m02+m20)/s;out[3]=(m21-m12)/s
  }else if(m11>m22){
    const s=2*Math.sqrt(1+m11-m00-m22)
    out[0]=(m01+m10)/s;out[1]=.25*s;out[2]=(m12+m21)/s;out[3]=(m02-m20)/s
  }else{
    const s=2*Math.sqrt(1+m22-m00-m11)
    out[0]=(m02+m20)/s;out[1]=(m12+m21)/s;out[2]=.25*s;out[3]=(m10-m01)/s
  }
  normalizeRotation(out,0)
}

function quatAngle(a:Float32Array,ai:number,b:Float32Array,bi:number){
  const d=Math.abs(a[ai]*b[bi]+a[ai+1]*b[bi+1]+a[ai+2]*b[bi+2]+a[ai+3]*b[bi+3])
  return 2*Math.acos(Math.min(1,d))
}

/** Find the first lowest bone-local probe along a model-space normal.
 * Supply the result of forwardKinematics. Distance is signed from the origin. */
export function supportContact(model:Pose,probes:readonly {bone:Bone,offset:Vec3}[],normal:Vec3=[0,1,0]):
  {distance:number,point:Vec3,index:number}{
  const length=Math.hypot(...normal)
  if(normal.length!==3||!length||!Number.isFinite(length))throw new RangeError('Invalid support normal')
  if(!probes.length)throw new RangeError('Expected at least one support probe')
  const nx=normal[0]/length,ny=normal[1]/length,nz=normal[2]/length
  const {skeleton,translations:t,rotations:q,scales:s}=model
  const local=new Float32Array(3)
  let distance=Infinity,index=-1
  const point:[number,number,number]=[0,0,0]
  for(let i=0;i<probes.length;i++){
    const {bone,offset}=probes[i]
    const joint=typeof bone==='number'?bone:skeleton.index(bone)
    if(!Number.isInteger(joint)||joint<0||joint>=skeleton.names.length)throw new RangeError(`Unknown bone ${bone}`)
    if(offset.length!==3)throw new RangeError('Invalid support offset')
    const start=3*joint
    if(!(s[start]>0&&s[start]===s[start+1]&&s[start]===s[start+2]))throw new RangeError('Invalid support scale')
    local.set(offset)
    rotate(local,0,q,4*joint,local,0)
    const j=3*joint,scale=s[j]
    const x=t[j]+scale*local[0],y=t[j+1]+scale*local[1],z=t[j+2]+scale*local[2]
    const projection=x*nx+y*ny+z*nz
    if(!Number.isFinite(projection))throw new RangeError(`Invalid support probe ${i}`)
    if(projection<distance){
      distance=projection
      index=i
      point[0]=x
      point[1]=y
      point[2]=z
    }
  }
  return {distance,point,index}
}

/** Sample a world height field under a contact. Return the vertical offset
 * from the ground at the body and a unit normal in the body's yaw frame.
 * At a discontinuity the normal stays upright. Slew rates are metres/second. */
export function sampleGround(heightAt:(x:number,z:number)=>number,x:number,z:number,{
  baseHeight,yaw,radius,maxOffset,maxDifference,slew
}:{
  baseHeight:number,yaw:number,radius:number,maxOffset:number,maxDifference:number
  slew?:{previous:number,origin:number,rise:number,drop:number,snap:number,dt:number}
}){
  if(!(radius>0&&Number.isFinite(radius)&&maxOffset>=0&&maxDifference>=0))throw new RangeError('Invalid ground probe')
  const floor=heightAt(x,z)
  let height=Math.max(-maxOffset,Math.min(maxOffset,floor-baseHeight))
  let level=floor
  if(slew){
    const {previous,origin,rise,drop,snap,dt}=slew
    if(!(rise>=0&&drop>=0&&snap>=0&&dt>=0&&Number.isFinite(rise)&&Number.isFinite(drop)&&Number.isFinite(dt))){
      throw new RangeError('Invalid ground slew')
    }
    const goal=origin+height,delta=goal-previous
    level=Math.abs(delta)>snap?goal:previous+Math.max(-drop*dt,Math.min(rise*dt,delta))
    height=level-origin
  }
  const dx=heightAt(x-radius,z)-heightAt(x+radius,z)
  const dz=heightAt(x,z-radius)-heightAt(x,z+radius)
  const uneven=height!==0||dx!==0||dz!==0
  let normal:Vec3=[0,1,0]
  if(Math.abs(dx)+Math.abs(dz)<=maxDifference){
    const c=Math.cos(yaw),s=Math.sin(yaw)
    const nx=c*dx-s*dz,ny=2*radius,nz=s*dx+c*dz
    const scale=1/Math.sqrt(nx*nx+ny*ny+nz*nz)
    normal=[nx*scale,ny*scale,nz*scale]
  }
  return {height,level,normal,uneven}
}

export type LegSupport={hip:Vec3,target:Vec3,reach:number,weight:number}

/** Lowest weighted reach limit across supporting legs. Supply hips before
 * lowering and scaled lengths in model space. Response is in inverse seconds. */
export function pelvisOffset(supports:readonly LegSupport[],previous:number,dt:number,{
  maxDrop,response
}:{maxDrop:number,response:number}){
  if(!(maxDrop>=0&&response>=0&&dt>=0&&Number.isFinite(response)&&Number.isFinite(dt))){
    throw new RangeError('Invalid pelvis response')
  }
  let lower=0
  for(const {hip,target,reach,weight} of supports){
    if(!(reach>=0&&weight>=0&&weight<=1))throw new RangeError('Invalid support')
    if(!weight)continue
    const span=(target[0]-hip[0])**2+(target[2]-hip[2])**2
    const vertical=Math.sqrt(Math.max(0,reach**2-span))
    lower=Math.min(lower,weight*(target[1]+vertical-hip[1]))
  }
  return previous+(1-Math.exp(-response*dt))*(Math.max(-maxDrop,lower)-previous)
}

/** Ease the target toward maximum extension over the last softZone metres. */
export function softenReach(origin:Vec3,target:Vec3,maxReach:number,softZone:number):Vec3{
  if(!(maxReach>=softZone&&softZone>0&&Number.isFinite(maxReach)))throw new RangeError('Invalid reach limits')
  const x=origin[0]-target[0],y=origin[1]-target[1],z=origin[2]-target[2]
  const distance=Math.sqrt(x*x+y*y+z*z),start=maxReach-softZone
  if(distance<=start)return target
  const soft=start+softZone*(1-Math.exp((start-distance)/softZone))
  const t=1-soft/distance
  return [target[0]+x*t,target[1]+y*t,target[2]+z*t]
}

/** Carry the authored bend plane through the shortest rotation from root-end
 * to root-target. Supply a model-space pole point for ambiguous bends. */
export function transportPole(root:Vec3,mid:Vec3,end:Vec3,target:Vec3,fallback:Vec3):Vec3{
  const [x,y,z]=root
  const ex=end[0]-x,ey=end[1]-y,ez=end[2]-z
  const tx=target[0]-x,ty=target[1]-y,tz=target[2]-z
  const reach=Math.hypot(ex,ey,ez),distance=Math.hypot(tx,ty,tz)
  if(!reach||!distance)return fallback
  const ax=ex/reach,ay=ey/reach,az=ez/reach,bx=tx/distance,by=ty/distance,bz=tz/distance
  const mx=mid[0]-x,my=mid[1]-y,mz=mid[2]-z
  const along=mx*ax+my*ay+mz*az
  const ux=mx-along*ax,uy=my-along*ay,uz=mz-along*az
  const bend=Math.hypot(ux,uy,uz),denominator=1+ax*bx+ay*by+az*bz
  const upper=Math.hypot(mx,my,mz)
  if(bend<=1e-7*upper||denominator<1e-7)return fallback
  // Reflect the perpendicular offset across the plane normal to the axis bisector.
  const k=(ux*bx+uy*by+uz*bz)/denominator
  const dx=(ux-k*(ax+bx))/bend,dy=(uy-k*(ay+by))/bend,dz=(uz-k*(az+bz))/bend
  // Near extension the authored offset loses direction. Fade over the last
  // few degrees of bend, interpolating around the new reach axis.
  const t=Math.min(1,bend/(.05*upper))
  if(t===1)return [x+dx,y+dy,z+dz]
  const sx=by*dz-bz*dy,sy=bz*dx-bx*dz,sz=bx*dy-by*dx
  const fx=fallback[0]-x,fy=fallback[1]-y,fz=fallback[2]-z
  const angle=Math.atan2(sx*fx+sy*fy+sz*fz,dx*fx+dy*fy+dz*fz)*(1-t*t*(3-2*t))
  const c=Math.cos(angle),s=Math.sin(angle)
  return [x+c*dx+s*sx,y+c*dy+s*sy,z+c*dz+s*sz]
}

/** Two-bone limb solver.
 * - `createLimbSolver(rig)` returns a legacy reusable solver `(pose, chain, target, options)` that
 *   now preserves the tip bone's local rotation when `orientation` is omitted.
 * - `createLimbSolver(rig, chain)` returns a bound limit-aware solver `{ reach, contact, reset }`
 *   sharing one chain-local implementation: `reach` solves position only (preserving tip roll),
 *   while `contact` solves position + orientation + tip-local offset with bounded swivel search. */
export function createLimbSolver(rig:Skeleton):LegacyLimbSolve
export function createLimbSolver(rig:Skeleton,chain:readonly [Bone,Bone,Bone]):BoundLimbSolver
export function createLimbSolver(rig:Skeleton,boundChain?:readonly [Bone,Bone,Bone]):LegacyLimbSolve|BoundLimbSolver{
  const model=createPose(rig),local=new Float32Array(4)
  if(!boundChain){
    return function solve(pose:Pose,chain:readonly [Bone,Bone,Bone],target:Vec3,
      {pole,weight=1,orientation,limits}:{pole?:Vec3,weight?:number,limits?:boolean,orientation?:Quat}={}){
      solveTwoBoneIK(pose,chain,target,{pole,weight,scratch:model,limits})
      const end=typeof chain[2]==='number'?chain[2]:rig.index(chain[2])
      if(orientation){
        const mid=rig.parents[end],root=rig.parents[mid],parent=rig.parents[root]
        const q=pose.rotations,r=model.rotations
        if(parent<0)r.set(q.subarray(4*root,4*root+4),4*root)
        else multiply(r,4*root,r,4*parent,q,4*root)
        multiply(r,4*mid,r,4*root,q,4*mid)
        local.set(orientation)
        multiply(local,0,r,4*mid,local,0,true)
        interpolateRotation(q,4*end,q,4*end,local,0,weight)
      }
      if(limits)applyJointLimits(pose,{bones:[end],soft:false})
      return pose
    }
  }

  const chain=boundChain.map(b=>typeof b==='number'?b:rig.index(b)) as [number,number,number]
  const [root,mid,end]=chain
  if(!(root>=0&&rig.parents[mid]===root&&rig.parents[end]===mid))throw Error('IK requires three consecutive bones')
  const parent=rig.parents[root]
  const work=createPose(rig)
  const limitScratch=new Float32Array(12)
  const limitOpts={bones:chain,soft:false,scratch:limitScratch}
  // Primary flexion axis of the middle joint from its configured limit (hinge or swingTwist).
  const midSpec=rig.limits[mid]
  const flexAxis:Vec3=midSpec&&(midSpec.kind==='hinge'||midSpec.kind==='swingTwist')?midSpec.axis:[-1,0,0]
  const flexMin=midSpec&&(midSpec.kind==='hinge'||midSpec.kind==='swingTwist')?midSpec.min:0
  const flexMax=midSpec&&(midSpec.kind==='hinge'||midSpec.kind==='swingTwist')?midSpec.max:Math.PI
  const flexSign=flexMax<=0&&flexMin<0?-1:1

  const qTarget=new Float32Array(4),qFlex=new Float32Array(4),qPlaneA=new Float32Array(4),qPlaneB=new Float32Array(4)
  const qRootW=new Float32Array(4),qMidW=new Float32Array(4),qEndW=new Float32Array(4),qParentW=new Float32Array(4)
  const vOff=new Float32Array(3),vA=new Float32Array(3),vB=new Float32Array(3),vBrot=new Float32Array(3),vChord=new Float32Array(3)
  const vTmp=new Float32Array(3),vEndP=new Float32Array(3),vMidP=new Float32Array(3)
  const saved=new Float32Array(12),bestRots=new Float32Array(12)
  let lastPole:[number,number,number]|undefined

  function reset(){lastPole=undefined}

  function reach(pose:Pose,target:Vec3,{pole,weight=1,limits=true}:LimbReachOptions={}){
    checkOutput(rig,pose)
    if(weight<=0)return pose
    solveTwoBoneIK(pose,chain,target,{pole,weight,scratch:model,limits})
    if(limits)applyJointLimits(pose,{bones:[end],soft:false,scratch:limitScratch})
    return pose
  }

  function contact(pose:Pose,target:LimbContactTarget,{
    pole,weight=1,limits=true,tolerance=.0008,angleTolerance=.012,
    swivelRange=Math.PI,iterations=3,continuity=.35
  }:LimbContactOptions={}):LimbContactResult{
    checkOutput(rig,pose)
    const [tx,ty,tz]=target.position
    qTarget.set(target.rotation)
    normalizeRotation(qTarget,0)
    const off=target.offset
    if(weight<=0){
      return {positionError:0,orientationError:0,pole:pole??[0,-1,0],swivel:0}
    }

    // One FK pass to obtain parent world rotation, root world position, and chain bone scales.
    copyPose(pose,work)
    forwardKinematics(work,model)
    const sRoot=model.scales[3*root],sMid=model.scales[3*mid],sEnd=model.scales[3*end]
    const rx=model.translations[3*root],ry=model.translations[3*root+1],rz=model.translations[3*root+2]
    if(parent<0)qParentW.set([0,0,0,1])
    else qParentW.set(model.rotations.subarray(4*parent,4*parent+4))

    // Scaled local segment vectors from root->mid (vA) and mid->end (vB).
    vA[0]=work.translations[3*mid]*sRoot;vA[1]=work.translations[3*mid+1]*sRoot;vA[2]=work.translations[3*mid+2]*sRoot
    vB[0]=work.translations[3*end]*sMid;vB[1]=work.translations[3*end+1]*sMid;vB[2]=work.translations[3*end+2]*sMid
    const aLenSq=vA[0]*vA[0]+vA[1]*vA[1]+vA[2]*vA[2]
    const bLenSq=vB[0]*vB[0]+vB[1]*vB[1]+vB[2]*vB[2]
    // Decompose vA and vB relative to flexAxis so exact analytical bend works for any rig & carrying angle.
    const [fx,fy,fz]=flexAxis
    const aPar=vA[0]*fx+vA[1]*fy+vA[2]*fz,bPar=vB[0]*fx+vB[1]*fy+vB[2]*fz
    const aPx=vA[0]-aPar*fx,aPy=vA[1]-aPar*fy,aPz=vA[2]-aPar*fz
    const bPx=vB[0]-bPar*fx,bPy=vB[1]-bPar*fy,bPz=vB[2]-bPar*fz
    // cosTerm = dot(aPerp, bPerp), sinTerm = dot(flexAxis, aPerp x bPerp)
    const cosTerm=aPx*bPx+aPy*bPy+aPz*bPz
    const sinTerm=fx*(aPy*bPz-aPz*bPy)+fy*(aPz*bPx-aPx*bPz)+fz*(aPx*bPy-aPy*bPx)
    const amp=Math.hypot(cosTerm,sinTerm)
    const phase=Math.atan2(sinTerm,cosTerm)

    // Compute desired wrist position (accounting for tip-local offset) and reach chord.
    let wx=tx,wy=ty,wz=tz
    if(off){
      vOff[0]=off[0]*sEnd;vOff[1]=off[1]*sEnd;vOff[2]=off[2]*sEnd
      rotate(vTmp,0,qTarget,0,vOff,0)
      wx-=vTmp[0];wy-=vTmp[1];wz-=vTmp[2]
    }else vOff.fill(0)

    const lx=wx-rx,ly=wy-ry,lz=wz-rz
    const lineLenSq=lx*lx+ly*ly+lz*lz
    const lineLen=Math.sqrt(lineLenSq)
    const ax=lineLen>1e-6?lx/lineLen:0,ay=lineLen>1e-6?ly/lineLen:-1,az=lineLen>1e-6?lz/lineLen:0

    // Preferred pole direction perpendicular to the chord (with continuity to lastPole).
    let px=pole?pole[0]:0,py=pole?pole[1]:-1,pz=pole?pole[2]:0
    if(pole&&Math.hypot(px,py,pz)>1e-6){
      const pl=Math.hypot(px,py,pz)
      px/=pl;py/=pl;pz/=pl
    }else{
      px=model.translations[3*mid]-rx;py=model.translations[3*mid+1]-ry;pz=model.translations[3*mid+2]-rz
      const pl=Math.hypot(px,py,pz)||1
      px/=pl;py/=pl;pz/=pl
    }
    if(lastPole&&continuity>0){
      const c=Math.min(.8,continuity)
      px=px*(1-c)+lastPole[0]*c;py=py*(1-c)+lastPole[1]*c;pz=pz*(1-c)+lastPole[2]*c
    }
    const pDot=px*ax+py*ay+pz*az
    let ux=px-pDot*ax,uy=py-pDot*ay,uz=pz-pDot*az
    let ul=Math.hypot(ux,uy,uz)
    if(ul<1e-5){
      const refX=Math.abs(ay)<.9?0:1,refY=Math.abs(ay)<.9?1:0
      ux=refY*az;uy=-refX*az;uz=refX*ay-refY*ax
      ul=Math.hypot(ux,uy,uz)||1
    }
    ux/=ul;uy/=ul;uz/=ul
    const vx=ay*uz-az*uy,vy=az*ux-ax*uz,vz=ax*uy-ay*ux

    // Save incoming 3-bone rotations for clean weight blend & rollback.
    saved.set(work.rotations.subarray(4*root,4*root+4),0)
    saved.set(work.rotations.subarray(4*mid,4*mid+4),4)
    saved.set(work.rotations.subarray(4*end,4*end+4),8)

    // Precompute analytical bend angle for a given wrist line vector.
    function seedAndEval(
      wtx:number,wty:number,wtz:number,
      ori:Float32Array,
      poleX:number,poleY:number,poleZ:number,
      swivel:number
    ){
      const dx=wtx-rx,dy=wty-ry,dz=wtz-rz
      const dSq=dx*dx+dy*dy+dz*dz
      // Solve |vA + R(flex)*vB|^2 = dSq  =>  2*(aPar*bPar + amp*cos(flex - phase)) = dSq - aLenSq - bLenSq
      const rhs=(dSq-aLenSq-bLenSq-2*aPar*bPar)/(2*Math.max(1e-8,amp))
      const clamped=Math.max(-.999,Math.min(.999,rhs))
      let flex=phase+flexSign*Math.acos(clamped)
      if(limits)flex=Math.max(flexMin,Math.min(flexMax,flex))
      const hs=Math.sin(flex/2)
      qFlex[0]=fx*hs;qFlex[1]=fy*hs;qFlex[2]=fz*hs;qFlex[3]=Math.cos(flex/2)
      rotate(vBrot,0,qFlex,0,vB,0)
      vChord[0]=vA[0]+vBrot[0];vChord[1]=vA[1]+vBrot[1];vChord[2]=vA[2]+vBrot[2]

      // Align local triangle (vChord, vA) onto world (d, pole): qRootW = qPlaneA * qPlaneB^-1.
      basisFromZH(qPlaneA,dx,dy,dz,poleX,poleY,poleZ)
      basisFromZH(qPlaneB,vChord[0],vChord[1],vChord[2],vA[0],vA[1],vA[2])
      qPlaneB[0]=-qPlaneB[0];qPlaneB[1]=-qPlaneB[1];qPlaneB[2]=-qPlaneB[2]
      multiply(qRootW,0,qPlaneA,0,qPlaneB,0)
      multiply(work.rotations,4*root,qParentW,0,qRootW,0,true)
      work.rotations.set(qFlex,4*mid)
      multiply(qMidW,0,qRootW,0,qFlex,0)
      multiply(work.rotations,4*end,qMidW,0,ori,0,true)

      if(limits)applyJointLimits(work,limitOpts)

      // Chain-local FK recomposition of ONLY the 3 chain bones (root -> mid -> end).
      multiply(qRootW,0,qParentW,0,work.rotations,4*root)
      rotate(vMidP,0,qRootW,0,vA,0)
      vMidP[0]+=rx;vMidP[1]+=ry;vMidP[2]+=rz
      multiply(qMidW,0,qRootW,0,work.rotations,4*mid)
      rotate(vEndP,0,qMidW,0,vB,0)
      vEndP[0]+=vMidP[0];vEndP[1]+=vMidP[1];vEndP[2]+=vMidP[2]
      multiply(qEndW,0,qMidW,0,work.rotations,4*end)
      if(off){
        rotate(vTmp,0,qEndW,0,vOff,0)
        vEndP[0]+=vTmp[0];vEndP[1]+=vTmp[1];vEndP[2]+=vTmp[2]
      }
      const posErr=Math.hypot(tx-vEndP[0],ty-vEndP[1],tz-vEndP[2])
      const angErr=quatAngle(qEndW,0,qTarget,0)
      return {posErr,angErr,score:posErr*1200+angErr*60+Math.abs(swivel)*.8}
    }

    let best=seedAndEval(wx,wy,wz,qTarget,ux,uy,uz,0)
    let bestSwivel=0,bestPx=ux,bestPy=uy,bestPz=uz
    bestRots.set(work.rotations.subarray(4*root,4*root+4),0)
    bestRots.set(work.rotations.subarray(4*mid,4*mid+4),4)
    bestRots.set(work.rotations.subarray(4*end,4*end+4),8)

    if(limits&&(best.posErr>tolerance||best.angErr>angleTolerance)&&swivelRange>0){
      const maxDeg=Math.min(180,Math.round(swivelRange*180/Math.PI))
      const tryAngle=(deg:number)=>{
        const a=deg*Math.PI/180,ca=Math.cos(a),sa=Math.sin(a)
        const cpx=ux*ca+vx*sa,cpy=uy*ca+vy*sa,cpz=uz*ca+vz*sa
        const r=seedAndEval(wx,wy,wz,qTarget,cpx,cpy,cpz,a)
        if(r.score<best.score){
          best=r;bestSwivel=a;bestPx=cpx;bestPy=cpy;bestPz=cpz
          bestRots.set(work.rotations.subarray(4*root,4*root+4),0)
          bestRots.set(work.rotations.subarray(4*mid,4*mid+4),4)
          bestRots.set(work.rotations.subarray(4*end,4*end+4),8)
        }
      }
      for(let deg=12;deg<=maxDeg;deg+=12){
        tryAngle(deg)
        if(deg<180)tryAngle(-deg)
      }
      for(const step of [4,1.5]){
        const center=bestSwivel*180/Math.PI
        for(const s of [-2,-1,1,2]){
          const d=center+s*step
          if(Math.abs(d)<=maxDeg)tryAngle(d)
        }
      }
    }

    work.rotations.set(bestRots.subarray(0,4),4*root)
    work.rotations.set(bestRots.subarray(4,8),4*mid)
    work.rotations.set(bestRots.subarray(8,12),4*end)

    // Refinement pass: if wrist hit a limit and left a residual palm gap, preserve the
    // achievable clamped wrist orientation and close the remaining contact position gap.
    if(limits&&best.posErr>tolerance*1.5&&iterations>0){
      const qKeep=new Float32Array(4)
      for(let iter=0;iter<iterations;iter++){
        multiply(qRootW,0,qParentW,0,work.rotations,4*root)
        multiply(qMidW,0,qRootW,0,work.rotations,4*mid)
        multiply(qKeep,0,qMidW,0,work.rotations,4*end)
        let rwx=tx,rwy=ty,rwz=tz
        if(off){
          rotate(vTmp,0,qKeep,0,vOff,0)
          rwx-=vTmp[0];rwy-=vTmp[1];rwz-=vTmp[2]
        }
        const r=seedAndEval(rwx,rwy,rwz,qKeep,bestPx,bestPy,bestPz,bestSwivel)
        if(r.posErr<best.posErr){
          best.posErr=r.posErr;best.angErr=r.angErr
          bestRots.set(work.rotations.subarray(4*root,4*root+4),0)
          bestRots.set(work.rotations.subarray(4*mid,4*mid+4),4)
          bestRots.set(work.rotations.subarray(4*end,4*end+4),8)
        }else{
          work.rotations.set(bestRots.subarray(0,4),4*root)
          work.rotations.set(bestRots.subarray(4,8),4*mid)
          work.rotations.set(bestRots.subarray(8,12),4*end)
          break
        }
        if(best.posErr<=tolerance)break
      }
    }

    // Write blended result into caller's pose.
    const outQ=pose.rotations
    if(weight>=.9999){
      outQ.set(bestRots.subarray(0,4),4*root)
      outQ.set(bestRots.subarray(4,8),4*mid)
      outQ.set(bestRots.subarray(8,12),4*end)
    }else{
      interpolateRotation(outQ,4*root,saved,0,bestRots,0,weight)
      interpolateRotation(outQ,4*mid,saved,4,bestRots,4,weight)
      interpolateRotation(outQ,4*end,saved,8,bestRots,8,weight)
    }
    lastPole=[bestPx,bestPy,bestPz]
    return {positionError:best.posErr,orientationError:best.angErr,pole:[bestPx,bestPy,bestPz],swivel:bestSwivel}
  }

  return {reach,contact,reset}
}
