import {applyJointLimits} from './limits.ts'
import {solveTwoBoneIK,type Vec3,type Bone} from './rig.ts'
import {createPose,interpolateRotation,type Pose,type Skeleton} from './core.ts'
import {multiply,rotate} from './math.ts'

export {pivotContact} from './pivot.ts'
export {createChainSolver} from './chain.ts'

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

/** Model-space target and XYZW orientation. Omit orientation to align with the middle bone. */
export function createLimbSolver(rig:Skeleton){
  const model=createPose(rig),local=new Float32Array(4)
  return function solve(pose:Pose,chain:readonly [Bone,Bone,Bone],target:Vec3,
    {pole,weight=1,orientation,limits}:{pole?:Vec3,weight?:number,limits?:boolean,orientation?:readonly [number,number,number,number]}={}){
    solveTwoBoneIK(pose,chain,target,{pole,weight,scratch:model,limits})
    const end=typeof chain[2]==='number'?chain[2]:rig.index(chain[2])
    const mid=rig.parents[end],root=rig.parents[mid],parent=rig.parents[root]
    const q=pose.rotations,r=model.rotations
    if(orientation){
      // The scratch chain stores the full solve. Recompose just the two
      // weighted joints to orient the tip without another skeleton traversal.
      if(parent<0)r.set(q.subarray(4*root,4*root+4),4*root)
      else multiply(r,4*root,r,4*parent,q,4*root)
      multiply(r,4*mid,r,4*root,q,4*mid)
      local.set(orientation)
      multiply(local,0,r,4*mid,local,0,true)
    }else local.set([0,0,0,1])
    interpolateRotation(q,4*end,q,4*end,local,0,weight)
    if(limits)applyJointLimits(pose,{bones:[end],soft:false})
    return pose
  }
}
