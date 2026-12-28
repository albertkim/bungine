import type {Vec3} from './rig.ts'

/** Scale along the authored heading, then turn the offset about a model-space
 * origin. Signed yaw is relative to heading. Both angles are in radians. */
export function warpStride(point:Vec3,origin:Vec3,{heading,yaw,maxYaw,scale,scaleRange:[min,max]}:{
  heading:number,yaw:number,maxYaw:number,scale:number,scaleRange:readonly [number,number]
}):Vec3{
  if(!(maxYaw>=0&&maxYaw<=Math.PI&&min>=0&&max>=min&&Number.isFinite(max)&&
    Number.isFinite(heading)&&Number.isFinite(yaw)&&Number.isFinite(scale)))throw new RangeError('Invalid stride warp')
  const x=point[0]-origin[0],z=point[2]-origin[2]
  const forwardX=Math.sin(heading),forwardZ=Math.cos(heading)
  const stretch=(x*forwardX+z*forwardZ)*(Math.max(min,Math.min(max,scale))-1)
  const dx=x+stretch*forwardX,dz=z+stretch*forwardZ
  const angle=Math.max(-maxYaw,Math.min(maxYaw,Math.atan2(Math.sin(yaw),Math.cos(yaw))))
  const c=Math.cos(angle),s=Math.sin(angle)
  return [origin[0]+c*dx+s*dz,point[1],origin[2]+c*dz-s*dx]
}

/** World position and continuous yaw in radians, with +Y up and +Z forward. */
export type MotionRoot={x:number,y:number,z:number,yaw:number}

function validate({x,y,z,yaw}:MotionRoot){
  if(!Number.isFinite(x)||!Number.isFinite(y)||!Number.isFinite(z)||!Number.isFinite(yaw))
    throw Error('Expected finite motion root')
}

/** Warp world samples toward target. Pass the original trajectory's value at end as sourceEnd. */
export function createMotionWarp(start:number,end:number,sourceEnd:MotionRoot,target:MotionRoot){
  const duration=end-start
  if(!Number.isFinite(start)||!Number.isFinite(end)||!Number.isFinite(duration)||duration<=0)
    throw Error('Expected a finite increasing warp interval')
  validate(sourceEnd)
  validate(target)
  const {x,y,z,yaw}=sourceEnd
  const {x:tx,y:ty,z:tz}=target
  const delta=target.yaw-yaw
  if(!Number.isFinite(delta))throw Error('Expected finite yaw difference')
  const turn=Math.atan2(Math.sin(delta),Math.cos(delta))

  return (time:number,source:MotionRoot):MotionRoot=>{
    if(!Number.isFinite(time))throw Error('Expected finite sample time')
    validate(source)
    if(time<=start)return {...source}
    const t=time>=end?1:(time-start)/duration
    const weight=t*t*(3-2*t),angle=turn*weight
    // Rotate about the original endpoint so travel after the window follows the new heading.
    const c=Math.cos(angle),s=Math.sin(angle),dx=source.x-x,dz=source.z-z
    return {
      x:(1-weight)*x+weight*tx+c*dx+s*dz,
      y:(1-weight)*y+weight*ty+(source.y-y),
      z:(1-weight)*z+weight*tz+c*dz-s*dx,
      yaw:source.yaw+angle
    }
  }
}
