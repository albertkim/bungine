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
