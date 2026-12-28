import type {Vec3} from './rig.ts'

type Band=readonly [number,number]
export type ContactOptions={
  confidence:Band
  engageRate:number
  releaseRate:number
  reach:Band
  turn:Band
  compliance?:{maxCorrection:number,maxTwist:number}
}

function ramp(value:number,[low,high]:Band){
  const t=Math.min(1,Math.max(0,(value-low)/(high-low)))
  return t*t*(3-2*t)
}

/** One world anchor per effector. Rates are weights/second, headings are radians.
 * Use a common Y for point and origin if another solver owns vertical reach. */
export function createContactLock({confidence,engageRate,releaseRate,reach,turn,compliance}:ContactOptions){
  for(const [lo,hi] of [confidence,reach,turn]){
    if(!(lo>=0&&hi>lo))throw new RangeError('Invalid contact interval')
  }
  if(!(confidence[1]<=1&&engageRate>0&&releaseRate>0))throw new RangeError('Invalid contact settings')
  if(compliance&&!(compliance.maxCorrection>=0&&Number.isFinite(compliance.maxCorrection)&&
    compliance.maxTwist>=0&&compliance.maxTwist<=Math.PI))throw new RangeError('Invalid contact compliance')
  let heading=0,swivel=0
  const anchor:[number,number,number]=[0,0,0]
  const state={anchor:anchor as Vec3,planted:false,lock:0,weight:0,release:0,headingDelta:0,swivelDelta:0}
  const view:Readonly<typeof state>=state
  function seed(point:Vec3,yaw:number,active=true){
    anchor[0]=point[0];anchor[1]=point[1];anchor[2]=point[2]
    heading=swivel=yaw
    state.planted=active
    state.lock=state.weight=Number(active)
    state.swivelDelta=state.headingDelta=state.release=0
  }
  function reset(){seed([0,0,0],0,false)}
  /** Pass an offset in the effector's yaw frame to enable compliance this tick. */
  function update(point:Vec3,origin:Vec3,yaw:number,signal:number|boolean,dt:number,lever?:Vec3){
    if(!(dt>=0&&Number.isFinite(dt)))throw new RangeError('Invalid contact timestep')
    const {planted,lock}=state
    const active=typeof signal==='boolean'?signal:planted?signal>confidence[0]:signal>=confidence[1]
    if(active&&!planted){
      anchor[0]=point[0];anchor[1]=point[1];anchor[2]=point[2]
      heading=swivel=yaw
    }
    state.planted=active
    state.lock=active?Math.min(1,lock+engageRate*dt):Math.max(0,lock-releaseRate*dt)
    const angle=heading-yaw
    state.headingDelta=Math.atan2(Math.sin(angle),Math.cos(angle))
    if(compliance&&lever&&state.lock){
      const {maxCorrection,maxTwist}=compliance
      const twist=Math.atan2(Math.sin(swivel-yaw),Math.cos(swivel-yaw))
      state.swivelDelta=Math.max(-maxTwist,Math.min(maxTwist,twist))
      if(Math.abs(twist)>maxTwist){
        // Keep the pivot fixed while the effector follows the excess turn.
        const next=yaw+state.swivelDelta
        const dc=Math.cos(swivel)-Math.cos(next),ds=Math.sin(swivel)-Math.sin(next)
        anchor[0]+=dc*lever[0]+ds*lever[2]
        anchor[2]+=dc*lever[2]-ds*lever[0]
        swivel=next
      }
      const x=anchor[0]-point[0],z=anchor[2]-point[2],distance=Math.hypot(x,z)
      if(distance>maxCorrection){
        anchor[0]=point[0]+x*(maxCorrection/distance)
        anchor[2]=point[2]+z*(maxCorrection/distance)
      }
    }else{
      const delta=swivel-yaw
      state.swivelDelta=Math.atan2(Math.sin(delta),Math.cos(delta))
    }
    const distance=Math.hypot(anchor[0]-origin[0],anchor[1]-origin[1],anchor[2]-origin[2])
    state.release=Math.max(ramp(distance,reach),ramp(Math.abs(compliance&&lever?state.swivelDelta:state.headingDelta),turn))
    state.weight=state.lock*(1-state.release)
    return view
  }
  return {seed,reset,update,state:view}
}
