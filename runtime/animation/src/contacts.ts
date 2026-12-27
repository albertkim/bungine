import type {Vec3} from './rig.ts'

type Band=readonly [number,number]
export type ContactOptions={
  confidence:Band
  engageRate:number
  releaseRate:number
  reach:Band
  turn:Band
}

function ramp(value:number,[low,high]:Band){
  const t=Math.min(1,Math.max(0,(value-low)/(high-low)))
  return t*t*(3-2*t)
}

/** One world anchor per effector. Rates are weights/second, headings are radians.
 * Use a common Y for point and origin if another solver owns vertical reach. */
export function createContactLock({confidence,engageRate,releaseRate,reach,turn}:ContactOptions){
  for(const [lo,hi] of [confidence,reach,turn]){
    if(!(lo>=0&&hi>lo))throw new RangeError('Invalid contact interval')
  }
  if(!(confidence[1]<=1&&engageRate>0&&releaseRate>0))throw new RangeError('Invalid contact settings')
  let heading=0
  const anchor:[number,number,number]=[0,0,0]
  const state={anchor:anchor as Vec3,planted:false,lock:0,weight:0,release:0,headingDelta:0}
  const view:Readonly<typeof state>=state
  function seed(point:Vec3,yaw:number,active=true){
    anchor[0]=point[0];anchor[1]=point[1];anchor[2]=point[2]
    heading=yaw
    state.planted=active
    state.lock=state.weight=Number(active)
    state.headingDelta=state.release=0
  }
  function reset(){seed([0,0,0],0,false)}
  function update(point:Vec3,origin:Vec3,yaw:number,signal:number|boolean,dt:number){
    if(!(dt>=0&&Number.isFinite(dt)))throw new RangeError('Invalid contact timestep')
    const {planted,lock}=state
    const active=typeof signal==='boolean'?signal:planted?signal>confidence[0]:signal>=confidence[1]
    if(active&&!planted){
      anchor[0]=point[0];anchor[1]=point[1];anchor[2]=point[2]
      heading=yaw
    }
    state.planted=active
    state.lock=active?Math.min(1,lock+engageRate*dt):Math.max(0,lock-releaseRate*dt)
    const distance=Math.hypot(anchor[0]-origin[0],anchor[1]-origin[1],anchor[2]-origin[2])
    const angle=heading-yaw
    state.headingDelta=Math.atan2(Math.sin(angle),Math.cos(angle))
    state.release=Math.max(ramp(distance,reach),ramp(Math.abs(state.headingDelta),turn))
    state.weight=state.lock*(1-state.release)
    return view
  }
  return {seed,reset,update,state:view}
}
