import type {Motor,MotorInput} from './motor.ts'

// Replay inputs through the same controller as the keyboard. Each leg ends at
// a target rather than a wall-clock deadline so small stride changes are safe.
type Leg={x:number,z:number,walk?:boolean,sprint?:boolean,strafe?:boolean,crouch?:boolean,
  jump?:boolean,vault?:boolean,interact?:boolean,hold?:number}
const course:Leg[]=[
  {x:0,z:-10,hold:.45},{x:0,z:-7,walk:true},{x:0,z:1.9},
  {x:0,z:6.8,vault:true},{x:0,z:10,sprint:true},{x:0,z:10,hold:.86},
  {x:-3,z:10,strafe:true},{x:-6,z:10,strafe:true},{x:-6,z:3},
  {x:-6,z:-11,sprint:true},{x:1,z:-11},{x:6,z:-11},
  {x:6,z:-6},{x:6,z:2,walk:true},{x:6,z:9.7,walk:true},
  {x:3,z:11},{x:2.6,z:6},{x:2.6,z:-2,jump:true},{x:2.6,z:-9,sprint:true},
  {x:1,z:-10,crouch:true},{x:-1,z:-8.84,walk:true},{x:-1,z:-8.84,hold:1.55,interact:true},
  {x:-1,z:-3,walk:true},{x:-1,z:-3,hold:1.55,interact:true},
  {x:0,z:-5,strafe:true},{x:0,z:-10},{x:0,z:-10,hold:1.05}
]
export function route(){
  let index=0,ticks=0
  return (m:Motor):MotorInput|null=>{
    const leg=course[index]
    if(!leg)return null
    const dx=leg.x-m.x,dz=leg.z-m.z,d=Math.hypot(dx,dz)
    const done=leg.hold?ticks>=leg.hold*60:d<.20
    const first=ticks===0
    ticks++
    if(done||ticks>640){index++;ticks=0}
    const scale=leg.hold?0:1/Math.max(.001,d)
    return {x:dx*scale,z:dz*scale,yaw:0,walk:!!leg.walk,sprint:!!leg.sprint,
      strafe:!!leg.strafe||!!leg.interact,crouch:!!leg.crouch,
      jump:first&&!!leg.jump,vault:first&&!!leg.vault,interact:first&&!!leg.interact}
  }
}
