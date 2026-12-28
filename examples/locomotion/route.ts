import {racks,wall} from './equipment.ts'
import type {Motor,MotorInput} from './motor.ts'

// Replay inputs through the same controller as the keyboard. Each leg ends at
// a target rather than a wall-clock deadline so small stride changes are safe.
type Leg={x:number,z:number,walk?:boolean,sprint?:boolean,strafe?:boolean,crouch?:boolean,
  jump?:boolean,vault?:boolean,interact?:boolean,hold?:number,weave?:boolean}
const course:Leg[]=[
  {x:0,z:-10,hold:.45},{x:0,z:-7,walk:true},{x:0,z:1.9},
  {x:0,z:6.8,vault:true},{x:0,z:10,sprint:true},{x:0,z:10,hold:.86},
  {x:-3,z:10,strafe:true},{x:-6,z:10,strafe:true},{x:-6,z:3},
  {x:-6,z:-11,sprint:true},{x:1,z:-11,weave:true},{x:6,z:-11},
  {x:6,z:-6},{x:6,z:2,walk:true},{x:6,z:9.7,walk:true},
  {x:3,z:11},{x:2.6,z:6},{x:2.35,z:2.5,walk:true},{x:3.48,z:2,walk:true},{x:5.6,z:2,vault:true},
  {x:6,z:9.7,walk:true},{x:3,z:11},{x:2.6,z:6},{x:2.6,z:-2,jump:true},{x:2.6,z:-9,sprint:true},
  {x:1,z:-10,crouch:true},{x:-1,z:-8.84,walk:true},{x:-1,z:-8.84,hold:1.55,interact:true},
  {x:-1,z:-3,walk:true},{x:-1,z:-3,hold:1.55,interact:true},
  {x:0,z:-5,strafe:true},{x:0,z:-10},{x:0,z:-10,hold:1.05},
  {x:racks[0].x,z:racks[0].z-.98,walk:true}
]
// Start in front of the rifle. Leave the stand before raising the prop,
// then follow the row of displays to the open end of the cover wall.
export function equipmentRoute(t:number):MotorInput|null{
  if(t>=805)return null
  const lateral=t>=117&&t<438
  const approach=t>=438&&t<523
  return {x:lateral?1:t>=600&&t<638?-1:0,z:approach?1:0,yaw:0,
    aim:t>=175&&t<307||t>=659&&t<737,cover:t===550||t===770,
    interact:t===0,strafe:true,walk:t>=492,sprint:false,crouch:false,jump:false,vault:false}
}

export function route(){
  let index=0,ticks=0
  return (m:Motor):MotorInput|null=>{
    const leg=course[index]
    if(!leg)return equipmentRoute(ticks++)
    const dx=leg.x-m.x,dz=leg.z-m.z,d=Math.hypot(dx,dz)
    const done=leg.hold?ticks>=leg.hold*60:d<.20
    const first=ticks===0
    ticks++
    if(done||ticks>640){index++;ticks=0}
    const scale=leg.hold?0:1/Math.max(.001,d)
    const weave=leg.weave&&ticks>34&&d>2?Math.floor(ticks/8)%2?1:-1:0
    return {x:dx*scale,z:weave||dz*scale,yaw:leg.weave?Math.PI/2:0,walk:!!leg.walk,sprint:!!leg.sprint,
      strafe:!!leg.strafe||!!leg.interact,crouch:!!leg.crouch,
      jump:first&&!!leg.jump,vault:first&&!!leg.vault,interact:first&&!!leg.interact}
  }
}
