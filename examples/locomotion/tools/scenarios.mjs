import {racks,wall} from '../equipment.ts'
import {equipmentRoute,route} from '../route.ts'
import {ground} from '../motor.ts'

// World-space inputs. Each run starts with fresh motor, playback and measurement history.
function drive(ticks,command,x=0,z=-10,yaw=0){
  return motor=>{
    Object.assign(motor,{x,z,y:ground(x,z),yaw})
    let frame=0
    return ()=>frame<ticks?{x:0,z:0,yaw,walk:false,sprint:false,strafe:false,crouch:false,
      jump:false,vault:false,interact:false,...command(frame++)}:null
  }
}
const alternate=t=>Math.floor(t/9)%2?1:-1
export const scenarios={
  course:()=>route(),
  walk:drive(420,t=>({z:t>=60&&t<342?1:0,walk:true})),
  ...Object.fromEntries(racks.map(({kind,x,z})=>[kind,drive(405,t=>({
    interact:t===0||t===247,aim:t>=136&&t<226,pitch:.24+.14*Math.sin(t*.065),
    x:t>=161&&t<185?1:t>=185&&t<209?-1:0,strafe:true,walk:true
  }),x,z-.95)])),
  ...Object.fromEntries([1,-1].map(sign=>['cover-'+(sign>0?'front':'back'),
    drive(234,t=>({cover:t===0||t===200,aim:t>=104&&t<164,
      x:t>=40&&t<84?sign:0}),wall.x,wall.z-sign*1.65,sign>0?0:Math.PI)])),
  'rifle-cover':drive(805,equipmentRoute,racks[0].x,racks[0].z-.92),
  reversal:drive(180,t=>({z:t<80?1:-1,sprint:true})),
  'turn-left':drive(185,t=>t<90?{z:1}:{x:1}),
  'side-taps':drive(180,t=>({x:alternate(t),strafe:true})),
  'forward-taps':drive(180,t=>({x:alternate(t),z:1,strafe:true})),
  'sprint-stop':drive(170,t=>({z:t<85?1:0,sprint:true})),
  'stairs-up':drive(540,()=>({z:-1,walk:true}),6,12.388,Math.PI),
  'stairs-down':drive(540,()=>({z:1,walk:true}),6,.548)
}
