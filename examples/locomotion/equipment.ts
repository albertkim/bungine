import type {InteractionTransform} from '@bungine/renderer/animation/interactions'
import type {Motor,MotorInput} from './motor.ts'

export const weapons=['rifle','pistol','sabre','longsword'] as const
export type Weapon=typeof weapons[number]
export const racks=weapons.map((kind,i)=>{
  const x=[1.3,4.25,7.45,9.25][i],z=-8.15
  const gun=i<2,h=Math.SQRT1_2
  const dock:InteractionTransform={position:[x-[.14,.035,.20,.20][i],1.11,z],
    rotation:gun?[0,h,0,h]:[0,0,-h,h]}
  return {kind,x,z,dock}
})
const standOff=.55
export const wall={x:9.75,z:-4.5,width:3.4,depth:.34,height:1.24}
export type Equipment={
  weapon:Weapon|null
  exchange:'take'|'return'|null
  aligned:boolean
  approachTicks:number
  progress:number
  aim:number
  pitch:number
  cover:number
}
export function emptyEquipment():Equipment{
  return {weapon:null,exchange:null,aligned:false,approachTicks:0,progress:0,aim:0,pitch:0,cover:0}
}

export function blocked(x:number,z:number,r:number){
  if(Math.abs(x-wall.x)<wall.width/2+r&&Math.abs(z-wall.z)<wall.depth/2+r)return true
  return racks.some(p=>Math.abs(x-p.x)<.65+r&&Math.abs(z-p.z)<.16+r)
}

function available(m:Motor){
  return m.grounded&&!m.windup&&!m.handling&&!m.carrying&&m.runningJump<0&&m.vault===null&&!m.clamber&&!m.exchange
}
export function nearbyRack(m:Motor){
  if(m.cover||!available(m))return
  return racks.find(p=>(!m.weapon||m.weapon===p.kind)&&Math.abs(m.x-p.x)<.79&&m.z<p.z&&p.z-m.z<1.65)
}
export function nearCover(m:Motor){
  return m.weapon!=='sabre'&&m.weapon!=='longsword'&&available(m)&&Math.abs(m.x-wall.x)<=wall.width/2-.25&&Math.abs(m.z-wall.z)<1.85
}

export function equipmentHint(m:Motor,touch:boolean){
  const use=touch?'Pick / drop':'E'
  if(m.exchange)return (m.exchange==='take'?'Picking up ':'Returning ')+m.weapon
  const rack=nearbyRack(m)
  if(rack)return use+'  ·  '+ (m.weapon?'Return ':'Pick up ')+rack.kind
  if(m.cover)return touch?'Cover to leave  ·  Aim to rise':'F  ·  Leave cover     T  ·  Rise'
  if(nearCover(m))return touch?'Tap Cover':'F  ·  Take cover'
  if(!m.weapon&&m.z<-9.7&&Math.abs(m.x)<1)return 'Equipment  ←  '+use+' at a stand'
  if(m.weapon&&touch)return m.weapon+'  ·  '+use+' at stand to return'
  if(m.weapon)return m.weapon+'   ·   Hold T to '+(m.weapon==='rifle'||m.weapon==='pistol'?'aim':'guard')+'   ·   E at stand to return'
}

// Advance button edges once per tick. The forecast copies only scalar state.
export function updateEquipment(m:Motor,input:MotorInput){
  if(input.cover&&(m.cover||nearCover(m)))m.cover=m.cover?0:Math.sign(wall.z-m.z)
  const aiming=(m.weapon||m.cover)&&!m.exchange&&input.aim
  m.aim=Math.min(1,Math.max(0,m.aim+(aiming?1:-1)/16))
  const pitch=Math.max(-.32,Math.min(m.cover?.06:.36,(input.pitch??.24)-.24))
  m.pitch+=.18*(pitch-m.pitch)
  if(m.exchange){
    if(!m.aligned){
      const rack=racks.find(p=>p.kind===m.weapon)!
      if(Math.hypot(rack.x-m.x,rack.z-standOff-m.z)<.025&&Math.cos(m.yaw)>.999&&Math.hypot(m.vx,m.vz)<.12){
        m.aligned=true
        m.progress=0
      }else if(++m.approachTicks>180){
        // A dropped case can obstruct the route to a stand.
        if(m.exchange==='take')m.weapon=null
        m.exchange=null
        m.progress=0
      }
    }else if((m.progress+=1/64)>=1){
      if(m.exchange==='return')m.weapon=null
      m.exchange=null
      m.progress=0
      m.aligned=false
    }
    return
  }
  if(input.interact){
    const rack=nearbyRack(m)
    if(rack){
      m.exchange=m.weapon?'return':'take'
      m.weapon=rack.kind
      m.approachTicks=0
      m.progress=0
      m.aligned=false
    }
  }
}

export function movementInput(m:Motor,input:MotorInput):MotorInput{
  if(!m.weapon&&!m.cover)return input
  const held={...input,interact:false,jump:false,vault:false,cover:false}
  if(m.exchange){
    const rack=racks.find(p=>p.kind===m.weapon)!
    const dx=rack.x-m.x,dz=rack.z-standOff-m.z
    const scale=m.aligned?0:Math.min(4,1/Math.max(.01,Math.hypot(dx,dz)))
    const clearance=m.weapon==='longsword'||m.weapon==='sabre'?1.48:1.33
    const retreat=m.exchange==='take'&&m.progress>.5&&m.z>rack.z-clearance
    return {...held,x:dx*scale*(m.exchange==='return'?1.85-1.52*Math.min(1,Math.abs(dz)*2):1),z:retreat?-Math.min(1,(m.z-rack.z+clearance)*3.4):dz*scale,yaw:0,strafe:true,walk:true,crouch:false,sprint:false}
  }
  if(m.cover){
    const edge=wall.width/2-.25
    const x=Math.abs(m.x-wall.x)>=edge&&(m.x-wall.x)*input.x>0?0:input.x
    const z=Math.max(-1,Math.min(1,(wall.z-m.cover*1.27-m.z)*4))
    return {...held,x,z:Math.abs(z)<.02?0:z,yaw:m.cover>0?0:Math.PI,strafe:true,walk:true,sprint:false,crouch:!input.aim}
  }
  return input.aim?{...held,strafe:true,walk:true,sprint:false}:held
}
