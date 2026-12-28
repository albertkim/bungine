import {blocked,emptyEquipment,movementInput,updateEquipment,wall,type Equipment} from './equipment.ts'
import {advanceClamber,startClamber,type Clamber} from './clamber.ts'
import {createMotionWarp} from '@bungine/renderer/animation/warping'

export const dt=1/60
const gravity=17
export const loadTicks=11
export const recoveryTicks=17
export const jumpVelocity=(speed:number)=>speed>1?6.18:6
export const course={halfWidth:12,halfDepth:15}
export const platform={left:4,right:8,start:-6,top:0,end:4,height:1.5,steps:10,tread:0.5}
export const uneven={left:-9,right:-3,start:-10,end:10}
export const hurdle={x:0,z:3,width:3,depth:0.45,height:0.75}
export const bench={x:-7,z:12,width:2.4,depth:0.6,height:0.46}
export const crateSize=0.55
export const crateGrip={x:.255,y:.325,z:-.04}
const radius=0.3,stepHeight=0.2

export const stairTop=platform.end-.45,stairBottom=platform.end+platform.steps*platform.tread

export function stairs(x:number,z:number){
  return x>=platform.left&&x<=platform.right&&z>=stairTop&&z<=stairBottom
}

export function ground(x:number,z:number){
  const p=platform,u=uneven
  if(x>=p.left&&x<=p.right&&z>=p.start){
    if(z<p.top)return p.height*(z-p.start)/(p.top-p.start)
    if(z<p.end)return p.height
    const steps=1+Math.floor((z-p.end)/p.tread)
    return p.height*Math.max(0,1-steps/p.steps)
  }
  if(x>u.left&&x<u.right&&z>u.start&&z<u.end){
    const across=Math.sin(Math.PI*(x-u.left)/(u.right-u.left))
    const along=Math.sin(Math.PI*(z-u.start)/(u.end-u.start))
    return across*along*(0.32+0.22*Math.sin(1.7*z+0.7*x))
  }
  return 0
}

/** World-space movement, camera yaw in radians. Jump, vault and interact fire once per press. */
export type MotorInput={
  aim?:boolean,pitch?:number,cover?:boolean
  x:number,z:number,yaw:number,strafe:boolean,walk:boolean,sprint:boolean,
  jump:boolean,crouch:boolean,interact:boolean,vault:boolean
}

export const walkSpeed={athletic:1.275,heels:1.46}
export type Style=keyof typeof walkSpeed
export type Motor=Equipment & {
  style:Style
  x:number,y:number,z:number,vx:number,vy:number,vz:number,yaw:number,yawRate:number,side:number,sideAge:number,shuffle:boolean,diagonal:boolean,ax:number,az:number,
  clamber:Clamber|null
  grounded:boolean,crouched:boolean,carrying:boolean,landingSpeed:number,
  crateX:number,crateY:number,crateZ:number,crateYaw:number,handling:number,
  /** Negative outside jumps, zero through takeoff and flight, then ticks since landing. */
  runningJump:number,windup:number,vault:number|null,vaultStart:number,vaultTick:number,vaultTicks:number,vaultEnd:number,vaultSpeed:number,vaultTravel?:(phase:number)=>number,jumpSpeed:number
}

export function createMotor(style:Style='athletic'):Motor{
  return {
    ...emptyEquipment(),style,x:0,y:0,z:-10,vx:0,vy:0,vz:0,yaw:0,yawRate:0,side:0,sideAge:1,shuffle:false,diagonal:false,ax:0,az:0,
    clamber:null,grounded:true,crouched:false,carrying:false,landingSpeed:0,
    crateX:-1,crateY:0,crateZ:-8,crateYaw:0,handling:0,
    runningJump:-1,windup:0,vault:null,vaultStart:0,vaultTick:0,vaultTicks:0,vaultEnd:0,vaultSpeed:0,jumpSpeed:0
  }
}

function overlaps(x:number,z:number,r:number,box:typeof hurdle){
  return Math.abs(x-box.x)<r+box.width/2&&Math.abs(z-box.z)<r+box.depth/2
}

function floor(m:Motor,x:number,z:number){
  const y=overlaps(x,z,radius,hurdle)?hurdle.height:overlaps(x,z,radius,bench)?bench.height:ground(x,z)
  if(!m.carrying&&Math.abs(x-m.crateX)<radius+crateSize/2&&Math.abs(z-m.crateZ)<radius+crateSize/2)
    return Math.max(y,m.crateY+crateSize)
  return y
}

function interact(m:Motor){
  if(!m.carrying){
    if(Math.hypot(m.x-m.crateX,m.z-m.crateZ)<1.6&&Math.abs(m.y-m.crateY)<.1)m.handling=1
    return
  }
  const x=m.x+Math.sin(m.yaw)*.59,z=m.z+Math.cos(m.yaw)*.59,r=crateSize/2
  if(Math.abs(x)>course.halfWidth-r||Math.abs(z)>course.halfDepth-r||
    blocked(x,z,r)||overlaps(x,z,r,hurdle)||overlaps(x,z,r,bench))return
  const y=ground(x,z)
  if(Math.abs(y-m.y)>stepHeight)return
  for(const dx of [-r,r])for(const dz of [-r,r])if(Math.abs(ground(x+dx,z+dz)-y)>0.01)return
  m.crateX=x
  m.crateZ=z
  m.crateY=y
  m.handling=-1
}

// Positive countdown for pickup, negative for release. Stop at arm's reach
// before committing the hands. A blocked approach cancels the interaction.
function handle(m:Motor){
  const incoming=Math.hypot(m.vx,m.vz)
  m.vx=m.vz=m.ax=m.az=m.yawRate=0
  if(m.handling===1){
    const x=m.crateX-m.x,z=m.crateZ-m.z,d=Math.hypot(x,z)
    const angle=Math.atan2(x,z)-m.yaw
    const turn=Math.atan2(Math.sin(angle),Math.cos(angle))
    m.yaw+=Math.max(-.16,Math.min(.16,turn))
    if(Math.abs(turn)>.16)return
    if(d>.6){
      const step=Math.min(dt*Math.min(incoming+.17,1.65,Math.sqrt(12*(d-.59))),d-.59)/d
      const nx=m.x+x*step,nz=m.z+z*step
      if(blocked(nx,nz,radius)||Math.abs(floor(m,nx,nz)-m.y)>.1){m.handling=0;return}
      m.x=nx;m.z=nz
      m.vx=x*step/dt;m.vz=z*step/dt
      return
    }
  }
  m.handling=Math.sign(m.handling)*Math.max(0,Math.abs(m.handling)-dt/.96)
  if(!m.handling){
    m.carrying=!m.carrying
    m.crateYaw=m.yaw
  }
}

function startVault(m:Motor){
  const offset=m.z-hurdle.z
  if(m.windup||m.carrying||m.crouched||m.y!==0||Math.abs(offset)>1.4||
    Math.abs(m.x-hurdle.x)>hurdle.width/2||Math.cos(m.yaw)*Math.sign(offset)>-0.5)return
  const end=hurdle.z-Math.sign(offset)*Math.max(.98,Math.abs(offset))
  if(Math.abs(m.x-m.crateX)<radius+crateSize/2&&Math.abs(end-m.crateZ)<radius+crateSize/2+1)return
  m.runningJump=-1
  m.ax=m.az=m.yawRate=0
  m.vault=0
  m.yaw+=Math.atan2(-Math.sign(offset)*Math.sin(-m.yaw),-Math.sign(offset)*Math.cos(m.yaw))
  m.vaultStart=m.z
  m.vaultSpeed=Math.max(0,-Math.sign(offset)*m.vz)
  m.vaultEnd=end
  m.vaultTick=0
  const duration=.86-.13*Math.min(1,m.vaultSpeed/3.15)
  m.vaultTicks=Math.round(Math.min(duration,Math.max(.60,Math.abs(end-m.z)/m.vaultSpeed))/dt)
  // Face the rail throughout support. Warp only travel along its normal.
  const travel=Math.sign(end-m.z)*Math.min(m.vaultSpeed*m.vaultTicks*dt,1.25*Math.abs(end-m.z))
  const {x,y,z,yaw}=m
  const warp=createMotionWarp(0,1,{x,y,z:z+travel,yaw},{x,y,z:end,yaw})
  m.vaultTravel=t=>warp(t,{x,y,z:z+travel*t,yaw}).z
  m.grounded=false
  m.vx=0
}

// Reserve part of the approach for the last foot plant. Late sprint inputs
// have less runway, so shorten the plant rather than crossing the rail on foot.
export function pushPhase(m:Motor){
  const run=Math.abs(m.vaultStart-hurdle.z)
  const runway=Math.max(0,run-.55)
  const speed=Math.max(m.vaultSpeed,Math.abs(m.vaultEnd-m.vaultStart)/(m.vaultTicks*dt))
  return Math.min(.21,.52/(speed*m.vaultTicks*dt),runway/(speed*m.vaultTicks*dt))
}

function advanceVault(m:Motor){
  const t=++m.vaultTick/m.vaultTicks
  const distance=m.vaultEnd-m.vaultStart
  const z=m.vaultTravel!(t)
  const push=pushPhase(m)
  const flight=Math.max(0,(t-push)/(1-push))
  const y=4*flight*(1-flight)*hurdle.height
  m.vz=t===1?Math.sign(distance)*m.vaultSpeed:(z-m.z)/dt
  m.vy=(y-m.y)/dt
  m.z=z
  m.y=y
  m.vault=t
  if(t===1){
    m.vault=null
    m.vaultTravel=undefined
    m.grounded=true
    m.landingSpeed=-m.vy
    m.vy=0
  }
}

export function stepMotor(m:Motor,input:MotorInput){
  m.landingSpeed=0
  updateEquipment(m,input)
  input=movementInput(m,input)
  if(input.vault)startClamber(m)
  if(m.clamber){advanceClamber(m,input.x*m.clamber.direction);return}
  if(m.runningJump>=0){
    if(m.grounded&&!m.windup&&++m.runningJump>=recoveryTicks)m.runningJump=-1
  }
  if(m.grounded){
    if(input.interact&&!m.windup&&!m.handling)interact(m)
    if(m.handling){m.runningJump=-1;handle(m);return}
    m.crouched=input.crouch
    if(input.vault)startVault(m)
  }
  if(m.vault!==null){
    advanceVault(m)
    return
  }

  const length=Math.hypot(input.x,input.z)
  const pace=Math.min(1,Math.hypot(m.vx,m.vz)/5.55)
  // Repeated lateral taps are weight transfers. A held direction still turns
  // the runner into travel. Keep this history in the motor for prediction.
  const across=input.x*Math.cos(input.yaw)-input.z*Math.sin(input.yaw)
  const ahead=input.x*Math.sin(input.yaw)+input.z*Math.cos(input.yaw)
  const side=Math.abs(across)>.55*Math.max(1,length)?Math.sign(across):0
  m.sideAge+=dt
  if(side&&side!==m.side){
    const alternating=m.side!==0&&m.sideAge<.48&&Math.cos(m.yaw-input.yaw)>0
    m.diagonal=alternating&&ahead>.35
    m.shuffle=alternating&&Math.abs(ahead)<.35
    m.side=side
    m.sideAge=0
  }
  // Keep the forward stride through a gap between A and D.
  if(m.sideAge>.48||ahead<=.35||!length)m.diagonal=false
  if(m.sideAge>.48||Math.abs(ahead)>.35)m.shuffle=false
  const strafe=input.strafe||m.shuffle||m.diagonal
  const oldYaw=m.yaw
  if(strafe||length>0){
    const target=strafe?input.yaw:Math.atan2(input.x,input.z)
    const turn=Math.atan2(Math.sin(target-m.yaw),Math.cos(target-m.yaw))
    // Carry angular velocity between ticks. Tight turns need a slower stride.
    const cap=!m.grounded?2.4:strafe?7:5.1-1.8*pace+3.1*(1-pace)*Math.max(0,-Math.cos(turn))
    const response=16-4*pace
    m.yawRate+=(turn*response-2*m.yawRate)*response*dt
    m.yawRate=Math.max(-cap,Math.min(cap,m.yawRate))
    m.yaw+=m.yawRate*dt
  }else m.yawRate=0
  const lateral=strafe&&Math.abs(across)>Math.max(.6,Math.abs(ahead)*1.2)
  const backward=strafe&&input.x*Math.sin(input.yaw)+input.z*Math.cos(input.yaw)<0
  const speed=m.crouched?1.25:input.walk?(stairs(m.x,m.z)?.84:m.exchange||m.cover||m.aim||m.carrying||lateral||backward?1.6:walkSpeed[m.style]):m.carrying?2.25:lateral?1.75:backward?3.1:input.sprint?5.55:3.15
  const alignment=length?(input.x*Math.sin(m.yaw)+input.z*Math.cos(m.yaw))/length:1
  const follow=!strafe&&length>0&&m.grounded&&!m.windup
  const reversing=length>0&&input.x*m.vx+input.z*m.vz<-.5*length*Math.hypot(m.vx,m.vz)
  // Redirect momentum with the planted turn, braking before taking the opposite stride.
  if(follow){
    const carry=(m.yaw-oldYaw)*.88,c=Math.cos(carry),s=Math.sin(carry)
    const {vx,vz,ax,az}=m
    m.vx=c*vx+s*vz;m.vz=c*vz-s*vx
    m.ax=c*ax+s*az;m.az=c*az-s*ax
  }
  const scale=speed/Math.max(1,length)
  // Damped velocity response. Forecasting uses the same acceleration history.
  if(!m.grounded||m.windup||input.jump){
    // Releasing movement in flight does not brake. Steering can only
    // change horizontal velocity by a small amount each tick.
    m.ax=m.az=0
    if(length){
      const dx=input.x*scale-m.vx,dz=input.z*scale-m.vz
      const gain=Math.min(1,2.4*dt/Math.max(.001,Math.hypot(dx,dz)))
      m.vx+=dx*gain
      m.vz+=dz*gain
    }
  }else{
    const steering=strafe&&ahead>0&&Math.abs(across)<.1
    const gain=Math.max(0,Math.min(1,(alignment+.42)/.88))
    const brake=reversing&&Math.hypot(m.vx,m.vz)>.14
    const drive=brake?0:scale*(follow||steering?gain*gain*(3-2*gain):1)
    const response=!length?10:brake?17:strafe?19:14
    const tx=follow?Math.sin(m.yaw)*length:input.x,tz=follow?Math.cos(m.yaw)*length:input.z
    m.ax+=((tx*drive-m.vx)*response-2*m.ax)*response*dt
    m.az+=((tz*drive-m.vz)*response-2*m.az)*response*dt
    m.vx+=m.ax*dt
    m.vz+=m.az*dt
    if(!length&&Math.hypot(m.vx,m.vz)<.015)m.vx=m.vz=m.ax=m.az=0
  }
  if(input.jump&&m.grounded&&!m.windup&&!m.crouched&&!m.carrying){
    m.windup=loadTicks+1
    m.jumpSpeed=Math.max(0,m.vx*Math.sin(m.yaw)+m.vz*Math.cos(m.yaw))
    m.runningJump=0
  }
  if(m.windup)m.windup--
  if(m.windup===1&&m.grounded){
    m.windup=0
    m.vy=jumpVelocity(m.jumpSpeed)
    m.grounded=false
  }

  // Resolve each axis separately so diagonal movement slides along walls.
  const x=m.x+m.vx*dt,z=m.z+m.vz*dt
  const limit=m.y+(m.grounded?stepHeight:0)
  if(!blocked(x,m.z,radius)&&(!m.cover||Math.abs(x-wall.x)<=wall.width/2-.25)&&Math.abs(x)<=course.halfWidth-radius&&floor(m,x,m.z)<=limit)m.x=x
  else m.vx=m.ax=0
  if(!blocked(m.x,z,radius)&&Math.abs(z)<=course.halfDepth-radius&&floor(m,m.x,z)<=limit)m.z=z
  else m.vz=m.az=0
  const surface=floor(m,m.x,m.z)
  m.vy-=gravity*dt
  m.y+=m.vy*dt
  if(m.y<=surface||(m.grounded&&m.y-surface<=stepHeight)){
    if(!m.grounded){
      m.landingSpeed=-m.vy
      if(m.runningJump>=0)m.runningJump=0
    }
    m.y=surface
    m.vy=0
    m.grounded=true
  }else m.grounded=false
  if(m.carrying){
    m.crateX=m.x+Math.sin(m.yaw)*.465
    m.crateZ=m.z+Math.cos(m.yaw)*.465
    m.crateYaw=m.yaw
    m.crateY=m.y+(m.crouched?.42:.76)
  }
}

export function forecast(m:Motor,input:MotorInput,ticks:number){
  const future={...m}
  const held={...input,jump:false,interact:false,vault:false,cover:false}
  for(let i=0;i<ticks;i++)stepMotor(future,i===0?input:held)
  return future
}
