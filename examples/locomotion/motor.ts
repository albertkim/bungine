import {MathUtils} from 'three'
import type {Vec3} from '@bungine/renderer/animation'
import {horizons} from './library.ts'

export type Surface={height:number,normal:Vec3,kind?:'flat'|'slope'|'stairs'|'deck'}
export type WorldQuery={
  capsuleRadius:number
  sampleGround(x:number,z:number,refY:number):Surface
  sampleFoot(x:number,z:number,refY:number):Surface
  resolveCapsule(x:number,y:number,z:number,radius:number,height:number):{x:number,z:number}
  /** Optional hook for custom per-location capsule radius (e.g. demo table clearance). */
  capsuleRadiusAt?(x:number,y:number,z:number,inputX:number,inputZ:number):number
}

export type MotorConfig={
  walkSpeed:number
  runSpeed:number
  sprintSpeed:number
  crouchWalkSpeed:number
  crouchJogSpeed:number
  aimWalkSpeed:number
  aimRunSpeed:number
  gravity:number
}

export const defaultMotorConfig:MotorConfig={
  walkSpeed:1.5,
  runSpeed:3.8,
  sprintSpeed:6.8,
  crouchWalkSpeed:1.55,
  crouchJogSpeed:2.45,
  aimWalkSpeed:1.25,
  aimRunSpeed:3.2,
  gravity:9.81,
}

export type MotorIntent={
  x:number
  z:number
  gait:'walk'|'run'|'sprint'
  crouch:boolean
  aiming:boolean
  aimYaw:number
  facingYaw?:number
  speedScale:number
  responsiveness:number
}

export type RootMotionStep={
  dx:number
  dz:number
  spin:number
  remainingYaw:number
  support:boolean
  loop:boolean
  committed:boolean
  cut?:boolean
  strideScale:number
}

const degree=Math.PI/180
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)

/** Shared movement step used by both real motor integration and trajectory forecasting. */
function stepMotorModel(
  vx:number,vz:number,yaw:number,turnRate:number,
  goalSpeed:number,travelYaw:number,facingYaw:number,
  aiming:boolean,reversing:boolean,r:number,dt:number
){
  const err=wrap(facingYaw-yaw)
  const spd=Math.hypot(vx,vz)
  const fastFrac=MathUtils.clamp((spd-1.2)/4.2,0,1)
  const maxYaw=aiming?5.8+.6*r:reversing?3.4+4.2*r:
    MathUtils.lerp(2.6,1.3,fastFrac)+r*MathUtils.lerp(4.4,5.2,fastFrac)
  const gain=aiming?14:reversing?4.8+5.2*r:MathUtils.lerp(4.0,2.8,fastFrac)+r*7.5
  const wantTurn=clamp(err*gain,maxYaw)
  const nextTurn=turnRate+(wantTurn-turnRate)*(1-Math.exp(-dt*(aiming?20:10+12*r)))
  let nextYaw=yaw,finalTurn=nextTurn
  if(Math.abs(err)<=Math.abs(nextTurn*dt)&&err*nextTurn>=0){
    nextYaw=facingYaw;finalTurn=0
  }else{
    nextYaw=wrap(yaw+nextTurn*dt)
  }

  const alignScale=!aiming&&reversing?1-MathUtils.smoothstep(Math.abs(err),.55,2.2)*.75:1
  const gx=goalSpeed*alignScale*Math.sin(travelYaw),gz=goalSpeed*alignScale*Math.cos(travelYaw)
  const braking=!goalSpeed||reversing||goalSpeed<spd-.4
  const accelRate=aiming?9+7*r:(braking?5.5:4.5)+11*r
  const k=1-Math.exp(-dt*accelRate)
  let nextVx=vx+(gx-vx)*k,nextVz=vz+(gz-vz)*k
  if(!goalSpeed&&Math.hypot(nextVx,nextVz)<.02){nextVx=0;nextVz=0}
  return {vx:nextVx,vz:nextVz,yaw:nextYaw,turnRate:finalTurn}
}

/** Game-controlled physics capsule with one unified movement/forecast model.
 * Preserves within-stride lateral sway & root rotation on aligned straight loops so
 * planted shoes never slip sideways, while honoring requested speed (including partial input).
 */
export function createMotor(world:WorldQuery,initial?:Partial<MotorConfig>){
  const config:MotorConfig={...defaultMotorConfig,...initial}
  let x=0,y=0,z=0,yaw=0,vx=0,vy=0,vz=0,speed=0,turnRate=0
  let backward=false,aimSprint=false,goalSpeed=0,travelYaw=0,facingYaw=0,turnError=0,reversing=false
  let lastTravel=0,lastGoal=0,grade=0

  function reset(startX=0,startZ=0,heading=0){
    x=startX;z=startZ;yaw=heading
    y=world.sampleGround(x,z,Infinity).height
    vx=vy=vz=speed=turnRate=goalSpeed=turnError=lastGoal=grade=0
    travelYaw=facingYaw=lastTravel=heading
    backward=aimSprint=reversing=false
  }

  /** Explicit handoff when a root-motion action (vault, clamber, dash-slash) drives the capsule. */
  function override(nx:number,ny:number,nz:number,nyaw:number,nvx:number,nvy:number,nvz:number){
    x=nx;y=ny;z=nz;yaw=nyaw;vx=nvx;vy=nvy;vz=nvz
    speed=Math.hypot(vx,vz)
    turnRate=0
  }

  function resolveGround(nx:number,nz:number,inputX:number,inputZ:number,crouch:boolean){
    const radius=world.capsuleRadiusAt?world.capsuleRadiusAt(x,y,z,inputX,inputZ):world.capsuleRadius
    const next=world.resolveCapsule(nx,y,nz,radius,crouch?1.25:1.78)
    const floor=world.sampleGround(next.x,next.z,y).height
    return {x:next.x,z:next.z,floor}
  }

  /** Integrate one airborne/landing physics tick using the injected WorldQuery. */
  function stepAir(dt:number,inFlight:boolean){
    const next=world.resolveCapsule(x+vx*dt,y,z+vz*dt,world.capsuleRadius,1.78)
    let nx=next.x,nz=next.z,ny=y,nvy=vy
    const floor=world.sampleGround(nx,nz,ny).height
    let landed=false,impactSpeed=0,fellOff=false
    if(inFlight){
      ny+=dt*(nvy-.5*config.gravity*dt)
      nvy-=config.gravity*dt
      if(ny<=floor+.003&&nvy<0){
        landed=true
        impactSpeed=-nvy
        ny=floor;nvy=0
      }
    }else if(ny-floor>.09){
      fellOff=true
    }else{
      ny=floor
    }
    return {nx,nz,ny,nvy,floor,landed,impactSpeed,fellOff}
  }

  /** Compute desired speeds, facing and turn errors from game intent before motion matching. */
  function prepare(intent:MotorIntent){
    const strength=Math.min(1,Math.hypot(intent.x,intent.z))
    const travel=strength?Math.atan2(intent.x,intent.z):intent.facingYaw??yaw
    const rel=wrap(travel-intent.aimYaw),side=Math.abs(rel)
    const walk=intent.gait==='walk'
    const forward=Math.max(0,Math.cos(rel))
    aimSprint=intent.aiming&&intent.gait==='sprint'&&!intent.crouch&&strength>.1&&forward>.55

    const aimMove=walk?config.aimWalkSpeed:aimSprint?config.sprintSpeed:
      MathUtils.lerp(1.7,config.aimRunSpeed,forward*forward)
    const freeMove=intent.gait==='walk'?config.walkSpeed:
      intent.gait==='sprint'?config.sprintSpeed:config.runSpeed
    const crouchMove=walk?config.crouchWalkSpeed:config.crouchJogSpeed
    const baseTarget=intent.crouch?crouchMove:intent.aiming?aimMove:freeMove
    goalSpeed=strength*baseTarget*intent.speedScale

    backward=intent.aiming&&!intent.crouch&&goalSpeed>=.15&&side>(backward?92:108)*degree
    const limit=(intent.crouch?28:43)*degree
    const opening=goalSpeed<.15?(intent.crouch?-22:-28)*degree:clamp(backward?wrap(rel-Math.PI):rel,limit)
    facingYaw=intent.aiming&&!aimSprint?intent.aimYaw+opening:travel
    travelYaw=travel
    turnError=wrap(facingYaw-yaw)

    const gx=goalSpeed*Math.sin(travel),gz=goalSpeed*Math.cos(travel)
    const dot=speed>.25&&goalSpeed>.25?(vx*gx+vz*gz)/(speed*goalSpeed):1
    const freeMoveMode=!intent.aiming
    reversing=freeMoveMode&&speed>.7&&goalSpeed>.25&&(dot<-.35||Math.abs(turnError)>2.0||
      (lastGoal>.3&&Math.abs(wrap(travel-lastTravel))>2.0))
    lastTravel=travel;lastGoal=goalSpeed
  }

  /** Advance grounded movement, preserving within-stride sway on aligned loops and blending Feel cleanly. */
  function stepGround(dt:number,intent:MotorIntent,root?:RootMotionStep){
    const r=intent.responsiveness
    const tactical=intent.aiming&&!aimSprint
    const freeMoveMode=!intent.aiming&&!intent.crouch

    // 1. Unified motor model step (matches forecast() exactly).
    const m=stepMotorModel(vx,vz,yaw,turnRate,goalSpeed,travelYaw,facingYaw,tactical,reversing,r,dt)

    let nextVx=m.vx,nextVz=m.vz,nextYaw=m.yaw,nextTurn=m.turnRate
    const turnInPlace=!intent.aiming&&goalSpeed<.15&&!!root
    if((freeMoveMode||turnInPlace)&&root){
      const cos=Math.cos(yaw),sin=Math.sin(yaw)
      const s=root.strideScale
      // Rotate the clip's exact local (dx, dz) by current yaw WITHOUT stripping within-stride sway!
      const rootVx=(cos*root.dx+sin*root.dz)*s/dt
      const rootVz=(-sin*root.dx+cos*root.dz)*s/dt
      const rootSpd=Math.hypot(rootVx,rootVz)
      const rootSpinRate=root.spin/dt

      // Preserve authored remaining rotation on one-shot cuts; on looping arcs steer only the
      // deficit beyond the arc's own spin so we never double-count spin rate.
      const residualErr=root.committed&&!root.loop?wrap(turnError-root.remainingYaw):turnError
      const steerAuth=root.support?1:r*r
      const moveGate=goalSpeed>.15?Math.max(.35,MathUtils.smoothstep(Math.max(speed,rootSpd),0,MathUtils.lerp(.4,.1,r))):0
      const desiredYaw=goalSpeed>.1?clamp(residualErr*MathUtils.lerp(3.6,11,r),MathUtils.lerp(2.4,8.5,r))*moveGate:
        turnInPlace?clamp(turnError*MathUtils.lerp(1.5,6,r),MathUtils.lerp(.6,4,r))*steerAuth:0
      let groundedTurn=turnInPlace
        ?rootSpinRate+(Math.abs(rootSpinRate)<.15?desiredYaw:clamp(turnError*1.2,.4)*steerAuth)
        :root.loop&&root.committed
        ?rootSpinRate+(desiredYaw-rootSpinRate)*steerAuth*MathUtils.lerp(.65,1,r)
        :rootSpinRate+desiredYaw*steerAuth
      // Prevent overshooting target heading when not inside an authored turn.
      if(!root.committed&&Math.abs(turnError)<.08&&groundedTurn*turnError<0)groundedTurn=0

      const stalled=goalSpeed>.15&&rootSpd<.12
      const onAlignedLoop=root.loop&&!reversing&&Math.abs(turnError)<.35&&goalSpeed>.15&&!stalled&&!root.committed
      // On aligned straight loops (0.0 cm net drift), preserve 100% of within-stride root motion
      // so planted shoes stay locked to <1 mm at ALL Feel settings, while strideScale honors partial stick!
      // On authored cuts (root.cut), keep capsule coupled to the sped-up cut root motion so Snappy
      // turns stay crisp and athletic without ripping the capsule away from the planting foot.
      // On looping arcs (root.loop && root.committed), keep root stride & let Feel blend yaw smoothly!
      const onArcLoop=root.loop&&root.committed&&!reversing&&goalSpeed>.15&&!stalled
      const onCut=!!root.cut&&!stalled
      const velAlpha=onAlignedLoop||onCut?0:onArcLoop?MathUtils.lerp(0,.45,r):stalled?Math.max(.25,r*r):r*r
      const yawAlpha=onAlignedLoop?MathUtils.lerp(.15,.75,r):onCut?MathUtils.lerp(0,reversing?.14:.58,r):r*r

      nextVx=MathUtils.lerp(rootVx,m.vx,velAlpha)
      nextVz=MathUtils.lerp(rootVz,m.vz,velAlpha)
      if(!goalSpeed&&r<.5){
        const maxSpd=Math.max(0,speed-dt*MathUtils.lerp(.75,9,r))
        const tSpd=Math.hypot(nextVx,nextVz)
        if(tSpd>maxSpd&&tSpd>1e-4){nextVx*=maxSpd/tSpd;nextVz*=maxSpd/tSpd}
      }

      const wantTurn=clamp(MathUtils.lerp(groundedTurn,m.turnRate,yawAlpha),MathUtils.lerp(7.5,11.5,r))
      nextTurn=turnRate+(wantTurn-turnRate)*(1-Math.exp(-dt*(14+12*r)))
      if((!root.committed||r>=.6)&&Math.abs(turnError)<=Math.abs(nextTurn*dt)&&turnError*nextTurn>=0){
        nextYaw=facingYaw;nextTurn=0
      }else{
        nextYaw=wrap(yaw+nextTurn*dt)
      }
    }

    // Bound per-frame capsule velocity jump so rapid clip switches (e.g. pivot -> sprint or
    // rapid WASD mashing on Snappy) never teleport velocity in one frame while preserving
    // 100% of within-stride root sway on steady loops.
    const dvx=nextVx-vx,dvz=nextVz-vz
    const dv=Math.hypot(dvx,dvz)
    const maxStepDv=(!goalSpeed||reversing?MathUtils.lerp(18,34,r):MathUtils.lerp(14,28,r))*dt
    if(dv>maxStepDv&&dv>1e-5){
      nextVx=vx+dvx*(maxStepDv/dv)
      nextVz=vz+dvz*(maxStepDv/dv)
    }

    yaw=nextYaw;turnRate=nextTurn
    vx=nextVx;vz=nextVz
    if(!goalSpeed&&Math.hypot(vx,vz)<.02){vx=0;vz=0}

    const hit=resolveGround(x+vx*dt,z+vz*dt,intent.x,intent.z,intent.crouch)
    if(y-hit.floor>.09)return true

    const dx=hit.x-x,dz=hit.z-z,dy=hit.floor-y
    const stepDist=Math.hypot(dx,dz)
    vx=dx/dt;vz=dz/dt;vy=0
    speed=Math.hypot(vx,vz)
    grade=stepDist>.001?dy/stepDist:0
    x=hit.x;y=hit.floor;z=hit.z
    return false
  }

  /** Analytical trajectory forecast using the exact same stepMotorModel as stepGround. */
  function forecast(r:number,aiming:boolean,maxHubSpeed=4.8){
    // Cap query speed to the library's native top hub speed; playRate scales above that.
    const queryGoal=Math.min(goalSpeed,maxHubSpeed)
    const scale=speed>maxHubSpeed?maxHubSpeed/speed:1
    let svx=vx*scale,svz=vz*scale,syaw=yaw,sturn=turnRate
    const c=Math.cos(yaw),s=Math.sin(yaw)
    const stepDt=.05
    let simT=0,px=0,pz=0,height=y

    return horizons.map(horizon=>{
      while(simT<horizon-1e-4){
        const h=Math.min(stepDt,horizon-simT)
        const next=stepMotorModel(svx,svz,syaw,sturn,queryGoal,travelYaw,facingYaw,aiming,reversing,r,h)
        svx=next.vx;svz=next.vz;syaw=next.yaw;sturn=next.turnRate
        px+=svx*h;pz+=svz*h
        simT+=h
      }
      height=world.sampleGround(x+px,z+pz,height).height
      const climb=aiming&&queryGoal>1.5?.18:.24
      const rise=Math.min(height-y,climb*Math.hypot(px,pz))
      const relTurn=wrap(syaw-yaw)
      return {horizon,position:[c*px-s*pz,rise,s*px+c*pz],facing:[Math.sin(relTurn),Math.cos(relTurn)]}
    })
  }

  reset()
  return {
    config,reset,prepare,stepGround,stepAir,forecast,override,resolveGround,
    get x(){return x},get y(){return y},get z(){return z},
    get yaw(){return yaw},set yaw(v:number){yaw=v},
    get vx(){return vx},set vx(v:number){vx=v},
    get vy(){return vy},set vy(v:number){vy=v},
    get vz(){return vz},set vz(v:number){vz=v},
    get speed(){return speed},
    get goalSpeed(){return goalSpeed},
    get travelYaw(){return travelYaw},
    get facingYaw(){return facingYaw},
    get turnError(){return turnError},
    get turnRate(){return turnRate},
    get backward(){return backward},
    get aimSprint(){return aimSprint},
    get reversing(){return reversing},
    get grade(){return grade},
  }
}
export type Motor=ReturnType<typeof createMotor>
