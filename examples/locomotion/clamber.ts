import type {createFeet} from './feet.ts'
import {MathUtils,Quaternion,Vector3} from 'three'
import {pivotContact} from '@bungine/renderer/animation/ik'
import {blend,forwardKinematics,copyPose,createPose,type Pose} from '@bungine/renderer/animation'
import {createInteraction} from '@bungine/renderer/animation/interactions'
import {rig,fingers,sides} from './rig.ts'
import {placeFoot,type ObserveReach} from './posture.ts'
import {crateSize,dt,platform,type Motor} from './motor.ts'

const {smoothstep}=MathUtils
// Authored timeline at 45 keys/s, evaluated by the 60 Hz motor.
const pace=45/60
export const deckStrike=75
const ticks=90,exit=.83,exitSpeed=1.65

export type Clamber={
  edge:number,direction:number,gap:number,turn:number,height:number,carry:number,tick:number,phase:number
}

export function canClamber(m:Motor){
  if(m.clamber||m.vault!==null||m.handling||m.carrying||m.windup||m.crouched||
    m.z<platform.top+.5||m.z>platform.end-.5)return false
  const direction=Math.sign(Math.sin(m.yaw))
  if(Math.abs(Math.sin(m.yaw))<.75)return false
  const edge=direction>0?platform.left:platform.right
  const gap=(edge-m.x)*direction
  if(gap<0||gap>.78+MathUtils.clamp(m.vx*direction*.09,0,.48))return false
  if(m.grounded?m.y!==0:m.runningJump<0||m.vy<0||m.y>.49||gap>.65)return false
  // Reserve the whole landing stride and the space occupied by both elbows.
  const crate=(m.crateX-edge)*direction
  return Math.abs(m.crateZ-m.z)>.43+crateSize/2||crate< -gap-.3-crateSize/2||crate>exit+.32+crateSize/2
}

export function startClamber(m:Motor){
  if(!canClamber(m))return
  const direction=Math.sign(Math.sin(m.yaw))
  const edge=direction>0?platform.left:platform.right
  const turn=direction*Math.PI/2-m.yaw
  m.clamber={edge,direction,gap:(edge-m.x)*direction,height:m.y,carry:0,
    turn:Math.atan2(Math.sin(turn),Math.cos(turn)),tick:0,phase:0}
  m.grounded=m.shuffle=m.diagonal=false
  m.runningJump=-1
  m.ax=m.az=m.vz=m.yawRate=0
}

export function advanceClamber(m:Motor,forward:number){
  const c=m.clamber!,tick=c.tick+pace
  const phase=tick/ticks
  // Vertical impulse first. Cross the lip only after the hips and lead knee clear it.
  const approach=smoothstep(phase,0,.16)
  const follow=MathUtils.clamp(forward,0,1)
  const carry=c.carry+follow*exitSpeed*dt*smoothstep(tick,73,88)
  const x=c.edge+c.direction*(-c.gap+approach*(c.gap-.64)+.335*smoothstep(tick,11,42)+(.305+exit)*smoothstep(tick,35,ticks)+carry)
  const y=c.height+(.87-c.height)*smoothstep(tick,c.height?0:13,42)+(platform.height-.87)*smoothstep(tick,43,81)
  m.vx=(x-m.x)/dt
  m.vy=(y-m.y)/dt
  m.x=x
  m.y=y
  m.yaw+=c.turn*(approach-smoothstep(c.phase,0,.16))
  // Forecasting copies the motor shallowly. Never mutate the shared state.
  m.clamber=tick===ticks?null:{...c,tick,phase,carry}
  if(!m.clamber){
    m.grounded=true
    m.vx=exitSpeed*c.direction*follow
    m.vy=0
  }
}

const X=new Vector3(1,0,0),Y=new Vector3(0,1,0),Z=new Vector3(0,0,1)
const pitch=(angle:number)=>new Quaternion().setFromAxisAngle(X,angle)
const yaw=(angle:number)=>new Quaternion().setFromAxisAngle(Y,angle)
const roll=(angle:number)=>new Quaternion().setFromAxisAngle(Z,angle)
const hands=sides.map(side=>createInteraction(rig,[side+'Arm',side+'ForeArm',side+'Hand']))
const body=createPose(rig),entryModel=createPose(rig)

export function poseClamber(p:Pose,m:Motor,observe:ObserveReach|undefined,entry:Pose,feet:ReturnType<typeof createFeet>){
  const c=m.clamber!,t=c.tick
  const rise=(a:number,b:number)=>smoothstep(t,a,b)
  const lip=(c.edge-m.x)*c.direction,top=platform.height-m.y
  const drive=rise(9,38),stand=rise(53,78),reach=rise(1,14)
  const fold=rise(22,52)*(1-stand)
  const hip=.16+.42*drive+.1*fold-.46*stand
  const chest=.41+.63*drive+.31*fold-.78*stand-.123*Math.sin(Math.PI*rise(31,53))**2
  const gaze=.04+.49*rise(14,31)-.51*rise(49,78)
  const twist=.045*fold-.12*rise(57,76)
  // Load the opposite shoulder as each hand changes grip.
  const support=Math.sin(Math.PI*rise(26,34))**2-Math.sin(Math.PI*rise(32,40))**2+Math.sin(Math.PI*rise(37,47))**2
  copyPose(rig.rest,body)
  body.translations.set([-.051*support+.045*rise(42,59)*(1-rise(60,76)),.96-.089*Math.sin(Math.PI*reach)**2+.025*Math.sin(Math.PI*rise(39,58))**2-.023*Math.sin(Math.PI*rise(47,61))**2,-.104*Math.sin(Math.PI*rise(18,54))])
  const set=(name:string,q:Quaternion)=>q.toArray(body.rotations,4*rig.index(name))
  set('Hips',yaw(-twist).multiply(pitch(hip)))
  for(const name of ['Spine1','Spine2','Chest'])set(name,pitch((chest-hip)/3).multiply(yaw(twist/3)).multiply(roll(.05*support)))
  for(const name of ['Neck1','Neck2','Head'])set(name,pitch((gaze-chest)/3))

  // The left knee leads the drive. Tuck the heel away from the corner until
  // the knee clears, then land the shoe and roll onto its toe as the hips pass.
  const step=rise(46,55.5),toe=rise(59,76),swing=rise(76,92)
  const lift=rise(30,51),push=rise(12,27)
  const leftY=.28+.505*push+.91*lift+.023*Math.sin(Math.PI*rise(43,50))**2-.114*rise(48,53)+.119*toe+.009*Math.sin(Math.PI*toe)+.41*swing
  const leftZ=-.56+.342*push-.246*Math.sin(Math.PI*rise(29,43))+.371*step+.080*toe+.57*swing
  const leftPitch=.29-.78*push+1.11*rise(30,41)-.62*rise(41,52)+.83*toe
  const pull=rise(13,29),trail=rise(27,62),pass=rise(54,deckStrike)
  const rightY=.201+.046*Math.sin(Math.PI*reach)+.427*pull+1.133*trail+.042*Math.sin(Math.PI*rise(29,38))**2-.175*rise(64,deckStrike)
  const rightZ=-.74+.521*pull-.364*rise(30,44)+.456*rise(44.5,57)+.968*pass
  const rightPitch=.84-1.3*pull+1.65*rise(30,53)-1.34*rise(55,deckStrike)+.15*rise(deckStrike,82)

  const regrip=rise(29,38),release=rise(42,55),free=rise(55,71)
  const press=rise(15,30)*(1-regrip)
  for(const [i,side] of sides.entries()){
    const s=i===0?1:-1
    set(side+'Leg',pitch(-1.3))
    set(side+'Shin',pitch(1.4))
    const knee=s===1?.82*lift*(1-step):1.16*rise(41,54)*(1-pass)*(1-rise(46,61))
    const tuck=Math.sin(Math.PI*rise(49,69))**2
    const spread=i?.74*rise(40,47)*(1-rise(45,57))-.06*tuck:.97*rise(31,39)*(1-rise(41,45))
    const footYaw=i?-.72*rise(41,49)*(1-rise(56,68)):.11*step
    placeFoot(body,s,[s*(i?.14-.064*tuck:.13),(i?rightY:leftY)-m.y,lip+(i?rightZ:leftZ)],
      yaw(footYaw).multiply(pitch(i?rightPitch:leftPitch)),1,[s*(.127+spread),.96+knee,lip+1+1.2*swing])

    // Shift each grip while the opposite hand is loaded. The palms stay
    // horizontal through the press and roll off the fingertips over the top.
    const shift=rise(27.5+i*6,33.5+i*6)
    const move=i===0?rise(37,45):rise(48,56)
    const liftHand=shift>0&&shift<1?.055*Math.sin(Math.PI*shift):move>0&&move<1?.069*Math.sin(Math.PI*move)**2:0
    set(side+'Shoulder',yaw(-s*(.26-.37*press-.235*free)).multiply(roll(-s*.15)))
    set(side+'Arm',roll(-s*1.1).multiply(yaw(s*.4)).slerp(pitch(-chest+(s===1?-.215:.57)).multiply(roll(-s*1.32)),free))
    set(side+'ForeArm',yaw(-s*1.35).slerp(yaw(-s*(s===1?1.47:1.06)),free))
    const peel=rise(i?51:53,i?56:60)
    const width=.29+.099*shift+(i?0:.054)*Math.sin(Math.PI*rise(37,46))**2
      -(i?.019:.042)*move+.112*Math.sin(Math.PI*free)**2+.143*(1-rise(7,15))
    const height=.026+.175*(1-rise(10,15))-.373*(1-rise(2,10))+liftHand+.068*peel+.49*free
    const depth=-.038+(.298-lip)*(1-rise(6,15))+.171*shift+(i?.363:.128+.235*rise(53,62))*move
    const elbow=.33+.26*(1-rise(3,14))+.38*regrip+.60*release+.96*(1-i)*Math.sin(Math.PI*rise(41,58))**2
    const hand=hands[i].solve(body,{position:[0,top,lip],rotation:[0,0,0,1]},
      {position:[s*width,height,depth],rotation:pitch(-.88*(1-rise(5,15))+.48*peel).multiply(yaw(-s*1.33)).toArray()},
      {pole:[s*elbow,1.16-m.y-.23*(1-rise(4,16)),lip-.08-.41*(1-rise(5,17))],weight:1-free,softZone:.024-.017*move})
    if(t>=15&&t<53&&!liftHand)observe?.(side+'Hand',hand)
  }
  feet.dress(body)
  fingers(body,.51*free,1-free,'both')
  if(t<14)blend(entry,body,reach,p)
  else blend(body,p,rise(deckStrike,ticks),p)
  if(t>=deckStrike){
    const weight=rise(deckStrike,79)*(1-rise(82,90))
    placeFoot(p,-1,[-.13,platform.height+feet.shoe.height-m.y,lip+.841],feet.incline,weight,[-.16,.6,1])
  }
  if(t<21&&c.height===0){
    const model=forwardKinematics(entry,entryModel),j=3*rig.index('RightFoot')
    const weight=rise(0,5)*(1-rise(15,21))
    const z=MathUtils.clamp(model.translations[j+2]-c.gap,-.94,-.46)
    feet.restToe(p,'RightToeBase',weight)
    const toe=pivotContact(p,'RightFoot','RightToeBase',[model.translations[j],feet.shoe.height-m.y,lip+z],
      feet.incline.toArray(),[1,0,0],.68*rise(8,17)*weight)
    placeFoot(p,-1,toe.position,new Quaternion().fromArray(toe.rotation),weight,[-.15,.55,1])
  }
}
