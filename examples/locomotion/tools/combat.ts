import {Euler,Quaternion,Vector3} from 'three'
import {createPose,forwardKinematics} from '@bungine/renderer/animation'
import {createLimbSolver} from '@bungine/renderer/animation/ik'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {bindGround,clipFromPoses,type GroundConstraint} from '../../../pipeline/animation-clips/src/cook.ts'
import type {createRig} from '../rig.ts'
import type {Take} from '../library.ts'
import {foregrip,grip,palm,reach} from '../props.ts'
import {track,type Key} from './traversal.ts'

type Rig=ReturnType<typeof createRig>
const sides=['left','right'] as const
type Side=typeof sides[number]
const rad=Math.PI/180
const rotation=(x:number,y=0,z=0)=>new Quaternion().setFromEuler(new Euler(x*rad,y*rad,z*rad,'YXZ'))
const fingers=['Index','Middle','Ring','Little']

function frame({skeleton,heel,ball,toe,maxToeFlex}:Rig,f:number){
  const pose=createPose(skeleton),solve=createLimbSolver(skeleton)
  const pumps=heel[1]<-.12
  const c=(...keys:Key[])=>track(f,...keys)
  function joint(name:string,pitch:number,yaw=0,roll=0){
    rotation(pitch,yaw,roll).toArray(pose.rotations,4*skeleton.index(name))
  }
  function body(x:number,y:number,z:number){
    pose.translations.set([x,y+(pumps?.062:0),z],3*skeleton.index('pelvis'))
  }
  function hand(side:Side,...keys:Key[]){
    const s=side==='left'?1:-1
    joint(side+'Thumb',8,-s*24,-s*.47*track(f-.6,...keys))
    for(const [i,name] of fingers.entries()){
      const t=f-.32*i
      joint(side+name,2*i-3,0,-s*track(t,...keys)*(.87+i*.04))
      joint(side+name+'Tip',0,0,-s*track(t-.8,...keys)*(1+.055*i))
    }
  }
  // Foot targets include the root track. Roll about the actual shoe contact
  // and articulate the toe separately, respecting the much shorter pump stop.
  function foot(side:Side,x:number,y:number,z:number,yaw:number,pitch:number,curl:number,plant:boolean){
    const bend=Math.min(maxToeFlex/rad,curl),q=rotation(pitch,yaw)
    const hinge=new Vector3(0,heel[1]+.02,ball[2])
    const low=Math.min(new Vector3(...heel).applyQuaternion(q).y,...[ball,toe].map(p=>
      new Vector3(...p).sub(hinge).applyQuaternion(rotation(-bend)).add(hinge).applyQuaternion(q).y))
    joint(side+'Toe',-bend)
    const a=yaw*rad
    solve(pose,[side+'Hip',side+'Knee',side+'Ankle'],[x,y+.001-low,z],{
      orientation:q.toArray(),pole:[x+Math.sin(a),.51,z+Math.cos(a)],limits:true})
    pose.curves[side==='left'?0:1]=Number(plant)
  }
  function stance(){
    body(0,.908,-.023)
    foot('left',.238,0,.126,7,0,0,true)
    foot('right',-.231,0,-.112,-13,0,0,true)
  }
  return {pose,f,c,pumps,body,joint,hand,foot,stance}
}
type Frame=ReturnType<typeof frame>

// Pitch the entire shoulder girdle. The hands keep their neutral relationship
// through the additive blend, including the short impulse back into the stock.
function carbine({c,pumps,stance,joint,hand,pose}:Frame,pitch:number){
  stance()
  joint('spine',c([0,4,0],[2,1.9,-.8,.4],[7,4.6,0],[14,4,0]))
  joint('chest',c([0,4,0,-1],[1.5,.5,-1.8,.2],[6,4.7,0],[13,4,0]))
  joint('neck',c([0,-3,0],[3,-1,0],[8,-3.6,0],[14,-3,0]),0,6)
  joint('head',c([0,-5,0],[4,-6,0],[10,-4.6,0],[14,-5,0]),0,2)
  joint('rightClavicle',0,6,c([0,-3,0],[2,-5,0],[8,-2.5,0],[12,-3,0]))
  joint('leftClavicle',0,-24,c([0,-4,0],[3,-2,0],[9,-4.3,0],[14,-4,0]))
  const origin=new Vector3(0,pumps?1.01:.952,-.023)
  const angle=rotation(c([0,0,-3],[2,-6,-2,.5],[7,1,0],[14,0,0]))
  const point=new Vector3(-.113,pumps?.31:.35,pumps?.302:.328).add(origin)
  point.z+=c([0,0,-.027],[2,-.047,-.019,.004],[8,.005,0],[14,0,0])
  reach(pose,'right',point,angle.clone().multiply(grip.carbine.clone().invert()),palm,new Vector3(-.39,-1,-.09))
  reach(pose,'left',new Vector3(...foregrip.position).applyQuaternion(angle).add(point),
    angle.multiply(new Quaternion(...foregrip.rotation)),foregrip.palm!,new Vector3(.18,-1,-.1))
  if(pitch){
    joint('spine',4-pitch*.26)
    joint('chest',4-pitch*.33)
    for(const side of sides){
      const i=4*pose.skeleton.index(side+'Clavicle')
      rotation(-pitch*.41).multiply(new Quaternion().fromArray(pose.rotations,i)).toArray(pose.rotations,i)
    }
  }
  hand('right',[0,77,0],[1,84,4,-1],[9,77,0])
  hand('left',[0,75,0],[4,81,0],[12,75,0])
}

function guard({joint,hand,stance}:Frame,sword:boolean,raised=false){
  stance()
  joint('spine',4,-4)
  joint('chest',5,-6)
  joint('neck',-6,5)
  joint('head',-3,5)
  joint('rightClavicle',0,-5,6)
  joint('leftClavicle',0,-12,-4)
  joint('rightShoulder',sword?5:-18,13,-23)
  joint('rightElbow',sword?-45:-81)
  joint('rightWrist',sword?29:-3,sword?-23:6,10)
  if(raised){
    joint('rightShoulder',-5,12,-17)
    joint('rightElbow',-85)
    joint('rightWrist',24,-11,3)
  }
  joint('leftShoulder',-22,-16,16)
  joint('leftElbow',-91)
  joint('leftWrist',-3,-8,5)
  hand('left',[0,sword?17:52,0])
  hand('right',[0,sword?78:51,0])
}

function pickup({c,joint,stance,hand}:Frame){
  stance()
  joint('spine',c([0,2,0],[7,12,2.4],[12,18,0],[22,1,-.6],[27,-2,0],[33,3,0]),
    c([0,0,0],[12,8,0],[24,-8,0],[33,-4,0]))
  joint('chest',c([0,2,0],[9,12,1.4],[14,16,0],[24,-1,0],[33,4,0]),
    c([0,0,0],[13,7,0],[26,-10,0],[33,-4,0]),c([0,1,0],[14,7,0],[28,-2,0],[33,0,0]))
  joint('neck',c([0,0,0],[6,6,0],[15,-7,0],[26,2,0],[33,-3,0]),-11)
  joint('head',c([0,-1,0],[8,10,0],[18,-6,0],[28,3,0],[33,-4,0]),
    c([0,0,0],[10,-17,0],[20,-7,1],[33,9,0]))
  joint('rightClavicle',c([0,0,0],[13,-6,0],[23,5,0],[33,0,0]),
    c([0,0,0],[14,18,0],[26,-9,0],[33,-5,0]),c([0,5,0],[14,9,0],[22,-6,0],[33,6,0]))
  joint('rightShoulder',c([0,3,0],[8,-37,-5],[14,-57,-2,1],[21,-44,5],[29,21,0],[33,17,0]),
    c([0,0,0],[14,-9,0],[26,12,0],[33,5,0]),c([0,-6,0],[12,-15,0],[24,-21,0],[33,-13,0]))
  joint('rightElbow',c([0,-15,0],[7,-43,0],[15,-18,3,-3],[22,-73,0],[31,-32,0],[33,-33,0]))
  joint('rightWrist',c([0,0,0],[11,22,0],[15,15,-1,-4],[22,-4,0],[31,26,0],[33,23,0]),
    c([0,0,0],[15,38,0],[27,-19,0],[33,-14,0]),c([0,0,0],[12,12,0],[25,-8,0],[33,-4,0]))
  hand('right',[0,19,0],[11,4,0],[14,51,27],[15,79,19,0],[22,76,0],[33,78,0])
  joint('leftClavicle',0,c([0,-3,0],[14,12,0],[30,-12,0]),c([0,-5,0],[12,-12,0],[30,-4,0]))
  joint('leftShoulder',c([0,4,0],[13,32,0],[29,-25,0],[33,-22,0]),-12,c([0,6,0],[12,24,0],[33,16,0]))
  joint('leftElbow',c([0,-16,0],[14,-30,0],[30,-95,0],[33,-91,0]))
  joint('leftWrist',c([0,2,0],[16,-13,0],[29,7,0],[33,-3,0]),-8,5)
  hand('left',[0,19,0],[17,10,0],[30,24,0],[33,17,0])
}

// Coil, launch off the right toe, cut across the lead knee, brake, then hold.
// World-space shoe tracks keep the planted foot still as the root accelerates.
function slash({pose,f,c,body,joint,hand,foot}:Frame){
  pose.translations[2]=c([0,0,0],[8,.022,.008],[12,.145,.067],[18,.844,.139],[21,1.147,.056],
    [26,1.288,.011],[32,1.318,0],[44,1.285,0],[58,1.285,0])
  body(c([0,0,0],[8,-.074,0],[16,.011,.009],[22,.066,0],[30,.034,-.006],[39,-.027,0],[47,0,0],[58,0,0]),
    c([0,.908,0],[5,.766,-.047],[9,.612,0],[15,.733,.019],[18,.766,0],[20,.734,-.027,-.046],
      [23,.659,0],[29,.765,0],[35,.731,0],[45,.811,0],[51,.791,0],[58,.796,0]),
    c([0,-.023,0],[8,-.082,0],[15,.047,.01],[20,.092,0],[32,.017,-.004],[45,-.045,0],[58,-.037,0]))
  joint('pelvis',c([0,0,0],[8,18,0],[14,10,-2],[20,4,-.6,1],[23,9,0],[30,2,0],[39,7,0],[49,3,0]),
    c([0,0,0],[8,-18,0],[14,-13,5],[18,19,7,2],[22,25,0],[31,13,-2],[42,-8,0],[50,-3,0]),
    c([0,0,0],[9,0,0],[16,-4,0],[22,-7,0],[29,3,0],[43,0,0]))
  joint('spine',c([0,4,0],[10,14,0],[18,6,-1],[24,1,0],[35,10,0],[46,0,0],[54,3,0]),
    c([0,-4,0],[10,-12,0],[14,-16,0],[17,-5,7],[20,14,5,3],[24,21,0],[33,9,-4],[43,-9,0],[52,-4,0]),
    c([0,0,0],[10,-4,0],[17,-6,0],[25,2,0],[39,0,0]))
  joint('chest',c([0,5,0],[11,10,0],[19,3,-1],[26,-4,0],[36,8,0],[47,-2,0],[56,2,0]),
    c([0,-6,0],[11,-9,0],[15,-17,0],[18,-4,6],[21,17,6,2],[26,23,0],[34,4,-4],[45,-11,0],[54,-5,0]),
    c([0,0,0],[10,-5,0],[15,6,0],[20,-7,-1],[26,-3,0],[38,4,0],[49,0,0]))
  joint('neck',c([0,-6,0],[11,-17,0],[20,-8,1],[28,2,0],[37,-11,0],[49,-3,0]),
    c([0,5,0],[12,22,0],[19,-6,-8],[25,-34,0],[36,-2,3],[46,13,0],[55,6,0]))
  joint('head',c([0,-3,0],[12,-16,0],[21,-5,1],[29,1,0],[38,-7,0],[51,-5,0]),
    c([0,5,0],[13,18,0],[18,-6,-7],[24,-28,0],[34,-8,4],[44,12,0],[53,6,0]))
  joint('rightClavicle',c([0,0,0],[13,7,0],[19,-7,-1],[28,2,0],[45,0,0]),
    c([0,-5,0],[14,-22,0],[20,21,6,2],[25,27,0],[37,-4,-1],[46,-11,0],[56,-6,0]),
    c([0,6,0],[11,5,0],[17,-12,0],[21,-6,2],[32,10,0],[46,3,0],[54,5,0]))
  joint('rightShoulder',c([0,5,0],[9,13,2],[15,37,0],[18,-12,-19],[21,-49,-3,-1],
    [23,-50,0],[26,-27,0],[30,-31,0],[35,-21,6],[43,6,2],[50,17,0],[58,15,0]),
    c([0,13,0],[10,41,0],[14,32,-4],[18,-31,0],[20,-27,7],[23,9,10],[27,31,0],[35,-17,0],[45,28,0],[55,20,0]),
    c([0,-23,0],[9,-72,-2],[12,-79,0],[17,-43,0],[20,-46,-4],[22,-62,-7,-4],[26,-75,0],
      [30,-37,14],[35,19,0],[43,-39,-2],[47,-43,0],[56,-41,0]))
  joint('rightElbow',c([0,-45,0],[10,-64,0],[15,-12,0],[18,-19,0],[20,-10,5,0],
    [25,-13,-2],[30,-25,-4],[35,-63,0],[43,-42,3],[49,-33,0],[56,-37,0]))
  joint('rightWrist',c([0,29,0],[9,26,0],[15,30,0],[18,23,0],[21,32,3,0],[27,33,0],[35,27,0],[46,33,0],[56,31,0]),
    c([0,-23,0],[11,-8,0],[16,-21,0],[18,9,0],[20,-1,0],[25,18,0],[31,-64,-4],
      [35,-68,0],[42,-65,0],[54,-67,0]),
    c([0,10,0],[10,25,0],[17,-3,0],[20,24,9],[22,31,0],[26,9,-6],[32,-11,0],[39,12,0],[49,15,0]))
  hand('right',[0,78,0],[11,82,0],[17,76,0],[22,86,4,-1],[33,78,0],[51,73,0])
  joint('leftClavicle',c([0,0,0],[12,-5,0],[21,7,0],[37,-4,0],[51,0,0]),
    c([0,-12,0],[12,-24,0],[21,19,0],[33,-14,0],[43,-8,0]),
    c([0,-4,0],[11,-9,0],[20,13,0],[34,-11,0],[47,6,0],[56,4,0]))
  joint('leftShoulder',c([0,-22,0],[10,-41,0],[16,-22,4],[21,31,0],[26,15,-6],[34,-33,0],[45,-20,0],[55,-24,0]),
    c([0,-16,0],[11,10,0],[20,24,0],[32,-27,0],[46,-7,0]),
    c([0,16,0],[10,28,0],[19,64,0],[26,41,-4],[34,19,0],[44,45,0],[54,37,0]))
  joint('leftElbow',c([0,-91,0],[11,-103,0],[20,-34,0],[28,-56,-4],[37,-81,-4],[45,-119,0],[54,-110,0]))
  joint('leftWrist',c([0,-3,0],[13,14,0],[21,-18,0],[35,11,0],[46,-8,0],[56,-4,0]),
    c([0,-8,0],[12,18,0],[22,-27,0],[36,-6,0],[45,36,0],[55,32,0]),c([0,5,0],[16,19,0],[31,-4,0],[47,13,0]))
  hand('left',[0,17,0],[12,35,0],[22,8,0],[36,27,0],[46,3,0],[56,8,0])
  foot('left',c([0,.238,0],[10,.238,0],[15,.153,0],[20,.185,.004,0],[37,.185,0],[44,.493,0]),
    c([0,0,0],[10,0,0,.015],[15,.169,0],[20,0,-.054,0],[37,0,0],[40,.057,0],[44,0,-.019,0]),
    c([0,.126,0],[10,.126,0],[16,1.009,.24],[20,1.603,.026,0],[37,1.603,0],[44,1.462,0]),
    c([0,7,0],[10,7,0],[16,-1,0],[20,8,0],[37,8,0],[44,21,0]),
    c([0,0,0],[9,3,0],[13,22,0],[18,-10,0],[21,0,0],[38,0,0],[41,6,0],[44,0,0]),
    c([0,0,0],[12,13,0],[17,-3,0],[21,0,0],[40,5,0],[44,0,0]),f<=10||f>=20&&f<=37||f>=44)
  foot('right',c([0,-.231,0],[13,-.231,0],[19,-.159,0],[24,-.18,0],[32,-.18,0],[39,-.48,0]),
    c([0,0,0],[13,0,0,.012],[18,.155,0],[24,0,-.031,0],[32,0,0],[35,.067,0],[39,0,-.024,0]),
    c([0,-.112,0],[13,-.112,0],[19,.392,.11],[24,.766,.012,0],[32,.766,0],[39,1.147,0]),
    c([0,-13,0],[13,-13,0],[20,-4,0],[24,-10,0],[32,-10,0],[39,-23,0]),
    c([0,0,0],[9,0,0],[15,41,6],[18,52,0],[24,24,-3],[31,14,0],[35,24,0],[40,0,0]),
    c([0,0,0],[10,0,0],[15,24,0],[21,8,0],[25,18,0],[36,9,0],[40,0,0]),f<=13||f>=24&&f<=32||f>=39)
}

// One cycle has two independent contacts. A constant world-space stance
// alternates with a fast recovery. Lateral steps open, then gather, never pass.
// Keep the stance foot on its own side even at maximum running extension.
function strafe({pose,f,pumps,body,foot,joint,hand}:Frame,length:number,run:boolean,sideways:number,back:boolean,speed:number){
  const t=f*48/length
  const c=(...keys:Key[])=>track(t,...keys)
  const distance=speed*length/60
  const dx=sideways*distance,dz=sideways?0:back?-distance:distance
  pose.translations.set([dx*t/48,0,dz*t/48])
  // Trainers reach their dorsiflexion stop on the long backward plant.
  // Keep the pelvis higher at compression, then settle before full extension.
  const height=!pumps&&run&&back
    ?c([0,.915,-.005],[5,.894,0],[14,.909,.003],[21,.926,0],[24,.915,-.005],[29,.894,0],[38,.909,.003],[45,.926,0],[48,.915,-.005])
    :run?c([0,.883,-.006],[5,.842,0],[14,.878,.007],[21,.909,0],[24,.883,-.006],[29,.845,0],[38,.882,.006],[45,.909,0],[48,.883,-.006])
    :c([0,.888,-.003],[4,.877,0],[16,.914,0],[24,.888,-.003],[28,.875,0],[40,.912,0],[48,.888,-.003])
  body(c([0,.004,.005],[10,.038,0],[22,.003,-.005],[34,-.036,0],[48,.004,.005]),height+(!pumps&&!run&&!sideways?.023:0),
    c([0,-.023,.001],[9,-.013,0],[18,-.032,0],[31,-.015,0],[41,-.031,0],[48,-.023,.001]))
  joint('pelvis',c([0,4,-.2],[6,3,0],[16,6,0],[29,3,0],[40,6,0],[48,4,-.2]),
    c([0,-3,0],[12,0,.39],[24,3,0],[36,0,-.4],[48,-3,0]),
    c([0,-1,.33],[8,2,0],[20,0,-.32],[32,-3,0],[43,-2,.21],[48,-1,.33]))
  joint('spine',c([0,3,0],[11,6,0],[23,3,0],[35,5,0],[48,3,0]),c([0,2,.08],[3,2.4,0],[26,-2,0],[48,2,.08]))
  joint('chest',c([0,3,-.12],[6,2,0],[17,4,0],[29,2,0],[41,4,0],[48,3,-.12]),c([0,4,.13],[5,4.3,0],[28,-4,0],[48,4,.13]))
  joint('neck',c([0,-5,0],[12,-7,0],[24,-5,0],[36,-6,0],[48,-5,0]))
  joint('head',c([0,-4,.1],[7,-3,0],[20,-5,0],[30,-3,0],[42,-5,0],[48,-4,.1]))
  for(const [i,side] of sides.entries()){
    const s=i?-1:1,u=(t+24*i)%48,k=(...keys:Key[])=>track(u,...keys)
    const release=run?20:26
    const travel=k([0,release/96,-1/48],[release,-release/96,-1/48,-.013],
      [release+3,-release/96-.022,0],[run?34:37,.012,run?.029:.043],[45,release/96+.027,0],[48,release/96,-1/48])
    const lift=run?k([0,0,-.015,0],[20,0,0,.008],[26,.068,.012],[32,.115,0],[40,.08,-.008],[48,0,-.015])
      :k([0,0,-.008,0],[26,0,0,.005],[31,.036,.006],[36,.057,0],[43,.039,-.006],[48,0,-.008])
    const width=sideways?(run?.293:.264):.157
    const reach=t/48+travel
    const pitch=k([0,0,0],[release,0,0],[release+6,back?-6:run?23:12,0],[43,back?10:-6,0],[48,0,0])
    const curl=k([0,0,0],[release,0,0],[release+4,run?13:8,0],[41,-2,0],[48,0,0])
    foot(side,s*width+dx*reach,lift,s*(sideways?.026:.012)+dz*reach,
      s*k([0,9,0],[release,9,0],[release+8,14,0],[46,9,0]),pitch,curl,u<=release)
    joint(side+'Clavicle',0,s*k([0,-7,-.2],[4,-8,0],[27,6,0],[48,-7,-.2]),-s*5)
    joint(side+'Shoulder',k([0,8,.4],[5,10,0],[28,-30,0],[48,8,.4]),-s*10,s*14)
    joint(side+'Elbow',k([0,-68,1],[7,-61,0],[30,-95,0],[48,-68,1]))
    joint(side+'Wrist',k([0,4,0],[13,9,0],[33,-5,0],[48,4,0]),s*6,s*3)
    hand(side,[0,33,0],[length*.36,45,0],[length*.85,33,0])
  }
}

export function authorCombat(rig:Rig,ground:GroundConstraint){
  const {skeleton}=rig,{clearFloor}=bindGround(skeleton,ground)
  function take(name:string,length:number,animate:(sample:Frame)=>void,gait:Take['gait']='idle',speed=0){
    const loop=gait!=='idle'
    const poses=Array.from({length:length*4+1},(_,i)=>{
      const sample=frame(rig,i/4)
      animate(sample)
      const {pose}=sample
      applyJointLimits(pose)
      clearFloor(pose,forwardKinematics(pose))
      return pose
    })
    const clip=clipFromPoses(skeleton,name,poses,240)
    const metadata:Omit<Take,'clip'|'loop'>={family:loop?'strafe':'combat',gait,lead:1,angle:0,speed,offset:0}
    return {clip,loop,metadata}
  }
  const clips=[
    take('combatReady',2,s=>guard(s,false)),take('katanaCarry',2,s=>guard(s,true)),
    take('katanaGuard',2,s=>guard(s,true,true)),take('tablePickup',33,pickup),take('katanaSlash',58,slash),
    take('carbineAimNeutral',2,s=>carbine(s,0)),take('carbineAimUp',2,s=>carbine(s,35)),
    take('carbineAimDown',2,s=>carbine(s,-35)),take('carbineRecoil',14,s=>carbine(s,0))
  ]
  for(const gait of ['walk','run'] as const){
    const run=gait==='run',length=run?32:48
    for(const [suffix,side] of [['Forward',0],['Back',0],['StrafeLeft',1],['StrafeRight',-1]] as const){
      const speed=side?(run?1.65:.9):run?2.4:1.2
      clips.push(take(gait+suffix,length,s=>strafe(s,length,run,side,suffix==='Back',speed),gait,speed))
    }
  }
  return clips
}
