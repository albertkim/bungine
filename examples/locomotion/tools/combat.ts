import {Euler,Quaternion,Vector3} from 'three'
import {createPose,forwardKinematics} from '@bungine/renderer/animation'
import {createLimbSolver} from '@bungine/renderer/animation/ik'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {bindGround,clipFromPoses,type GroundConstraint} from '../../../pipeline/animation-clips/src/cook.ts'
import type {createRig} from '../rig.ts'
import {foregrip,grip,inHand,palm,pommel} from '../props.ts'
import {track,type Key} from './traversal.ts'

type Rig=ReturnType<typeof createRig>
const sides=['left','right'] as const
type Side=typeof sides[number]
const rad=Math.PI/180
const rotation=(x:number,y=0,z=0)=>new Quaternion().setFromEuler(new Euler(x*rad,y*rad,z*rad,'YXZ'))
const stanceHeight=.975
const fingers=['Index','Middle','Ring','Little']

function frame({skeleton,heel,ball,toe,maxToeFlex}:Rig,f:number){
  const pose=createPose(skeleton),solve=createLimbSolver(skeleton)
  const leftArm=createLimbSolver(skeleton,['leftShoulder','leftElbow','leftWrist'])
  const rightArm=createLimbSolver(skeleton,['rightShoulder','rightElbow','rightWrist'])
  const pumps=heel[1]<-.12
  const c=(...keys:Key[])=>track(f,...keys)
  // Leave a small margin for the grounding pass at the pump toe stop.
  const toeLimit=(maxToeFlex-.003)/rad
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
  function foot(side:Side,x:number,y:number,z:number,yaw:number,pitch:number,curl:number,plant:boolean,knee?:number){
    const bend=Math.min(maxToeFlex/rad,curl),q=rotation(pitch,yaw)
    const hinge=new Vector3(0,heel[1]+.02,ball[2])
    const low=Math.min(new Vector3(...heel).applyQuaternion(q).y,...[ball,toe].map(p=>
      new Vector3(...p).sub(hinge).applyQuaternion(rotation(-bend)).add(hinge).applyQuaternion(q).y))
    joint(side+'Toe',-bend)
    const a=(knee??yaw)*rad,ankleY=y+.001-low
    solve(pose,[side+'Hip',side+'Knee',side+'Ankle'],[x,ankleY,z],{
      orientation:q.toArray(),pole:[x+Math.sin(a),knee===undefined?.51:ankleY,z+Math.cos(a)],limits:true})
    pose.curves[side==='left'?0:1]=Number(plant)
  }
  // Slash tracks locate the flat shoe in world space. As the heel rises,
  // offset the ankle by the hinge arc so both forefoot probes stay put.
  // Aim the knee independently of shoe yaw as the hips turn past the foot.
  function step(side:Side,x:number,y:number,z:number,yaw:number,pitch:number,curl:number,plant:boolean,knee:number){
    const bend=Math.min(toeLimit,curl)
    const hinge=new Vector3(0,heel[1]+.02,ball[2])
    const shift=hinge.sub(hinge.clone().applyQuaternion(rotation(bend))).applyQuaternion(rotation(0,yaw))
    foot(side,x+shift.x,y,z+shift.z,yaw,pitch,bend,plant,knee)
  }
  function stance(){
    body(0,stanceHeight,-.023)
    foot('left',.15,0,.075,7,0,0,true)
    foot('right',-.15,0,-.075,-10,0,0,true)
  }
  return {pose,f,c,pumps,toeLimit,body,joint,hand,foot,step,stance,leftArm,rightArm}
}
type Frame=ReturnType<typeof frame>

// Pitch the entire shoulder girdle. The hands keep their neutral relationship
// through the additive blend, including the short impulse back into the stock.
function carbine({c,pumps,stance,joint,hand,pose,leftArm,rightArm}:Frame,pitch:number){
  stance()
  joint('spine',c([0,4,0],[2,1.9,-.8,.4],[7,4.6,0],[14,4,0]))
  joint('chest',c([0,4,0,-1],[1.5,.5,-1.8,.2],[6,4.7,0],[13,4,0]))
  joint('neck',c([0,-3,0],[3,-1,0],[8,-3.6,0],[14,-3,0]),0,6)
  joint('head',c([0,-5,0],[4,-6,0],[10,-4.6,0],[14,-5,0]),0,2)
  joint('rightClavicle',0,6,c([0,-3,0],[2,-5,0],[8,-2.5,0],[12,-3,0]))
  joint('leftClavicle',0,-24,c([0,-4,0],[3,-2,0],[9,-4.3,0],[14,-4,0]))
  const origin=new Vector3(0,stanceHeight+(pumps?.102:.044),-.023)
  const angle=rotation(c([0,0,-3],[2,-6,-2,.5],[7,1,0],[14,0,0]))
  const point=new Vector3(-.113,pumps?.31:.35,pumps?.302:.328).add(origin)
  point.z+=c([0,0,-.027],[2,-.047,-.019,.004],[8,.005,0],[14,0,0])
  rightArm.contact(pose,{position:point.toArray(),rotation:angle.clone().multiply(grip.carbine.clone().invert()).toArray(),offset:palm},
    {pole:[-.39,-1,-.09],limits:true})
  leftArm.contact(pose,{
    position:new Vector3(...foregrip.position).applyQuaternion(angle).add(point).toArray(),
    rotation:angle.multiply(new Quaternion(...foregrip.rotation)).toArray(),
    offset:foregrip.palm!
  },{pole:[.18,-1,-.1],limits:true})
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

function guard({pose,stance,joint,hand,leftArm}:Frame,sword:boolean,raised=false,rig?:Rig){
  stance()
  if(!sword){
    joint('spine',4,-4)
    joint('chest',5,-6)
    joint('neck',-6,5)
    joint('head',-3,5)
    joint('rightClavicle',0,-5,6)
    joint('leftClavicle',0,-12,-4)
    joint('rightShoulder',-18,13,-23)
    joint('rightElbow',-81)
    joint('rightWrist',-3,6,10)
    joint('leftShoulder',-22,-16,16)
    joint('leftElbow',-91)
    joint('leftWrist',-3,-8,5)
    hand('left',[0,52,0])
    hand('right',[0,51,0])
    return
  }
  if(!raised){
    // Sekiro calm shinobi carry: right arm hangs relaxed & poised at the right flank,
    // katana angling cleanly forward-right and slightly downward (~30 deg) so the blade
    // reads unmistakably from rear, side, and front cameras.
    joint('spine',3,-3)
    joint('chest',3,-4)
    joint('neck',-3,3)
    joint('head',-2,4)
    joint('rightClavicle',0,-3,2)
    joint('rightShoulder',6,-8,-15)
    joint('rightElbow',-32)
    joint('rightWrist',10,-16,6)
    joint('leftClavicle',0,-4,-2)
    joint('leftShoulder',4,6,13)
    joint('leftElbow',-20)
    joint('leftWrist',0,0,0)
    hand('left',[0,18,0])
    hand('right',[0,80,0])
    return
  }
  // Sample the opening two-handed samurai stance from the Kling combo (f=45),
  // standing proud and tall with hands extended slightly further forward so the
  // katana forms a clean, bold diagonal weapon line.
  const sampled=frame(rig!,45)
  slash(sampled,false)
  stance()
  for(const name of ['pelvis','spine','chest','neck','head','rightClavicle','leftClavicle',
    'rightShoulder','rightElbow','rightWrist','leftShoulder','leftElbow','leftWrist']){
    const i=4*pose.skeleton.index(name)
    pose.rotations.set(sampled.pose.rotations.subarray(i,i+4),i)
  }
  // Open posture slightly taller & extend right arm slightly further out in front.
  const tweak=(name:string,pitch:number,yaw=0,roll=0)=>{
    const i=4*pose.skeleton.index(name)
    new Quaternion().fromArray(pose.rotations,i).multiply(rotation(pitch,yaw,roll)).toArray(pose.rotations,i)
  }
  tweak('pelvis',-4,0,0)
  tweak('spine',-3,0,0)
  tweak('chest',-3,0,0)
  tweak('rightShoulder',-9,2,0)
  tweak('rightElbow',14,0,0)
  tweak('rightWrist',-4,0,0)
  for(const side of sides){
    for(const finger of ['Thumb',...fingers,...fingers.map(f=>f+'Tip')]){
      const i=4*pose.skeleton.index(side+finger)
      pose.rotations.set(sampled.pose.rotations.subarray(i,i+4),i)
    }
  }
  applyJointLimits(pose)
  const prop=inHand(forwardKinematics(pose),'katana')
  const propQ=new Quaternion(...prop.rotation)
  const pommelPos=new Vector3(...pommel.position).applyQuaternion(propQ).add(new Vector3(...prop.position))
  leftArm.contact(pose,{position:pommelPos.toArray(),rotation:propQ.clone().multiply(new Quaternion(...pommel.rotation)).toArray(),offset:pommel.palm!},
    {pole:[.71,-.68,-.18],limits:true,iterations:10,swivelRange:.14,tolerance:.0001})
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

// Both cuts use the 60 Hz scene clock. The deep stance at source frame
// 48 (tick 120) is shared by the unqueued recovery and the reverse cut.
function slash({pose,f,c,body,joint,hand,step,leftArm,pumps,toeLimit}:Frame,reverse:boolean){
  // Swing vectors keep the overhead and cross-body arcs continuous through
  // vertical. Apply axial twist in the bone's local frame.
  function swing(bone:string,pitch:number,roll:number,twist:number){
    const axis=new Vector3(pitch,0,roll)
    const angle=axis.length()*rad
    new Quaternion().setFromAxisAngle(axis.normalize(),angle).multiply(rotation(0,twist))
      .toArray(pose.rotations,4*pose.skeleton.index(bone))
  }


  // Keep the eyes on the opponent as the shoulders turn past the target.
  function gaze(pitch:number,yaw:number,roll:number){
    const neck=new Quaternion()
    for(const bone of ['pelvis','spine','chest','neck'])
      neck.multiply(new Quaternion().fromArray(pose.rotations,4*pose.skeleton.index(bone)))
    neck.invert().multiply(rotation(pitch,yaw,roll)).toArray(pose.rotations,4*pose.skeleton.index('head'))
  }

  // Preserve the moving socket velocity at both ends of each blend.
  // Stagger the wrist, elbow and shoulder as the fingers release.
  function lock(guide:Vector3,weight:(index:number)=>number){
    const weights=[weight(0),weight(1),weight(2)]
    if(!weights.some(w=>w>0))return
    applyJointLimits(pose)
    const arm=['leftShoulder','leftElbow','leftWrist'].map(b=>4*pose.skeleton.index(b))
    const free=arm.map(i=>new Quaternion().fromArray(pose.rotations,i))
    const prop=inHand(forwardKinematics(pose),'katana'),q=new Quaternion(...prop.rotation)
    const pt=new Vector3(...pommel.position).applyQuaternion(q).add(new Vector3(...prop.position))
    leftArm.contact(pose,{position:pt.toArray(),rotation:q.multiply(new Quaternion(...pommel.rotation)).toArray(),offset:pommel.palm},
      {pole:guide.toArray(),limits:true,iterations:10,swivelRange:.12,tolerance:.0001})
    arm.forEach((i,k)=>{
      free[k].slerp(new Quaternion().fromArray(pose.rotations,i),weights[k]).toArray(pose.rotations,i)
    })
  }

  if(!reverse){
    // Sink against the left leg. Lift the front knee into the arch,
    // then drive through the right plant before the shoulders unwind.
    pose.translations[2]=c([0,0,0],[26,.242,.002],[54,.27,0],[77,.25,0],[88,.35,.015],[99,.557,.02],[111,.661,0],
      [120,.661,0],[160,.859,.004],[185,.885,0])
    body(c([0,0,0],[12,.04,0],[29,-.042,0],[57,-.006,.001],[83,.118,0],[91,.098,-.009],[104,-.105,-.009],[111,-.109,0],
        [120,-.104,.002],[138,-.063,.003],[154,.022,0],[170,-.014,0],[190,0,0]),
      c([0,.975,0],[24,.792,0],[53,.806,0],[68,.738,0],[82,.788,.002],[89,.802,0],[98,.732,-.011],[105,.68,-.005],
        [108,.676,0],[114,.694,0],[120,.69,0],[130,.697,.002],[149,.798,.006],[163,.899,.004],[189,.975,0]),
      c([0,-.023,0],[28,.008,0],[56,.002,0],[75,-.073,0],[94,.014,0],[105,pumps?-.059:-.012,-.001],[114,pumps?-.068:-.023,0],[120,pumps?-.064:-.022,0],
        [145,.021,0],[168,-.018,0],[190,-.023,0]))
    joint('pelvis',
      c([0,0,0],[23,7,.11],[54,9,0],[70,2,-.76],[84,-18,0],[93,-13,1.1],[98,1,3],[104,19,1.8],
        [109,21,0],[120,20,-.09],[135,21,-.21],[157,9,-.41],[185,0,0]),
      c([0,0,0],[24,11,0],[56,8,-.18],[78,-18,0],[87,-15,.56],[98,7,3],[105,26,.94],[112,30,0],
        [120,29,-.17],[135,24,-.49],[155,4,-.74],[172,-6,0],[188,0,0]),
      c([0,0,0],[19,-3,0],[47,0,0],[83,-6,0],[95,-4,.5],[105,14,1.5],[111,18,0],[120,17,-.21],
        [134,8,-.27],[161,-3,0],[188,0,0]))
    joint('spine',
      c([0,3,0],[26,6,0],[59,5,-.06],[75,-9,-.93],[87,-19,0],[96,-11,1.61],[100,0,3.4],[106,8,0],
        [113,7,-.14],[120,6,0],[136,9,0],[159,2,0],[188,3,0]),
      c([0,-3,0],[31,-9,0],[62,-8,0],[81,-15,0],[90,-12,.5],[99,-3,2.5],[106,16,.31],[114,18,0],
        [120,18,-.19],[138,14,-.34],[164,-8,0],[189,-3,0]),
      c([0,0,0],[23,1,0],[58,0,-.05],[85,-8,0],[94,-6,.38],[106,22,.35],[112,23,0],[120,21,-.31],
        [140,9,-.27],[167,-3,0],[187,0,0]))
    joint('chest',
      c([0,3,0],[24,7,0],[56,5,-.12],[73,-3,-.67],[89,-16,0],[98,-6,1.57],[103,4,2],[108,6,0],
        [120,5,0],[138,7,0],[164,1,0],[189,3,0]),
      c([0,-4,0],[25,-9,0],[60,-8,0],[82,-14,0],[92,-13,.19],[100,-5,2.5],[108,14,0],[120,13,-.13],
        [140,12,-.31],[168,-10,0],[190,-4,0]),
      c([0,0,0],[24,2,0],[61,1,-.05],[88,-7,0],[97,-4,.52],[108,13,0],[120,12,-.16],[137,7,-.16],
        [166,-2,0],[188,0,0]))
    joint('rightClavicle',
      c([0,0,0],[28,-3,0],[65,-2,0],[91,-13,0],[100,-8,.9],[107,7,0],[120,5,-.14],[144,2,-.2],
        [163,-6,0],[188,0,0]),
      c([0,-3,0],[27,10,0],[61,9,-.05],[80,6,0],[94,16,.63],[108,24,0],[114,18,-.4],[120,17,-.12],[141,20,-.15],
        [164,12,-.43],[190,-3,0]),
      c([0,2,0],[24,-5,0],[60,-4,0],[78,-15,-.77],[92,-29,0],[101,-17,4],[107,7,0],[120,5,-.08],
        [140,4,-.09],[164,-8,0],[188,2,0]))
    joint('leftClavicle',
      c([0,0,0],[28,-2,-.06],[66,-4,-.1],[93,-14,0],[104,2,.79],[111,6,0],[120,4,-.14],[140,2,-.16],
        [160,-7,0],[187,0,0]),
      c([0,-4,0],[23,-17,0],[58,-14,0],[78,-22,0],[92,-17,.37],[105,-12,0],[120,-14,0],[141,-13,0],
        [161,-18,0],[187,-4,0]),
      c([0,-2,0],[28,7,0],[61,6,0],[83,19,.62],[94,26,0],[108,-6,0],[120,-4,.12],[141,-2,.16],
        [161,7,0],[190,-2,0]))
    joint('neck',
      c([0,-3,0],[25,-8,0],[56,-6,.12],[77,8,.72],[90,24,0],[98,12,-1.51],[107,-14,0],[120,-12,.12],
        [141,-10,.14],[164,-3,0],[188,-3,0]),
      c([0,3,0],[31,5,.04],[61,6,.07],[82,21,0],[94,17,-.65],[100,1,-3.02],[109,-31,0],[120,-30,.13],
        [140,-24,.49],[164,12,0],[190,3,0]),
      c([0,0,0],[34,1,0],[60,0,0],[90,10,0],[98,6,-.79],[109,-19,0],[120,-18,.13],[140,-13,.36],
        [162,2,0],[188,0,0]))
    gaze(c([0,1,0],[26,9,0],[62,8,-.06],[84,-3,-.32],[92,-5,0],[101,3,1.1],[110,16,0],[120,14,-.16],
        [145,11,-.18],[166,4,-.18],[190,1,0]),
      c([0,0,0],[27,-2,0],[67,0,0],[90,-5,0],[100,1,.58],[109,6,0],[120,5,-.09],[145,3,-.12],
        [171,-3,0],[188,0,0]),
      c([0,0,0],[29,2,0],[65,1,-.05],[90,-4,0],[101,1,.4],[112,5,0],[120,4,-.06],[146,3,-.07],
        [164,-1,0],[190,0,0]))
    step('right',
      c([0,-.15,0],[5,-.15,0],[24,-.27,0],[74,-.27,0],[86,-.176,0],[98,-.36,0],[166,-.36,0],[184,-.15,0]),
      c([0,0,0],[5,0,0],[14,.081,0],[24,0,-.014,0],[75,0,0],[83,.026,.005],[91,.092,0],[98,0,-.024,0],
        [166,0,0],[176,.05,0],[184,0,-.012,0]),
      c([0,-.075,0],[5,-.075,0],[24,.54,0],[74,.54,0],[85,.463,0],[92,.652,.066],[98,.96,0],[166,.96,0],[184,.81,0]),
      c([0,-10,0],[24,-15,0],[74,-15,0],[86,-9,.3],[98,-3,0],[166,-3,0],[184,-10,0]),
      c([0,0,0],[9,6,0],[20,-5,0],[24,0,0],[75,0,0],[88,30,0],[96,-8,0],[98,0,0],[166,0,0],[176,11,0],[184,0,0]),
      c([0,0,0],[9,5,0],[19,-2,0],[24,0,0],[76,0,0],[87,14,0],[96,-3,0],[98,0,0],[166,0,0],[177,8,0],[184,0,0]),
      f<=5||f>=24&&f<=74||f>=98&&f<=166||f>=184,
      c([0,-10,0],[26,-22,0],[67,-23,0],[86,-11,0],[107,-4,0],[120,-4,0],[151,-14,0],[184,-10,0]))
    const push=c([0,0,0],[13,0,0],[25,17,.46],[34,21,0],[55,23,.28],[74,28,0],[89,29,.34],[101,34,0],[111,31,-.26],
      [120,30,0],[128,35,.18],[144,24,0],[165,0,0])
    step('left',
      c([0,.15,0],[25,.15,0],[54,.315,0],[128,.315,0],[165,.15,0]),
      c([0,0,0],[25,0,0],[41,.058,0],[56,.046,0],[64,.037,-.002],[72,0,-.004,0],[128,0,0],[146,.094,0],[165,0,-.014,0]),
      c([0,.075,0],[25,.075,0],[54,-.018,0],[128,-.018,0],[165,.96,0]),
      c([0,7,0],[25,7,0],[54,3,0],[128,3,0],[165,7,0]),
      Math.min(push,toeLimit),push,f<=25||f>=72&&f<=128||f>=165,
      c([0,7,0],[25,14,0],[51,18,0],[73,17,0],[91,10,-1.3],[104,-9,0],[120,-9,0],[142,14,0],[165,7,0]))
    swing('rightShoulder',
      c([0,7.9,0],[9,-12,-2.11],[17,-28.15,-.55],[27,-31.24,-.06],[55,-31.98,0,-.86],[58,-34.75,0],[65,-31.2,.64],[72,-27.95,.62],[78,-16.81,0],
        [83,-31.08,0],[90,-30.27,0],[95,-39.41,-2.92],[97.5,-53.36,-2.32],[100,-57.01,0],[101.5,-40.43,5.97],[103,-34.29,0],[105,-36.35,0],
        [108,-34.04,.63],[114,-30.98,.3],[120,-29.7,0],[133,-52.66,0],[145,-49.11,.44],[156,-39.64,.95],[166,-29.2,.78],[176,-23,1.03],
        [185,3,1.4],[190,7.9,0]),
      c([0,-14.06,0],[9,-27,0],[17,-7.06,0],[27,-10.03,0],[55,-7.8,.15],[58,-6.19,.46],[65,-3.18,0],[72,-7.71,0],[78,.46,0],
        [83,-6.12,-1.5],[90,-18.61,-2.86],[95,-49.85,-2.87],[97.5,-54.86,-2.25],[100,-61.31,-3.65],[101.5,-69.72,0],[103,-64.18,6.03],[105,-24.07,8.13],
        [108,-16,0],[114,-19,0],[120,-18,.6],[133,-1.53,0],[145,-3.59,0],[156,-3.29,.05],[166,-.74,0],[176,-10,-.49],
        [185,-13,-.25],[190,-14.06,0]),
      c([0,-7.21,0],[9,23,1.47],[17,30.62,0],[27,20.72,0],[55,22.4,.13],[58,25.43,.8],[65,30.54,.88],[72,38.79,0],[78,25.64,-3.38],
        [83,1,-1.82],[90,-10,-1.83],[95,-23,-1.6],[97.5,-17.09,0],[100,-27.5,-.27],[101.5,-27.72,0],[103,-23.48,0],[105,-24.9,0],
        [108,-19.3,.77],[114,-16.62,.46],[120,-13.77,.64],[133,1.29,.42],[145,4.4,.22],[156,6.43,.35],[166,27.94,.01],[176,28,0],
        [185,-1,-1.72],[190,-7.21,0]))
    joint('rightElbow',-c([0,32,0],[9,58,2.93],[17,81.78,0],[27,78.46,-.08],[55,77.3,-.08,-1],[58,70.36,0],[65,72.3,.78],[72,99.38,2.87],[78,113.71,1.48],
        [83,115,1.15],[90,122,0],[95,119,-1.48],[97.5,109.84,-2.44],[100,105.92,-1.83],[101.5,102.74,-3.33],[103,91.15,0],[105,105.3,0],
        [108,102,-.84],[114,98,-.49],[120,94,-.5],[133,47.33,0],[145,74.53,2.13],[156,96.62,0],[166,78.26,-1.72],[176,62,-2.09],
        [185,36,-1.19],[190,32,0]))
    swing('rightWrist',
      c([0,7.92,0],[9,25,0],[17,23.63,-.24],[27,19.31,-.05],[55,18.68,-.03],[58,21.71,0],[65,19.32,0],[72,20.77,0],[78,11.8,0],
        [83,28,0],[90,19,0],[95,20,.3],[97.5,18.77,.79],[100,30,0],[101.5,30,0],[103,30,0],[105,29.49,-.47],
        [108,7,-1.72],[114,5,0],[120,5.5,.16],[133,10.12,.93],[145,25.28,.41],[156,27.99,0],[166,23.85,-.4],[176,20,-.49],
        [185,14,-.89],[190,7.92,0]),
      c([0,8.54,0],[9,1,-1.27],[17,-18.91,0],[27,-13.4,.03],[55,-13.07,0],[58,-17.9,-.22],[65,-18.04,-.45],[72,-38.72,-2.37],[78,-50.35,-2.35],
        [83,-65,0],[90,-65,0],[95,-65,0],[97.5,-59.37,3.94],[100,-20.26,12.73],[101.5,-3.76,10.88],[103,12.38,0],[105,3.08,-4.94],
        [108,-25,-3.2],[114,-38,0],[120,-37,.55],[133,10.23,0],[145,3.57,-.84],[156,-14.66,-.09],[166,-15.13,0],[176,-5,1.15],
        [185,7,.47],[190,8.54,0]),
      c([0,-16.53,0],[9,-34,-2.41],[17,-59.2,-.54],[27,-62.08,-.01],[55,-62.19,0],[58,-64.3,0],[65,-60.77,.46],[72,-54.28,1.25],[78,-39.58,2.83],
        [83,-25,2],[90,-14,1.2],[95,-10,.35],[97.5,-9.86,-.08],[100,-23.72,-9.45],[101.5,-58.74,-14.8],[103,-75,0],[105,-54.11,1.97],
        [108,-50,-.4],[114,-57,-.47],[120,-58,0],[133,-49.15,.22],[145,-47.64,.22],[156,-37.73,0],[166,-58.62,0],[176,-39,2.13],
        [185,-18,.49],[190,-16.53,0]))
    swing('leftShoulder',
      c([0,5.27,0],[14,-32,0],[25,-29,0],[156,-48,0],[169,-7,1.12],[188,5.27,0]),
      c([0,12.53,0],[14,28,0],[25,20,0],[156,62,0],[169,25,-1.11],[188,12.53,0]),
      c([0,5.54,0],[14,-7,-.67],[25,-13,0],[156,5,.21],[169,9,0],[188,5.54,0]))
    joint('leftElbow',-c([0,20,0],[14,88,0],[25,81,0],[156,85,0],[169,42,-1.77],[188,20,0]))
    swing('leftWrist',
      c([0,0,0],[14,14,.42],[25,17,0],[156,15,-.04],[169,7,-.47],[188,0,0]),
      c([0,0,0],[14,0,0],[25,-4,0],[156,2,.08],[169,4,0],[188,0,0]),
      c([0,0,0],[14,-8,-.5],[25,-13,-.12],[156,-20,0],[169,-11,.63],[188,0,0]))
    const guide=new Vector3(
      c([17,.739,0],[27,.698,0],[55,.722,0],[58,.7205,0],[65,.7115,-.003],[72,.48,-.044],[78,.19,0],[83,.288,.027],[90,.424,.023],
        [95,.562,.033],[97.5,.659,.022],[100,.697,0],[101.5,.592,0],[103,.743,0],[105,.733,-.009],[108,.398,-.027],[114,.316,0],
        [120,.326,0],[133,.167,0],[145,.438,.001],[156,.446,.001],[166,.611,0]),
      c([17,-.639,0],[27,-.689,0],[55,-.672,0],[65,-.705,-.006],[72,-.852,0],[78,-.44,.145],[83,.44,.07],[90,.527,0],
        [95,.374,-.052],[97.5,.078,-.131],[100,-.287,-.21],[101.5,-.785,0],[103,-.619,.145],[105,-.174,.129],[108,.087,.003],[114,.095,0],
        [120,.043,-.01],[133,-.128,-.019],[145,-.53,-.032],[156,-.873,0],[166,-.787,0]),
      c([17,-.212,0],[27,-.197,.001],[55,-.163,.002],[58,-.202,0],[65,-.0748,.017],[72,.209,.049],[78,.611,.048],[83,.802,0],[90,.737,0],
        [95,.738,.001],[97.5,.748,0],[100,.657,-.07],[101.5,.184,-.303],[103,-.254,-.241],[105,-.657,-.123],[108,-.913,-.011],[114,-.944,0],
        [120,-.944,0],[133,-.978,0],[145,-.726,.029],[156,-.197,.019],[166,-.078,0])).normalize()
    // Close the fingers as the carry blend settles onto the pommel.
    lock(guide,k=>c([6+k,0,0],[20+k,1,0],[158-k,1,0],[172-k,0,0]))
    hand('right',[0,80,0],[24,83,0],[60,81,0],[94,84,0],[106,88,0],[120,84,0],[154,82,0],[187,80,0])
    hand('left',[0,18,0],[16,13,0],[25,28,2.2],[35,55,2.8],[43,76.382563,-.03849],[59,76,0],[92,82,0],[108,86,0],[120,80,0],[154,76,0],[165,25,-3],[187,18,0])
  }else{
    // Load the right knee, then pass the left foot through and catch
    // the weight on it. Hold the split through the blade extension.
    pose.translations[2]=c([120,.661,0],[144,.73,.006],[156,.88,.024],[166,1.306,.052],[174,1.59,.006],
      [187,1.608,0],[219,1.608,0],[244,1.681,.001],[268,1.706,.002],[292,1.805,0])
    body(c([120,-.104,.002],[132,-.086,.004],[150,-.024,0],[161,-.084,0],[176,.042,.002],[193,.036,0],[217,.031,-.002],
        [240,-.012,0],[266,.018,0],[296,0,0]),
      c([120,.69,0],[134,.706,0],[147,.688,-.002],[154,.662,0],[161,.686,.004],[168,.734,0],[176,.722,-.002],
        [183,.712,0],[199,.715,0],[215,.713,.001],[222,.717,.004],[234,.843,.005],[241,.868,0],[253,.848,-.003],[271,.791,0],[298,.975,0]),
      c([120,pumps?-.064:-.022,0],[139,pumps?-.079:-.05,-.001],[153,-.023,-.003],[164,-.052,0],[177,pumps?-.014:.049,.002],[195,pumps?-.008:.06,0],[218,pumps?-.018:.042,-.002],
        [238,-.018,0],[250,-.015,0],[270,.005,0],[300,-.023,0]))
    joint('pelvis',
      c([120,20,-.06],[138,21,0],[154,27,.35],[160,29,0],[167,9,-1.06],[173,5,0],[198,6,0],[228,2,0],
        [245,5,.18],[268,9,0],[297,0,0]),
      c([120,29,0],[142,24,0],[152,23,-.44],[159,11,-4],[167,-27,-3],[174,-40,0],[202,-37,.15],[223,-16,1.37],
        [235,0,.71],[262,12,0],[296,0,0]),
      c([120,17,-.15],[139,8,-.7],[153,-4,0],[161,6,0],[172,-4,-.13],[181,-5,0],[207,-4,.11],[232,1,0],
        [264,-2,0],[295,0,0]))
    joint('spine',
      c([120,6,0],[134,9,.22],[155,14,.19],[161,15,0],[170,1,-.75],[178,-3,0],[202,-2,.05],[230,0,.1],
        [252,4,.14],[270,6,0],[298,3,0]),
      c([120,18,0],[140,22,0],[154,18,-.55],[162,0,-4],[168,-18,-1.17],[175,-27,0],[206,-25,.13],[227,-7,.32],
        [248,-6,0],[269,-11,0],[297,-3,0]),
      c([120,21,-.22],[143,7,-.49],[155,2,0],[162,8,0],[172,-13,-.23],[180,-14,0],[203,-11,.2],[229,1,.05],
        [269,2,0],[296,0,0]))
    joint('chest',
      c([120,5,0],[135,7,.16],[156,11,.3],[162,14,0],[171,-5,-.44],[179,-7,0],[201,-5,.13],[226,1,.19],
        [245,4,.14],[270,7,0],[299,3,0]),
      c([120,13,-.09],[145,20,0],[157,15,-.77],[164,-3,-4],[170,-21,-.76],[177,-30,0],[205,-27,.15],[231,-12,.37],
        [251,-10,.1],[272,-8,.11],[299,-4,0]),
      c([120,12,-.11],[142,5,-.31],[154,0,0],[163,6,0],[173,-8,0],[185,-7,.09],[213,-4,.13],[236,0,.1],
        [265,2,0],[299,0,0]))
    joint('rightClavicle',
      c([120,5,0],[141,3,0],[158,8,0],[172,-14,0],[180,-11,.13],[211,-9,0],[235,-12,0],[266,-5,.19],
        [296,0,0]),
      c([120,17,-.08],[137,25,0],[157,19,-.35],[167,15,-.72],[175,9,.6],[190,12,0],[204,10,-.31],[222,4,.26],[240,16,0],
        [270,9,-.3],[298,-3,0]),
      c([120,5,0],[144,2,-.18],[159,-2,-.51],[168,-23,-.97],[176,-28,0],[203,-25,.12],[226,-22,.21],[243,-14,.36],
        [272,-6,.3],[297,2,0]))
    joint('leftClavicle',
      c([120,4,0],[133,-4,-.55],[151,-13,0],[163,-7,.71],[176,9,0],[208,5,-.21],[231,-7,-.17],[250,-9,0],
        [270,-4,.19],[297,0,0]),
      c([120,-14,0],[143,6,0],[152,2,-.67],[164,-16,0],[177,13,0],[203,11,-.14],[226,-8,-.7],[244,-19,0],
        [267,-14,.26],[296,-4,0]),
      c([120,-4,0],[137,7,.62],[149,14,0],[159,6,-.76],[170,-3,-1.06],[179,-9,0],[212,-6,.17],[232,9,.74],
        [243,17,0],[271,7,-.35],[297,-2,0]))
    joint('neck',
      c([120,-12,0],[140,-11,0],[157,-17,-.39],[164,-20,0],[175,4,0],[204,4,0],[236,-2,-.18],[272,-8,0],
        [298,-3,0]),
      c([120,-30,0],[144,-39,0],[155,-30,1.31],[163,-7,3.48],[173,38,.46],[181,40,0],[206,38,-.15],[234,9,-.27],
        [267,4,-.05],[299,3,0]),
      c([120,-18,0],[144,-13,.33],[155,-6,0],[163,-10,0],[175,16,0],[205,14,-.12],[228,5,-.17],[266,1,-.05],
        [297,0,0]))
    gaze(c([120,14,0],[143,12,0],[161,17,0],[168,10,-.59],[178,6,0],[205,7,0],[235,3,0],[269,9,0],
        [300,1,0]),
      c([120,5,0],[144,9,0],[156,5,-.53],[167,-9,-.9],[174,-14,0],[207,-11,.14],[235,-3,.05],[269,-2,.04],
        [298,0,0]),
      c([120,4,0],[145,4,0],[162,3,-.11],[176,-5,0],[211,-3,.07],[240,0,.06],[265,1,0],[299,0,0]))
    // Lift the heel about the planted forefoot. Keep the pumps within
    // their shorter toe range, then gather only after the high return starts.
    const roll=c([120,0,0],[149,0,0],[158,15,2.2],[166,30,1.3],[181,36,0],[201,33,0],[215,32,.17],[230,38,0],[246,12,0],[267,20,0],[280,24,0],[289,-3,0],[292,0,0])
    step('right',
      c([120,-.36,0],[223,-.36,0],[246,-.23,0],[273,-.23,0],[292,-.15,0]),
      c([120,0,0],[223,0,0],[234,.069,0],[246,0,-.011,0],[273,0,0],[282,.046,0],[292,0,-.01,0]),
      c([120,.96,0],[223,.96,0],[234,1.18,.033],[246,1.4,0],[273,1.4,0],[292,1.73,0]),
      c([120,-3,0],[223,-3,0],[246,-13,0],[273,-13,0],[292,-10,0]),
      Math.min(roll,toeLimit),roll,f<=223||f>=246&&f<=273||f>=292,
      c([120,-4,0],[144,-13,0],[159,-14,0],[166,-9,1.6],[175,6,0],[203,7,0],[220,4,-.6],[240,-11,0],[300,-10,0]))
    step('left',
      c([120,.315,0],[134,.315,0],[160,.317,0],[172,.226,0],[255,.226,0],[271,.15,0]),
      c([120,0,0],[130,0,0],[141,.035,.003],[151,.068,.006],[161,.10,0],[172,0,-.026,0],[255,0,0],[263,.035,0],[271,0,-.01,0]),
      c([120,-.018,0],[134,-.018,0],[151,.18,.021],[162,.79,.122],[172,1.89,0],[255,1.89,0],[271,1.88,0]),
      c([120,3,0],[135,3,0],[151,8,0],[172,15,0],[255,15,0],[271,7,0]),
      c([120,Math.min(30,toeLimit),0],[131,Math.min(35,toeLimit),0],[145,18,0],[161,31,0],[170,-7,0],[172,0,0],[255,0,0],[263,8,0],[271,0,0]),
      c([120,30,0],[132,35,0],[151,13,0],[161,12,-.7],[170,-4,0],[172,0,0],[255,0,0],[264,5,0],[271,0,0]),
      f<=130||f>=172&&f<=255||f>=271,
      c([120,-9,0],[134,-5,1.4],[160,22,0],[174,10,0],[205,11,0],[241,16,0],[271,7,0]))
    swing('rightShoulder',
      c([120,-29.7,0],[128,-31.61,0],[136,-30.05,0],[144,-52.06,-3.58],[150,-81.54,0],[156,-73.46,1.71],[160,-64.48,0],[162.5,-71.5,-2.14],
        [165,-75.83,-2.51],[167.5,-87.19,0],[170,-64.93,4.03],[173,-56,2.65],[178,-44,.62],[190,-41,0],[202,-42,-.17],[211,-44,-1.1],
        [221,-56.03,-.58],[228,-76.73,0],[233,-72.94,1.28],[236,-63.74,0],[246,-69.49,0],[258,-48.92,.72],[270,-43.41,.48],[281,-37.97,.85],
        [289,-18,2.67],[296,2,1.89],[300,7.9,0]),
      c([120,-18,.42],[128,-12,.5],[136,-14.21,-.91],[144,-22.28,0],[150,17.46,2.57],[156,27,0],[160,18.95,0],[162.5,23.94,1.52],
        [165,27,0],[167.5,21.55,-3.67],[170,-7.63,-1.43],[173,-11,-1.4],[178,-21,-1.42],[190,-32,-.62],[202,-38,-.41],[211,-40,-.38],
        [221,-54.9,0],[228,-51.05,.95],[233,-37.45,0],[236,-38.31,0],[246,-28.07,.86],[258,-19.29,0],[270,-25.3,0],[281,-3.63,0],
        [289,-19,0],[296,-13,0],[300,-14.06,0]),
      c([120,-13.77,0],[128,-15.74,0],[136,-6.75,1.73],[144,23.09,4.96],[150,65.55,4.6],[156,86,0],[160,86,0],[162.5,86,0],
        [165,86,0],[167.5,68.13,-9.36],[170,34.27,-15.27],[173,-18.68,-9.13],[178,-47.76,-2.24],[190,-62.62,-.76],[202,-69.18,0],[211,-58.94,1.61],
        [221,-30.76,0],[228,-33.21,0],[233,-26.78,2.29],[236,-6.54,1.1],[246,-1.56,.26],[258,.55,.32],[270,20.06,1.44],[281,34.37,0],
        [289,20,-2.26],[296,-1,-1.99],[300,-7.21,0]))
    joint('rightElbow',-c([120,94,-.35],[128,88.77,1.35],[136,107.9,0],[144,106.09,-.44],[150,85.64,-3.71],[156,61.2,-3.49],[160,48.79,-3.24],[162.5,40.35,-2.52],
        [165,35.32,-3.29],[167.5,12.72,-2.14],[170,9.69,-.21],[173,9.36,0],[178,10.46,.11],[190,11.23,.06],[202,11.94,.11],[211,15.4,.6],
        [221,29.96,.01],[228,30,.01],[233,63.91,6.8],[236,84.36,1.77],[246,92.95,.84],[258,102.75,0],[270,98.86,-.57],[281,73.6,-2.37],
        [289,54,-2.58],[296,35,-1.12],[300,32,0]))
    swing('rightWrist',
      c([120,5.5,.11],[128,2.11,0],[136,-13.05,-1.01],[144,-18.57,0],[150,5.81,3.12],[156,20.99,2.64],[160,32,0],[162.5,31.12,0],
        [165,32,0],[167.5,16.51,0],[170,20.25,2.13],[173,32,0],[178,32,0],[190,32,0],[202,32,0],[211,24.5,0],
        [221,32,0],[228,32,0],[233,32,0],[236,30,0],[246,30,0],[258,30,0],[270,30,0],[281,17.52,0],
        [289,18,0],[296,13,-.94],[300,7.92,0]),
      c([120,-37,.39],[128,-33,.8],[136,-21.52,0],[144,-14.79,1.49],[150,15.6,0],[156,15.38,-.08],[160,-1.67,-3.5],[162.5,-15,-4.46],
        [165,-23.51,-4.45],[167.5,-32.62,-4.22],[170,-45.14,-5.95],[173,-67.5,-.22],[178,-68,0],[190,-65.79,.19],[202,-63.54,.36],[211,-44.79,1.69],
        [221,-30.71,1.01],[228,-25.04,1.48],[233,4.12,0],[236,-4.89,-.7],[246,-8.23,-.29],[258,-11.23,-.38],[270,-21.04,0],[281,-16.04,.73],
        [289,-3,1.52],[296,7,.58],[300,8.54,0]),
      c([120,-58,0],[128,-56,.45],[136,-51.33,1.07],[144,-35.11,0],[150,-39.32,0],[156,-18.44,5.88],[160,40.99,14.28],[162.5,75.54,2.52],
        [165,79,0],[167.5,55.25,-10.19],[170,27.77,0],[173,46,2.1],[178,52,.45],[190,54,0],[202,52,-.15],[211,50,0],
        [221,34.82,-2.54],[228,9.29,-4.88],[233,-25.61,-7.03],[236,-46.85,0],[246,-28.28,0],[258,-29.7,-.23],[270,-59.01,-.79],[281,-64.28,0],
        [289,-36,2.97],[296,-18,.6],[300,-16.53,0]))
    // Pull the free hand behind the ribs, then clear the raised left
    // thigh on the way back to the pommel.
    swing('leftShoulder',
      c([126,-27.77,0],[138,-19,1.3],[150,22,3.3],[159,47,1.4],[165,51,0],[179,43,0],
        [201,43,.18],[214,46,0],[224,29,-3.5],[232,-18,-4.1],[240,-42.21,0],[275,-39,.2],[290,-6,1.56],[299,5.27,0]),
      c([126,38.57,0],[138,29,-.7],[150,23,0],[162,25,.2],[179,36,.16],
        [201,39,.5],[214,48,.37],[224,49,-1.1],[232,28,-2.6],[240,16.78,0],[275,52,0],[290,32,-1.68],[299,12.53,0]),
      c([126,-38.63,0],[138,-26,1.0],[150,-16,.4],[162,-12,0],[179,-14,0],
        [201,-13,0],[214,-12,0],[224,-6,.7],[232,-2,.3],[240,-.13,0],[275,9,0],[290,6,-.08],[299,5.54,0]))
    joint('leftElbow',-c([126,84.73,0],[138,90,0],[150,84,-1.6],[161,44,-2.8],[179,24,0],
        [201,26,.15],[214,32,.8],[224,68,3.2],[232,96,1.8],[240,108.45,0],[275,79,-1.37],[290,39,-2.33],[299,20,0]))
    swing('leftWrist',
      c([126,-.59,0],[136,.15,0],[145,-1.64,0],[152,2,.4],[158,4,.48],[163,8,0],[169,2,-.9],[179,-6,0],
        [201,-4,.18],[214,8,0],[221,.13,-.25],[231,-1.22,0],[240,-.64,.1],[275,14,0],[290,4,-.52],[299,0,0]),
      c([126,-3.32,0],[136,-3.68,0],[145,2.1,.79],[152,9,0],[158,8,-.29],[163,3,-.91],[169,-2,0],[179,8,.27],
        [201,11,0],[214,5,-.68],[221,-2.76,0],[231,-1.67,.12],[240,-.41,.1],[275,2,.11],[290,5,0],[299,0,0]),
      c([126,.27,0],[136,-.07,0],[145,.77,0],[152,-10,0],[158,-10,0],[163,-12,-.56],[169,-18,-.48],[179,-21,0],
        [201,-19,.16],[214,-14,.69],[221,-.06,.13],[231,.56,0],[240,.29,-.05],[275,-15,0],[290,-8,.63],[299,0,0]))
    const guide=new Vector3(
      c([120,.326,0],[128,.378,0],[136,.33,0],[226,.64,0],[236,.411,0],[246,.449,.004],[258,.514,.003],[270,.544,.004],
        [281,.754,0]),
      c([120,.043,0],[128,.042,0],[136,.03,-.002],[226,-.43,-.006],[236,-.491,-.01],[246,-.725,-.014],[258,-.838,0],[270,-.838,0],
        [281,-.645,0]),
      c([120,-.944,0],[128,-.925,0],[136,-.93,0],[226,.65,.013],[236,.768,0],[246,.523,-.026],[258,.182,-.022],[270,-.036,-.011],
        [281,-.123,0])).normalize()
    lock(guide,k=>c([120,1,0],[126-k,1,0],[138-k,0,0],[233+k,0,0],[245+k,1,0],[275-k,1,0],[287-k,0,0]))
    // Continue the staggered finger curls across the shared pose at 120.
    hand('right',[106,88,0],[120,84,0],[148,86,0],[167,88,0],[181,85,0],[202,82,0],[240,84,0],[281,82,0],[299,80,0])
    hand('left',[108,86,0],[120,80,0],[123,78,0],[132,9,-2],[147,17,0],[159,43,0],[172,9,0],[186,5,0],[215,12,0],[229,4,0],[241,77,0],[275,75,0],[288,22,-2],[299,18,0])
  }
}

// Monotone cubic Hermite time-warp (Fritsch-Carlson harmonic slopes) so
// gameplay pacing stays strictly increasing with zero overshoot or pose loss.
function retime(t:number,...keys:[number,number][]){
  if(t<=keys[0][0])return keys[0][1]
  const last=keys.length-1
  if(t>=keys[last][0])return keys[last][1]
  const d=Array.from({length:last},(_,i)=>(keys[i+1][1]-keys[i][1])/(keys[i+1][0]-keys[i][0]))
  const m=keys.map((_,i)=>i===0?d[0]:i===last?d[last-1]:2*d[i-1]*d[i]/(d[i-1]+d[i]))
  for(let i=0;i<last;i++){
    const [t0,y0]=keys[i],[t1,y1]=keys[i+1]
    if(t>t1)continue
    const h=t1-t0,u=(t-t0)/h,u2=u*u,u3=u2*u
    return (2*u3-3*u2+1)*y0+(u3-2*u2+u)*h*m[i]+(-2*u3+3*u2)*y1+(u3-u2)*h*m[i+1]
  }
  return keys[last][1]
}

// Gameplay-paced timing curves for the Kling samurai 2-hit combo:
// compresses the kata demo's slow gather, holds, and recoveries while keeping
// the explosive cleave (~8 ticks) and reverse cut (~13 ticks) crisp and readable.
const slash1Time=(t:number)=>retime(t,[0,0],[4,24],[7,58],[18,96],[26,108],[32,120],[70,190])
const slash2Time=(t:number)=>retime(t,[0,120],[13,156],[26,178],[34,211],[72,300])

function katanaAimStance(sample:Frame,rig:Rig,mode:'enter'|'idle'|'exit'){
  const {pose,f,c,body,joint,hand,foot,leftArm}=sample
  const base=frame(rig,45)
  slash(base,false)
  const carry=frame(rig,0)
  guard(carry,true,false)
  const idleBones=['pelvis','spine','chest','neck','head','rightClavicle','leftClavicle',
    'rightShoulder','rightElbow','rightWrist','leftShoulder','leftElbow','leftWrist'] as const
  const fingerBones=sides.flatMap(side=>['Thumb',...fingers,...fingers.map(n=>n+'Tip')].map(n=>side+n))

  // Build the proud, tall samurai aiming upper-body pose from Kling f=45.
  const aimUpper=createPose(rig.skeleton)
  for(const name of [...idleBones,...fingerBones]){
    const i=4*rig.skeleton.index(name)
    aimUpper.rotations.set(base.pose.rotations.subarray(i,i+4),i)
  }
  const tweak=(target:typeof aimUpper,name:string,pitch:number,yaw=0,roll=0)=>{
    const i=4*rig.skeleton.index(name)
    new Quaternion().fromArray(target.rotations,i).multiply(rotation(pitch,yaw,roll)).toArray(target.rotations,i)
  }
  tweak(aimUpper,'pelvis',-4,2,0)
  tweak(aimUpper,'spine',-3,0,0)
  tweak(aimUpper,'chest',-3,0,0)
  tweak(aimUpper,'rightShoulder',-9,2,0)
  tweak(aimUpper,'rightElbow',14,0,0)
  tweak(aimUpper,'rightWrist',-4,0,0)

  const slerpBone=(name:string,w:number)=>{
    const i=4*pose.skeleton.index(name)
    const qa=new Quaternion().fromArray(carry.pose.rotations,i)
    const qb=new Quaternion().fromArray(aimUpper.rotations,i)
    qa.slerp(qb,w).toArray(pose.rotations,i)
  }
  const lockPommel=(w0:number,w1:number,w2:number)=>{
    const weights=[w0,w1,w2]
    if(!weights.some(w=>w>0))return
    applyJointLimits(pose)
    const arm=['leftShoulder','leftElbow','leftWrist'].map(b=>4*pose.skeleton.index(b))
    const free=arm.map(i=>new Quaternion().fromArray(pose.rotations,i))
    const prop=inHand(forwardKinematics(pose),'katana'),q=new Quaternion(...prop.rotation)
    const pt=new Vector3(...pommel.position).applyQuaternion(q).add(new Vector3(...prop.position))
    leftArm.contact(pose,{position:pt.toArray(),rotation:q.multiply(new Quaternion(...pommel.rotation)).toArray(),offset:pommel.palm!},
      {pole:[.71,-.68,-.18],limits:true,iterations:10,swivelRange:.14,tolerance:.0001})
    arm.forEach((i,k)=>{
      free[k].slerp(new Quaternion().fromArray(pose.rotations,i),weights[k]).toArray(pose.rotations,i)
    })
  }

  if(mode==='idle'){
    // Periodic 2.0 s (120-tick) whole-body samurai breathing & poise loop.
    // Wide right-foot-forward split with straight extended back leg and steady feet.
    const breath=c([0,0,0],[34,.55,.018],[62,1,0],[94,.42,-.018],[120,0,0])
    const poise=c([0,0,0],[28,.65,.02],[54,1,0],[88,.35,-.016],[120,0,0])
    body(-.008+.003*poise,.895+.004*breath,.022+.003*poise)
    for(const name of [...idleBones,...fingerBones])slerpBone(name,1)
    tweak(pose,'spine',-1.1*breath,.5*poise,0)
    tweak(pose,'chest',-1.4*breath,.9*poise,.5*poise)
    tweak(pose,'rightClavicle',.9*breath,0,-.9*breath)
    tweak(pose,'leftClavicle',.9*breath,0,.9*breath)
    tweak(pose,'rightShoulder',1.2*breath,.9*poise,0)
    tweak(pose,'rightWrist',-.9*breath,.6*poise,0)
    tweak(pose,'neck',1.3*breath,-.6*poise,0)
    tweak(pose,'head',1.2*breath,-.7*poise,-.4*poise)
    foot('right',-.24,0,.27,-15,0,0,true)
    foot('left',.24,0,-.27,24,0,0,true)
    lockPommel(1,1,1)
    return
  }

  if(mode==='enter'){
    // 22-tick (0.37 s) synchronized 1-step entry: settled katana carry -> wide samurai stance.
    // Pelvis rotates BEFORE foot IK so both feet stay locked to the floor; feet step
    // strictly one at a time (never double-airborne) and settle cleanly into katanaAimIdle(0).
    body(
      c([0,0,0],[6,.014,0],[14,-.010,0],[22,-.008,0]),
      c([0,stanceHeight,0],[6,.945,-.007],[14,.892,-.002],[19,.894,0],[22,.895,0]),
      c([0,-.023,0],[6,-.004,.004],[14,.024,.001],[22,.022,0]))
    // Staggered kinetic chain: pelvis -> spine -> chest -> clavicles -> arms -> left catch.
    slerpBone('pelvis',c([0,0,0],[4,.18,.06],[14,.92,.03],[20,1,0],[22,1,0]))
    slerpBone('spine',c([0,0,0],[5,.16,.06],[15,.93,.03],[22,1,0]))
    slerpBone('chest',c([0,0,0],[6,.18,.06],[16,.94,.03],[22,1,0]))
    slerpBone('neck',c([0,0,0],[6,.20,.06],[16,.94,.03],[22,1,0]))
    slerpBone('head',c([0,0,0],[7,.20,.06],[17,.95,.02],[22,1,0]))
    slerpBone('rightClavicle',c([0,0,0],[5,.20,.07],[15,.95,.02],[22,1,0]))
    slerpBone('leftClavicle',c([0,0,0],[6,.18,.06],[16,.94,.02],[22,1,0]))
    slerpBone('rightShoulder',c([0,0,0],[4,.22,.08],[14,.94,.03],[20,1,0],[22,1,0]))
    slerpBone('rightElbow',c([0,0,0],[5,.24,.08],[15,.95,.03],[22,1,0]))
    slerpBone('rightWrist',c([0,0,0],[6,.22,.07],[16,.95,.02],[22,1,0]))
    slerpBone('leftShoulder',c([0,0,0],[6,.25,.07],[16,.94,.03],[22,1,0]))
    slerpBone('leftElbow',c([0,0,0],[6,.25,.07],[16,.95,.02],[22,1,0]))
    slerpBone('leftWrist',c([0,0,0],[7,.25,.07],[16,.95,.02],[22,1,0]))
    // Solve feet AFTER pelvis rotation! Right steps forward first (f=1..10), plants at f=10,
    // then left steps straight back (f=11..20) and plants cleanly at f=20.
    foot('right',
      c([0,-.15,0],[1,-.15,0],[10,-.24,0],[22,-.24,0]),
      c([0,0,0],[1,0,0],[5.5,.068,0],[10,0,-.014,0],[22,0,0]),
      c([0,-.075,0],[1,-.075,0],[10,.27,0],[22,.27,0]),
      c([0,-10,0],[1,-10,0],[10,-15,0],[22,-15,0]),
      c([0,0,0],[1,0,0],[5,11,0],[9,-3,0],[11,0,0],[22,0,0]),
      c([0,0,0],[1,0,0],[5,7,0],[9,-2,0],[11,0,0],[22,0,0]),
      f<=1||f>=10)
    foot('left',
      c([0,.15,0],[11,.15,0],[20,.24,0],[22,.24,0]),
      c([0,0,0],[11,0,0],[15.5,.058,0],[20,0,-.012,0],[22,0,0]),
      c([0,.075,0],[11,.075,0],[20,-.27,0],[22,-.27,0]),
      c([0,7,0],[11,7,0],[20,24,0],[22,24,0]),
      c([0,0,0],[11,0,0],[15,12,0],[19,3,0],[21,0,0],[22,0,0]),
      c([0,0,0],[11,0,0],[15,8,0],[19,2,0],[21,0,0],[22,0,0]),
      f<=11||f>=20)
    hand('right',[0,80,0],[10,83,0],[22,82,0])
    hand('left',[0,18,0],[7,14,0],[14,72,.7],[19,78,0],[22,78,0])
    lockPommel(
      c([0,0,0],[10,0,0],[16,1,0],[22,1,0]),
      c([0,0,0],[9,0,0],[15,1,0],[22,1,0]),
      c([0,0,0],[8,0,0],[14,1,0],[22,1,0]))
    return
  }

  // Exit: 22-tick (0.37 s) synchronized 1-step return: wide samurai stance -> settled carry.
  // Pelvis rotates BEFORE foot IK; left foot steps forward first (f=1..10), plants at f=10,
  // then right foot gathers back (f=11..20) to the exact settled carry foot position.
  body(
    c([0,-.008,0],[6,-.012,0],[14,.010,0],[22,0,0]),
    c([0,.895,0],[6,.924,.006],[14,.960,.004],[22,stanceHeight,0]),
    c([0,.022,0],[7,.014,-.002],[15,-.018,-.002],[22,-.023,0]))
  slerpBone('pelvis',c([0,1,0],[4,.85,-.05],[14,.12,-.03],[20,0,0],[22,0,0]))
  slerpBone('spine',c([0,1,0],[5,.84,-.05],[15,.10,-.03],[22,0,0]))
  slerpBone('chest',c([0,1,0],[6,.82,-.05],[16,.08,-.03],[22,0,0]))
  slerpBone('neck',c([0,1,0],[6,.80,-.05],[16,.08,-.02],[22,0,0]))
  slerpBone('head',c([0,1,0],[7,.80,-.05],[17,.06,-.02],[22,0,0]))
  slerpBone('rightClavicle',c([0,1,0],[6,.82,-.05],[16,.08,-.02],[22,0,0]))
  slerpBone('leftClavicle',c([0,1,0],[5,.82,-.05],[15,.08,-.02],[22,0,0]))
  slerpBone('rightShoulder',c([0,1,0],[5,.84,-.06],[15,.10,-.03],[22,0,0]))
  slerpBone('rightElbow',c([0,1,0],[6,.84,-.06],[16,.08,-.03],[22,0,0]))
  slerpBone('rightWrist',c([0,1,0],[7,.82,-.05],[17,.06,-.02],[22,0,0]))
  slerpBone('leftShoulder',c([0,1,0],[5,.78,-.07],[14,.10,-.03],[22,0,0]))
  slerpBone('leftElbow',c([0,1,0],[5,.78,-.07],[14,.08,-.03],[22,0,0]))
  slerpBone('leftWrist',c([0,1,0],[4,.78,-.07],[13,.08,-.03],[22,0,0]))
  foot('left',
    c([0,.24,0],[1,.24,0],[10,.15,0],[22,.15,0]),
    c([0,0,0],[1,0,0],[5.5,.060,0],[10,0,-.012,0],[22,0,0]),
    c([0,-.27,0],[1,-.27,0],[10,.075,0],[22,.075,0]),
    c([0,24,0],[1,24,0],[10,7,0],[22,7,0]),
    c([0,0,0],[1,0,0],[5,12,0],[9,-2,0],[11,0,0],[22,0,0]),
    c([0,0,0],[1,0,0],[5,8,0],[9,-2,0],[11,0,0],[22,0,0]),
    f<=1||f>=10)
  foot('right',
    c([0,-.24,0],[11,-.24,0],[20,-.15,0],[22,-.15,0]),
    c([0,0,0],[11,0,0],[15.5,.058,0],[20,0,-.012,0],[22,0,0]),
    c([0,.27,0],[11,.27,0],[20,-.075,0],[22,-.075,0]),
    c([0,-15,0],[11,-15,0],[20,-10,0],[22,-10,0]),
    c([0,0,0],[11,0,0],[15,10,0],[19,-2,0],[21,0,0],[22,0,0]),
    c([0,0,0],[11,0,0],[15,6,0],[19,-2,0],[21,0,0],[22,0,0]),
    f<=11||f>=20)
  hand('right',[0,82,0],[11,81,0],[22,80,0])
  hand('left',[0,78,0],[4,74,0],[10,24,-3],[16,18,0],[22,18,0])
  lockPommel(
    c([0,1,0],[3,1,0],[9,0,0],[22,0,0]),
    c([0,1,0],[4,1,0],[10,0,0],[22,0,0]),
    c([0,1,0],[5,1,0],[11,0,0],[22,0,0]))
}

export function authorCombat(rig:Rig,ground:GroundConstraint){
  const {skeleton}=rig,{clearFloor}=bindGround(skeleton,ground)
  function take(name:string,length:number,animate:(sample:Frame)=>void,events:Record<string,unknown>={},map=(t:number)=>t,loop=false){
    const poses=Array.from({length:length*4+1},(_,i)=>{
      const sample=frame(rig,map(i/4))
      animate(sample)
      const {pose}=sample
      applyJointLimits(pose)
      clearFloor(pose,forwardKinematics(pose))
      return pose
    })
    const clip=clipFromPoses(skeleton,name,poses,240)
    const metadata={family:'combat',gait:'idle',loop,events}
    return {clip,loop,metadata}
  }
  return [
    take('combatReady',2,s=>guard(s,false)),take('katanaCarry',2,s=>guard(s,true)),
    take('katanaGuard',2,s=>guard(s,true,true,rig)),
    take('katanaAimEnter',22,s=>katanaAimStance(s,rig,'enter'),{grip:12}),
    take('katanaAimIdle',120,s=>katanaAimStance(s,rig,'idle'),{grip:0},t=>t,true),
    take('katanaAimExit',22,s=>katanaAimStance(s,rig,'exit'),{release:10}),
    take('tablePickup',33,pickup,{equip:16,reachEnd:18,end:33}),
    take('katanaSlash',70,s=>slash(s,false),{grip:4,queue:6,chain:32,cancel:40},slash1Time),
    take('katanaSlash2',72,s=>slash(s,true),{queue:8,cancel:40},slash2Time),
    take('carbineAimNeutral',2,s=>carbine(s,0)),take('carbineAimUp',2,s=>carbine(s,35)),
    take('carbineAimDown',2,s=>carbine(s,-35)),
    take('carbineRecoil',14,s=>carbine(s,0),{end:14})
  ]
}
