import {Euler,Matrix4,Quaternion,Vector3} from 'three'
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
// Build an orthonormal blade rotation from desired blade tip direction (+Z) and edge up hint (+Y).
function bladeBasis(dir:Vector3,edgeHint:Vector3){
  const z=dir.clone().normalize()
  let y=edgeHint.clone().addScaledVector(z,-edgeHint.dot(z))
  if(y.lengthSq()<1e-5)y.set(0,1,0).addScaledVector(z,-z.y)
  y.normalize()
  const x=new Vector3().crossVectors(y,z).normalize()
  y.crossVectors(z,x).normalize()
  return new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(x,y,z))
}
const stanceHeight=.975
const fingers=['Index','Middle','Ring','Little']

function frame({skeleton,heel,ball,toe,maxToeFlex}:Rig,f:number){
  const pose=createPose(skeleton),solve=createLimbSolver(skeleton)
  const leftArm=createLimbSolver(skeleton,['leftShoulder','leftElbow','leftWrist'])
  const rightArm=createLimbSolver(skeleton,['rightShoulder','rightElbow','rightWrist'])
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
    body(0,stanceHeight,-.023)
    foot('left',.15,0,.075,7,0,0,true)
    foot('right',-.15,0,-.075,-10,0,0,true)
  }
  return {pose,f,c,pumps,body,joint,hand,foot,stance,leftArm,rightArm}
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

function guard({pose,pumps,stance,joint,hand,leftArm,rightArm}:Frame,sword:boolean,raised=false){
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
    joint('rightShoulder',6,-8,-11)
    joint('rightElbow',-32)
    joint('rightWrist',10,-16,6)
    joint('leftClavicle',0,-4,-2)
    joint('leftShoulder',4,6,8)
    joint('leftElbow',-20)
    joint('leftWrist',0,0,0)
    hand('left',[0,18,0])
    hand('right',[0,80,0])
    return
  }
  // Sekiro iconic two-handed diagonal deflect guard: coiled athletic torso, relaxed shoulders,
  // hands held higher and further out on the right (-X) with blade angling diagonally
  // top-left-forward (+X, +Y, +Z), left hand locked (0 mm, 0 deg) onto the katana pommel.
  const lift=pumps?.062:0
  joint('pelvis',11,-14,0)
  joint('spine',9,-7,0)
  joint('chest',7,-5,0)
  joint('neck',-12,13,0)
  joint('head',-11,13,0)
  joint('rightClavicle',-1,5,-2)
  joint('leftClavicle',-1,10,2)
  const bladeQ=bladeBasis(new Vector3(.60,.58,.55),new Vector3(.38,.42,-.82))
  const handPos=new Vector3(-.15,1.18+lift,.43)
  rightArm.contact(pose,{position:handPos.toArray(),rotation:bladeQ.clone().multiply(grip.katana.clone().invert()).toArray(),offset:palm},
    {pole:[-.52,-1,-.22],limits:true})
  applyJointLimits(pose)
  const prop=inHand(forwardKinematics(pose),'katana')
  const propQ=new Quaternion(...prop.rotation)
  const pommelPos=new Vector3(...pommel.position).applyQuaternion(propQ).add(new Vector3(...prop.position))
  leftArm.contact(pose,{position:pommelPos.toArray(),rotation:propQ.clone().multiply(new Quaternion(...pommel.rotation)).toArray(),offset:pommel.palm!},
    {pole:[.72,-.58,-.35],limits:true})
  hand('right',[0,82,0])
  hand('left',[0,78,0])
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

// Sekiro 1-hit explosive high-to-low diagonal guillotine slash (86 frames, cancel at 38):
// Calm idle -> low whip-coil & right step -> overhead apex leap -> blistering 6-frame diagonal
// cleave into ultra-low predator lunge -> sustained living zanshin hold (f=31..60, matching Sekiro
// weight and timing) -> athletic snap-rise and staggered C1 off-hand release (f=60..86).
type SlashRelease={prev?:Quaternion[],at60?:Quaternion[],axis?:Vector3[],angle?:number[],rearToe?:[number,number],pole?:Vector3}
function slash({pose,f,c,body,joint,hand,foot,leftArm}:Frame,rel?:SlashRelease,toeLocal?:readonly [number,number,number]){
  // Root z progression: coiled start, explosive forward lunge f=14..28, skid settle, clean rise.
  const rootZ=c([0,0,0],[8,.06,.02],[14,.28,.06],[21,.84,.12],[28,1.35,0],[62,1.35,0],[78,1.36,0],[86,1.36,0])
  pose.translations[2]=rootZ
  // Iconic Sekiro vertical wave with sustained living zanshin compression/breath (f=31 -> 40 -> 50 -> 60):
  const pelX=c([0,0,0],[11,-.08,0],[19,-.03,.01],[28,.06,0],[38,.075,0],[50,.068,0],[60,.055,0],[76,0,0],[86,0,0])
  const pelY=c([0,.94,0],[6,.81,-.03],[11,.72,0],[15,.78,.02],[19,.88,0],[24,.74,-.04],[28,.64,-.01],[38,.618,0],[50,.630,0],[60,.642,.003],[70,.82,.028],[80,.94,0],[86,.94,0])
  const pelZ=c([0,-.02,0],[11,-.06,0],[19,.04,.02],[28,.11,0],[38,.12,0],[50,.115,0],[60,.11,0],[78,-.02,0],[86,-.02,0])
  body(pelX,pelY,pelZ)

  // Max-power staggered kinetic-chain trunk (pelvis -> spine -> chest, 2f stagger):
  // - Full -86 deg right windup coil -> dramatic -24 deg back-arch overhead apex ->
  //   explosive 178-deg rotational whip into +92 deg left low follow-through!
  joint('pelvis',
    c([0,2,0],[11,24,0],[16,6,-2],[20,-2,0],[27,26,2],[38,29,0],[50,27.5,0],[60,26,0],[78,3,0],[86,2,0]),
    c([0,-6,0],[11,-36,0],[18,-32,4],[25,24,8],[31,38,0],[48,36,0],[60,34,0],[78,-5,0],[86,-6,0]),
    c([0,0,0],[11,-8,0],[19,5,0],[28,-7,0],[50,-6,0],[60,-6,0],[78,0,0],[86,0,0]))
  joint('spine',
    c([0,3,0],[12,14,0],[16,0,-2],[20,-10,0],[28,16,2],[39,19,0],[51,17.5,0],[61,16,0],[79,3,0],[86,3,0]),
    c([0,-3,0],[13,-22,0],[20,-18,4],[27,18,6],[32,24,0],[49,23,0],[61,21,0],[79,-3,0],[86,-3,0]),
    c([0,0,0],[12,-6,0],[20,4,0],[29,-5,0],[51,-4,0],[61,-4,0],[79,0,0],[86,0,0]))
  joint('chest',
    c([0,3,0],[13,8,0],[17,-2,-2],[21,-12,0],[29,14,2],[40,16,0],[52,14.5,0],[62,13.5,0],[80,3,0],[86,3,0]),
    c([0,-4,0],[14,-28,0],[21,-22,5],[28,22,7],[33,30,0],[50,28,0],[62,26,0],[80,-4,0],[86,-4,0]),
    c([0,0,0],[13,-6,0],[21,5,0],[30,-5,0],[52,-4,0],[62,-4,0],[80,0,0],[86,0,0]))
  // Head & neck counter-rotate sharply to stay locked forward and level on the target while the
  // shoulders coil -86 deg right and whip +92 deg left.
  joint('neck',
    c([0,-3,0],[13,-16,0],[21,12,0],[29,-24,0],[61,-22,0],[80,-3,0],[86,-3,0]),
    c([0,5,0],[14,38,0],[21,34,0],[29,-38,0],[62,-36,0],[80,5,0],[86,5,0]),
    c([0,0,0],[13,10,0],[21,-7,0],[29,9,0],[61,7,0],[80,0,0],[86,0,0]))
  joint('head',
    c([0,-2,0],[14,-14,0],[22,10,0],[30,-22,0],[62,-20,0],[81,-2,0],[86,-2,0]),
    c([0,6,0],[14,36,0],[22,32,0],[30,-36,0],[62,-34,0],[81,6,0],[86,6,0]),
    c([0,0,0],[14,8,0],[22,-6,0],[30,8,0],[62,7,0],[81,0,0],[86,0,0]))

  // Max-range clavicle throw: yank right shoulder way back & high during windup/apex,
  // then drive it ALL the way across (+28 deg) into the deep left follow-through!
  joint('rightClavicle',
    c([0,0,0],[14,-14,0],[20,-16,0],[28,12,0],[60,12,0],[80,0,0],[86,0,0]),
    c([0,-3,0],[14,-18,0],[20,-14,3],[28,28,0],[60,26,0],[80,-3,0],[86,-3,0]),
    c([0,2,0],[14,-16,0],[20,-22,0],[28,8,0],[60,8,0],[80,2,0],[86,2,0]))
  joint('leftClavicle',
    c([0,0,0],[14,-10,0],[20,-14,0],[28,10,0],[60,10,0],[80,0,0],[86,0,0]),
    c([0,-4,0],[14,26,0],[20,24,0],[28,14,0],[60,12,0],[80,-4,0],[86,-4,0]),
    c([0,-2,0],[14,12,0],[20,18,0],[28,-8,0],[60,-8,0],[80,-2,0],[86,-2,0]))

  // Footwork (world-space tracks so planted feet never slide, hover, scrape, or double-hop):
  // - Right foot leads forward into the low-left slice finish (z=1.72), leaving the character
  //   in Meridian's exact right-foot-forward starting stance so Hit 2 lunges left-foot-forward!
  // - Left foot plants firmly at f=7 at z=0.06 BEFORE right launches at f=15, then sweeps in
  //   a clean single-peak arc (f=19..28) into compact rear toe-planted support (z=0.96, pinned
  //   leftToe XZ across f=28..61), gathering at f=74 before the right lead foot settles back.
  const lFootX=c([0,.15,0],[7,.20,0],[18,.20,0],[28,.20,0],[61,.20,0],[74,.15,0],[86,.15,0])
  const lFootY=c([0,0,0],[3,.03,0],[7,0,-.01,0],[18,0,0],[22,.11,.015],[25,.085,-.03],[28,0,-.02,0],[61,0,0],[68,.07,0],[74,0,-.02,0],[86,0,0])
  const lFootZ=c([0,.08,0],[7,.06,0],[18,.06,0],[23,.54,.10],[28,.96,0],[61,.96,0],[74,1.28,0],[86,1.28,0])
  const lFootYaw=c([0,8,0],[7,12,0],[18,12,0],[28,6,0],[61,6,0],[74,8,0],[86,8,0])
  const lFootPitch=c([0,0,0],[7,0,0],[16,2,0],[19,18,4],[22,30,0],[26,26,-2],[28,24,0],[40,24,0],[61,24,0],[68,16,0],[74,0,0],[86,0,0])
  const lFootCurl=c([0,0,0],[16,0,0],[21,15,0],[28,15,0],[61,15,0],[68,10,0],[74,0,0],[86,0,0])
  const lFootPlant=f<=2||f>=7&&f<=18||f>=28&&f<=61||f>=74
  foot('left',lFootX,lFootY,lFootZ,lFootYaw,lFootPitch,lFootCurl,lFootPlant)
  // Pin the loaded rear left-toe contact anchor in world XZ across f=28..61 (<2 mm total drift).
  if(rel&&toeLocal&&f>=28&&f<=61){
    const la=pose.skeleton.index('leftAnkle')
    const toeWorld=()=>{
      const w=forwardKinematics(pose)
      const q=new Quaternion().fromArray(w.rotations,4*la)
      return new Vector3(...toeLocal).applyQuaternion(q).add(new Vector3().fromArray(w.translations,3*la))
    }
    if(Math.abs(f-28)<1e-4){
      const t0=toeWorld()
      rel.rearToe=[t0.x,t0.z]
    }else if(rel.rearToe){
      let ax=lFootX,az=lFootZ
      for(let iter=0;iter<3;iter++){
        const cur=toeWorld()
        const dx=rel.rearToe[0]-cur.x,dz=rel.rearToe[1]-cur.z
        if(Math.hypot(dx,dz)<.0005)break
        ax+=dx;az+=dz
        foot('left',ax,lFootY,az,lFootYaw,lFootPitch,lFootCurl,lFootPlant)
      }
    }
  }

  // Right foot anchors the coil (f=0..15) until left support is 100% settled, launches in a
  // dynamic lunge arc (f=16..26), slams flat forward at z=1.72 and stays planted through f=77.
  foot('right',
    c([0,-.15,0],[15,-.15,0],[20,-.18,0],[26,-.20,0],[77,-.20,0],[84,-.15,0],[86,-.15,0]),
    c([0,0,0],[15,0,0,.02],[20,.20,0],[26,0,-.06,0],[77,0,0],[81,.04,0],[84,0,-.01,0],[86,0,0]),
    c([0,-.08,0],[15,-.08,0],[21,.95,.22],[26,1.72,.03,0],[77,1.72,0],[84,1.46,0],[86,1.46,0]),
    c([0,-10,0],[15,-10,0],[20,-6,0],[26,-4,0],[77,-4,0],[84,-10,0],[86,-10,0]),
    c([0,0,0],[15,4,0],[18,20,0],[22,-10,0],[26,0,0],[77,0,0],[81,6,0],[84,0,0],[86,0,0]),
    c([0,0,0],[16,10,0],[21,-4,0],[26,0,0],[77,0,0],[81,4,0],[84,0,0],[86,0,0]),
    f<=15||f>=26&&f<=77||f>=84)

  // Max-range right-arm sweep: coil deep behind right shoulder (f=14) -> max overhead/back
  // reach (-142 deg shoulder, -12 deg cocked wrist at f=20) -> blistering full-reach whip ->
  // downward-angled diagonal slice swept ALL the way behind the left hip (dir.y=-0.25, z=-0.72):
  joint('rightShoulder',
    c([0,6,0],[14,-112,-8],[20,-142,0],[25,-68,6],[28,-63,0],[31,-63,0],[40,-65,0],[50,-62,0],[60,-60,1],[72,-24,5],[80,4,0],[86,6,0]),
    c([0,-8,0],[14,48,2],[20,38,0],[25,12,-2],[28,10,0],[31,10,0],[40,11,0],[50,10,0],[60,9,0],[72,-12,-2],[80,-9,0],[86,-8,0]),
    c([0,-11,0],[14,-16,0],[20,-12,0],[25,8,0],[28,6,0],[31,6,0],[40,6,0],[50,6,0],[60,6,0],[72,-8,0],[80,-11,0],[86,-11,0]))
  joint('rightElbow',
    c([0,-32,0],[14,-114,-4],[20,-66,6],[25,-48,8],[28,-48,0],[31,-46,0],[40,-48,0],[50,-45,0],[60,-47,1],[72,-44,0],[80,-33,0],[86,-32,0]))
  joint('rightWrist',
    c([0,10,0],[14,-4,0],[20,-12,0],[25,52,6],[28,64,-1],[31,65,0],[40,65,0],[50,63,0],[60,60,-1],[72,18,0],[80,11,0],[86,10,0]),
    c([0,-16,0],[14,-12,0],[20,-10,0],[25,18,10],[28,38,4],[31,41,0],[40,41,0],[50,39,0],[60,37,-2],[72,8,-7],[80,-15,0],[86,-16,0]),
    c([0,6,0],[14,-30,0],[20,-26,0],[25,-34,4],[28,-38,0],[31,-39,0],[40,-39,0],[50,-38,0],[60,-36,0],[72,6,0],[80,6,0],[86,6,0]))
  // Clamp trunk, clavicles, legs, and right arm BEFORE solving the left hand onto the
  // pommel so authorCombat()'s final applyJointLimits() cannot shift the sword out of the palm.
  applyJointLimits(pose)

  // Left arm: relaxed idle (f=0..3) -> gathers onto katana pommel early during windup (f=3..11) ->
  // stays locked (0 mm, 0 deg) with branch-continuous elbow swivel through coil, cleave, and zanshin
  // (f=11..60) -> staggered C1-continuous release from exact f=60 locked pose (f=60..80).
  joint('leftShoulder',
    c([0,4,0],[10,-32,0],[62,-38,0],[71,-16,2],[79,2,0],[86,4,0]),
    c([0,6,0],[10,16,0],[62,14,0],[71,9,-1],[79,6,0],[86,6,0]),
    c([0,8,0],[10,12,0],[62,8,0],[71,9,0],[79,8,0],[86,8,0]))
  joint('leftElbow',c([0,-20,0],[10,-60,0],[62,-56,0],[71,-36,2],[79,-22,0],[86,-20,0]))
  joint('leftWrist',
    c([0,0,0],[62,8,0],[71,3,0],[79,0,0],[86,0,0]),
    c([0,0,0],[62,-10,0],[71,-4,0],[79,0,0],[86,0,0]),
    0)
  const ls=pose.skeleton.index('leftShoulder'),le=pose.skeleton.index('leftElbow'),lw=pose.skeleton.index('leftWrist')
  const armBones=[ls,le,lw] as const
  if(f<=60){
    const gather=c([0,0,0],[2,0,0],[11,1,0],[60,1,0])
    if(gather>.01){
      const base=armBones.map(b=>new Quaternion().fromArray(pose.rotations,4*b))
      const prop=inHand(forwardKinematics(pose),'katana')
      const q=new Quaternion(...prop.rotation)
      const pt=new Vector3(...pommel.position).applyQuaternion(q).add(new Vector3(...prop.position))
      const qPom=q.clone().multiply(new Quaternion(...pommel.rotation))
      // Keep the left elbow clear outside the ribcage (torsoDist >= 25 cm at f=28..60)
      // while staying 0 mm / 0 deg locked onto the pommel through the entire strike.
      const guidePole=new Vector3(
        c([0,-.10,0],[12,-.24,0],[20,-.11,0],[22,.26,0],[25,-.65,0],[28,-.85,0],[31,-.85,0],[60,-.82,0]),
        c([0,-.85,0],[12,-.76,0],[20,.43,0],[22,-.21,0],[25,-.55,0],[28,.14,0],[31,.16,0],[60,.15,0]),
        c([0,.55,0],[12,.61,0],[20,.90,0],[22,.94,0],[25,-.45,0],[28,-.50,0],[31,-.50,0],[60,-.52,0])
      ).normalize()
      const prefPole=rel?.pole?rel.pole.clone().lerp(guidePole,.45).normalize():guidePole
      const solved=leftArm.contact(pose,{position:pt.toArray(),rotation:qPom.toArray(),offset:pommel.palm!},
        {pole:prefPole.toArray(),limits:true})
      if(rel)rel.pole=new Vector3(...solved.pole)
      if(rel&&Math.abs(f-59.75)<1e-4){
        rel.prev=armBones.map(b=>new Quaternion().fromArray(pose.rotations,4*b))
      }
      if(rel&&Math.abs(f-60)<1e-4){
        rel.at60=armBones.map(b=>new Quaternion().fromArray(pose.rotations,4*b))
        rel.axis=[]
        rel.angle=[]
        armBones.forEach((_,k)=>{
          const p=rel.prev?.[k]??rel.at60![k]
          const dq=p.clone().invert().multiply(rel.at60![k])
          if(dq.w<0)dq.set(-dq.x,-dq.y,-dq.z,-dq.w)
          const sinH=Math.hypot(dq.x,dq.y,dq.z)
          rel.angle![k]=2*Math.atan2(sinH,dq.w)
          rel.axis![k]=sinH>1e-6?new Vector3(dq.x/sinH,dq.y/sinH,dq.z/sinH):new Vector3(1,0,0)
        })
      }
      if(gather<.999){
        armBones.forEach((b,k)=>{
          const solved=new Quaternion().fromArray(pose.rotations,4*b)
          if(base[k].dot(solved)<0)solved.set(-solved.x,-solved.y,-solved.z,-solved.w)
          base[k].slerp(solved,gather).toArray(pose.rotations,4*b)
        })
      }
    }
  }else if(rel?.at60?.length===3){
    // Exact C1 velocity-continuous release: carry incoming 240 Hz angular velocity at f=60 with
    // smooth exponential decay (d/df = exact incoming velocity at f=60+) while staggering the
    // withdrawal across wrist (f=60..74), elbow (f=61..77), and shoulder (f=62..80).
    const df=f-60
    const carrySteps=(df/.25)*Math.exp(-df/3.5)
    const weights=[
      c([60,0,0],[62,0,0],[71,.48,.06],[80,1,0],[86,1,0]),
      c([60,0,0],[61,0,0],[70,.50,.06],[77,1,0],[86,1,0]),
      c([60,0,0],[67,.46,.07],[74,1,0],[86,1,0])
    ]
    armBones.forEach((b,k)=>{
      const t=Math.max(0,Math.min(1,weights[k]))
      if(t>=.999)return
      const target=new Quaternion().fromArray(pose.rotations,4*b)
      const start=rel.at60![k].clone()
      const ang=(rel.angle?.[k]??0)*carrySteps
      if(Math.abs(ang)>1e-6)start.multiply(new Quaternion().setFromAxisAngle(rel.axis![k],ang))
      if(start.dot(target)<0)target.set(-target.x,-target.y,-target.z,-target.w)
      start.slerp(target,t).toArray(pose.rotations,4*b)
    })
  }

  hand('right',[0,80,0],[11,84,0],[20,86,0],[28,88,0],[60,84,0],[80,80,0],[86,80,0])
  // Staggered release: left fingers close as the hand gathers (f=4..11) and begin opening
  // at f=59..65 BEFORE the arm pulls back at f=60..80.
  hand('left',[0,18,0],[4,28,0],[11,78,0],[28,84,0],[59,80,0],[65,30,-4],[74,18,0],[86,18,0])
}

// Hit 2: Exact skeletal retarget of Meridian's slashStudy rightward lunge swipe (96 frames, cancel at 54).
// - f=0..25: deep right-foot-forward windup pulling torso +97 deg left (+25 deg roll) and sword behind the head/shoulder.
// - f=25..40: explosive forward lunge launching left leg forward while holding the behind-head coil until release.
// - f=40..46: low front cut whipping into wide right sweep across 43 deg forward chest pitch.
// - f=46..60: high-back-right follow-through (-78 deg right twist, -28 deg roll, horizontal-right blade high behind shoulder).
// - f=60..96: wide Meridian drop-arc recovery and smooth settle into calm right-flank katanaCarry.
const meridianKnots=[0,6,12,18,22,25,28,31,34,36,38,39,40,41,42,43,44,46,48,52,58,66,76,86] as const
const meridianPel:[number,number,number][]=[[-0.076,0.733,0],[-0.094,0.702,-0.039],[-0.114,0.655,-0.126],[-0.109,0.635,-0.216],[-0.107,0.633,-0.255],[-0.106,0.633,-0.26],[-0.094,0.641,-0.069],[-0.066,0.658,0.25],[-0.028,0.677,0.487],[-0.001,0.68,0.629],[0.025,0.676,0.771],[0.037,0.67,0.842],[0.049,0.66,0.908],[0.06,0.642,0.955],[0.07,0.622,0.986],[0.079,0.608,1.004],[0.087,0.605,1.012],[0.103,0.608,1.009],[0.12,0.609,1.002],[0.129,0.611,1.026],[0.121,0.623,1.045],[0.104,0.637,1.046],[0.074,0.674,1.046],[0.055,0.699,1.046]]
const meridianQ:Record<string,[number,number,number,number][]>={
  pelvis:[[0.1738,0.1567,-0.0256,0.9719],[0.1775,0.2365,-0.0309,0.9548],[0.1814,0.3951,-0.0411,0.8996],[0.1729,0.405,-0.0719,0.8949],[0.1705,0.405,-0.0772,0.8949],[0.1705,0.405,-0.077,0.8949],[0.18,0.4051,-0.0499,0.895],[0.1775,0.2356,-0.0308,0.955],[0.1675,0.0565,-0.0187,0.9841],[0.1645,0.0157,-0.0159,0.9861],[0.1621,-0.0144,-0.0138,0.9866],[0.1595,-0.0455,-0.0116,0.9861],[0.1559,-0.0843,-0.0089,0.9841],[0.1516,-0.1284,-0.0057,0.98],[0.1467,-0.1755,-0.0024,0.9735],[0.1413,-0.2232,0.0011,0.9645],[0.1357,-0.2691,0.0045,0.9535],[0.1251,-0.3558,0.0115,0.9261],[0.1176,-0.4094,0.0199,0.9045],[0.1154,-0.4094,0.0261,0.9046],[0.1165,-0.4094,0.0206,0.9046],[0.1182,-0.3324,0.0057,0.9357],[0.118,-0.2114,-0.0093,0.9702],[0.1177,-0.1874,-0.0122,0.9751]],
  spine:[[-0.0443,0.0272,-0.0161,0.9985],[-0.0279,0.028,0.0114,0.9992],[-0.0226,0.0614,0.0553,0.9963],[-0.0192,0.2468,0.0309,0.9684],[-0.0068,0.2569,0.0404,0.9656],[-0.0035,0.2568,0.0463,0.9653],[0.0256,0.1496,0.0571,0.9868],[0.0784,0.0774,0.0423,0.993],[0.0871,0.0393,0.0098,0.9954],[0.0846,0.031,0.004,0.9959],[0.098,0.0183,-0.0038,0.995],[0.1078,0.006,-0.014,0.9941],[0.1134,-0.0081,-0.0282,0.9931],[0.1111,-0.0224,-0.0438,0.9926],[0.1013,-0.0357,-0.0575,0.9925],[0.0874,-0.0471,-0.0675,0.9928],[0.0728,-0.0563,-0.0736,0.993],[0.0498,-0.0685,-0.078,0.9934],[0.0414,-0.0941,-0.0781,0.9916],[0.0469,-0.135,-0.0773,0.9867],[0.0405,-0.112,-0.0716,0.9903],[0.0274,-0.0739,-0.0659,0.9947],[0.0089,-0.0522,-0.0665,0.9964],[0.0033,-0.0409,-0.0699,0.9967]],
  chest:[[0.0443,-0.0272,0.0161,-0.9985],[0.0279,-0.028,-0.0114,-0.9992],[0.0226,-0.0614,-0.0553,-0.9963],[0.0231,-0.1187,-0.0281,-0.9923],[0.013,-0.1557,-0.0389,-0.987],[0.0106,-0.1576,-0.0452,-0.9864],[-0.0236,-0.1157,-0.0579,-0.9913],[-0.0784,-0.0774,-0.0423,-0.993],[-0.0871,-0.0393,-0.0098,-0.9954],[-0.0846,-0.031,-0.004,-0.9959],[-0.098,-0.0183,0.0038,-0.995],[-0.1078,-0.006,0.014,-0.9941],[-0.1134,0.0081,0.0282,-0.9931],[-0.1111,0.0224,0.0438,-0.9926],[-0.1013,0.0357,0.0575,-0.9925],[-0.0874,0.0471,0.0675,-0.9928],[-0.0728,0.0563,0.0736,-0.993],[-0.0498,0.0685,0.078,-0.9934],[-0.0401,0.0771,0.0788,-0.9931],[-0.0433,0.0901,0.0794,-0.9918],[-0.0389,0.0904,0.0725,-0.9925],[-0.0274,0.0739,0.0659,-0.9947],[-0.0089,0.0522,0.0665,-0.9964],[-0.0033,0.0409,0.0699,-0.9967]],
  neck:[[0.0202,-0.058,0.0142,0.998],[0.0058,-0.0746,0.0108,0.9971],[0.0078,-0.116,0.0107,0.9932],[0.0469,-0.1416,0.0273,0.9884],[0.0525,-0.17,0.038,0.9833],[0.0519,-0.1777,0.0404,0.9819],[0.0328,-0.1235,0.0221,0.9916],[0.009,-0.0179,0.0049,0.9998],[0.0082,0.075,0.0016,0.9971],[0.0098,0.0954,0.0007,0.9954],[-0.005,0.0956,-0.011,0.9953],[-0.0174,0.0955,-0.0183,0.9951],[-0.0277,0.0952,-0.0224,0.9948],[-0.0323,0.0951,-0.0233,0.9947],[-0.031,0.0955,-0.0227,0.9947],[-0.0257,0.0961,-0.0224,0.9948],[-0.019,0.0969,-0.0229,0.9948],[-0.0079,0.0982,-0.0253,0.9948],[0.0003,0.0957,-0.0272,0.995],[0.0112,0.0832,-0.03,0.996],[0.0159,0.0821,-0.0346,0.9959],[0.0004,0.0981,-0.0303,0.9947],[-0.025,0.1159,-0.0361,0.9923],[-0.0333,0.1255,-0.0428,0.9906]],
  head:[[-0.0247,0.0709,-0.0173,-0.997],[-0.0071,0.0911,-0.0132,-0.9957],[-0.0095,0.1417,-0.0131,-0.9898],[-0.0573,0.1727,-0.0333,-0.9827],[-0.064,0.2072,-0.0463,-0.9751],[-0.0633,0.2165,-0.0493,-0.973],[-0.04,0.1507,-0.0269,-0.9874],[-0.011,0.0219,-0.006,-0.9997],[-0.01,-0.0916,-0.002,-0.9957],[-0.0119,-0.1165,-0.0008,-0.9931],[0.0061,-0.1168,0.0134,-0.993],[0.0213,-0.1166,0.0223,-0.9927],[0.0338,-0.1163,0.0274,-0.9923],[0.0395,-0.1162,0.0285,-0.992],[0.0379,-0.1166,0.0278,-0.9921],[0.0314,-0.1174,0.0274,-0.9922],[0.0233,-0.1183,0.028,-0.9923],[0.0097,-0.1199,0.0309,-0.9923],[-0.0003,-0.1169,0.0332,-0.9926],[-0.0137,-0.1016,0.0366,-0.9941],[-0.0194,-0.1002,0.0423,-0.9939],[-0.0005,-0.1198,0.037,-0.9921],[0.0305,-0.1415,0.0441,-0.9885],[0.0406,-0.1532,0.0523,-0.986]],
  rightClavicle:[[-0.0329,-0.1724,-0.0158,-0.9843],[-0.0348,-0.1656,-0.0533,-0.9841],[-0.0193,-0.2085,-0.0507,-0.9765],[-0.0163,-0.257,0.0014,-0.9663],[-0.0156,-0.2568,-0.0459,-0.9653],[-0.0136,-0.2566,-0.0613,-0.9645],[-0.0283,-0.257,0.0124,-0.9659],[-0.0463,-0.2554,0.1035,-0.9602],[-0.0765,-0.2537,0.1437,-0.9535],[-0.0845,-0.2532,0.1523,-0.9516],[-0.0881,-0.253,0.1545,-0.951],[-0.0922,-0.253,0.1525,-0.9509],[-0.0989,-0.2532,0.1427,-0.9517],[-0.1081,-0.2536,0.122,-0.9535],[-0.1062,-0.2047,0.1045,-0.9674],[-0.0948,-0.1317,0.0945,-0.9822],[-0.0813,-0.0609,0.0907,-0.9907],[-0.0659,0.0441,0.0997,-0.9919],[-0.0719,0.0976,0.1163,-0.9858],[-0.0895,0.1248,0.1048,-0.9826],[-0.0806,0.1095,0.0378,-0.99],[-0.0464,0.0631,-0.0169,-0.9968],[0.0082,0.0293,-0.0012,-0.9995],[0.027,0.0102,0.0231,-0.9993]],
  leftClavicle:[[-0.0367,0.0397,0.0091,-0.9985],[-0.0392,0.0652,0.0458,-0.9961],[-0.0327,0.019,0.0495,-0.9981],[-0.0561,-0.1302,-0.0365,-0.9892],[-0.0501,-0.1477,-0.0403,-0.9869],[-0.044,-0.1482,-0.0363,-0.9873],[-0.0734,-0.1798,-0.0046,-0.9809],[-0.1412,-0.2279,0.0176,-0.9632],[-0.1854,-0.2526,0.0201,-0.9494],[-0.1864,-0.2525,0.024,-0.9492],[-0.1851,-0.2375,0.0232,-0.9533],[-0.1678,-0.1653,0.0375,-0.9711],[-0.1454,-0.0754,0.0588,-0.9847],[-0.1247,0.0316,0.0953,-0.9871],[-0.1049,0.1249,0.1349,-0.9773],[-0.0854,0.1838,0.1584,-0.9664],[-0.0676,0.2191,0.1646,-0.9593],[-0.0418,0.2542,0.1446,-0.9554],[-0.034,0.2554,0.1096,-0.96],[-0.0437,0.2561,0.0754,-0.9627],[-0.0391,0.2566,0.0454,-0.9647],[-0.0248,0.2363,0.0569,-0.9697],[0.0225,0.1549,0.073,-0.985],[0.045,0.1291,0.0839,-0.9871]],
  rightShoulder:[[0.0594,-0.309,-0.1709,0.9337],[0.0525,-0.3119,-0.1934,0.9287],[-0.0785,-0.0854,-0.2362,0.9648],[-0.3334,0.263,-0.2204,0.8781],[-0.4341,0.3836,-0.2082,0.7881],[-0.4536,0.4059,-0.2045,0.7666],[-0.5433,0.4144,-0.267,0.6796],[-0.683,0.4048,-0.3691,0.4832],[-0.7869,0.3439,-0.3795,0.3441],[-0.7882,0.3414,-0.3814,0.3417],[-0.7117,0.3433,-0.5075,0.3435],[-0.5637,0.3583,-0.6306,0.3953],[-0.4356,0.3023,-0.7339,0.4246],[-0.2089,0.2516,-0.8103,0.4863],[-0.0842,0.3257,-0.759,0.5574],[-0.0564,0.402,-0.6877,0.6019],[0.0024,0.419,-0.6416,0.6425],[0.2817,0.4198,-0.5809,0.6379],[0.4126,0.3893,-0.5213,0.6375],[0.4414,0.3873,-0.5122,0.6267],[0.4005,0.3974,-0.5506,0.6153],[0.1954,0.5141,-0.5249,0.6496],[0.0601,0.5652,-0.3175,0.7591],[0.0764,0.5376,-0.251,0.8013]],
  rightElbow:[[-0.9064,0,0,0.4224],[-0.9064,0,0,0.4225],[-0.8484,0,0,0.5294],[-0.6982,0,0,0.7159],[-0.6171,0,0,0.7869],[-0.5993,0,0,0.8005],[-0.594,0,0,0.8045],[-0.5845,0,0,0.8114],[-0.5769,0,0,0.8168],[-0.5751,0,0,0.8181],[-0.5106,0,0,0.8598],[-0.4218,0,0,0.9067],[-0.3241,0,0,0.946],[-0.2647,0,0,0.9643],[-0.2492,0,0,0.9685],[-0.2423,0,0,0.9702],[-0.2151,0,0,0.9766],[-0.1305,0,0,0.9915],[-0.1009,0,0,0.9949],[-0.0996,0,0,0.995],[-0.0995,0,0,0.995],[-0.0996,0,0,0.995],[-0.0996,0,0,0.995],[-0.0996,0,0,0.995]],
  rightWrist:[[0.2157,0.3498,-0.2267,-0.883],[0.2157,0.3498,-0.2268,-0.883],[0.191,0.2342,-0.2536,-0.9189],[0.1534,-0.0238,-0.1308,-0.9792],[0.1415,-0.1557,-0.1543,-0.9654],[0.1381,-0.1883,-0.1591,-0.9593],[0.1619,-0.1326,-0.0777,-0.9748],[0.1487,-0.0028,0.0776,-0.9858],[0.1295,0.0899,0.1146,-0.9808],[0.1523,0.0889,0.127,-0.9761],[0.1225,0.1734,0.0989,-0.9722],[0.1602,0.2252,0.1234,-0.9531],[0.088,0.283,0.1005,-0.9498],[-0.0183,0.4124,-0.0134,-0.9107],[-0.012,0.5163,-0.1072,-0.8496],[-0.0187,0.5312,-0.072,-0.844],[-0.0169,0.5095,-0.0139,-0.8602],[-0.0255,0.6365,0.1379,-0.7584],[-0.1357,0.6132,0.2085,-0.7497],[-0.1359,0.6241,0.2076,-0.7409],[-0.1859,0.613,0.2233,-0.7347],[-0.2048,0.5897,0.1639,-0.7638],[-0.1742,0.5605,0.1505,-0.7955],[-0.1014,0.5724,0.0895,-0.8087]],
  leftShoulder:[[0.2336,0.0379,0.4038,0.8837],[0.2311,0.0356,0.4253,0.8743],[0.1869,-0.0729,0.4048,0.8921],[0.0957,-0.2287,0.2908,0.9241],[0.0636,-0.2789,0.2698,0.9194],[0.0584,-0.2891,0.2702,0.9165],[0.0359,-0.3012,0.3327,0.8929],[-0.0139,-0.3144,0.4221,0.8502],[-0.0323,-0.3117,0.485,0.8164],[-0.0244,-0.3096,0.5006,0.808],[-0.0928,-0.3434,0.5141,0.7805],[-0.1107,-0.3362,0.5327,0.7688],[-0.1224,-0.3274,0.5578,0.7528],[-0.122,-0.3116,0.5944,0.7312],[-0.1172,-0.3049,0.6317,0.703],[-0.1206,-0.3157,0.655,0.6758],[-0.1317,-0.3326,0.6649,0.6557],[-0.1641,-0.3592,0.6619,0.6371],[-0.2045,-0.3795,0.6432,0.6328],[-0.2393,-0.3916,0.6158,0.6404],[-0.2093,-0.3524,0.5955,0.6909],[-0.0192,-0.1985,0.575,0.7935],[0.1551,-0.0453,0.4929,0.8549],[0.1724,-0.0322,0.4827,0.858]],
  leftElbow:[[-0.9316,0,0,0.3635],[-0.9144,0,0,0.4048],[-0.7735,0,0,0.6338],[-0.5238,0,0,0.8519],[-0.3881,0,0,0.9216],[-0.3562,0,0,0.9344],[-0.3404,0,0,0.9403],[-0.3119,0,0,0.9501],[-0.2874,0,0,0.9578],[-0.2821,0,0,0.9594],[-0.3479,0,0,0.9375],[-0.4086,0,0,0.9127],[-0.4746,0,0,0.8802],[-0.5386,0,0,0.8426],[-0.5952,0,0,0.8036],[-0.6421,0,0,0.7666],[-0.6789,0,0,0.7342],[-0.7261,0,0,0.6876],[-0.7468,0,0,0.6651],[-0.7494,0,0,0.6621],[-0.7498,0,0,0.6617],[-0.7943,0,0,0.6075],[-0.8781,0,0,0.4784],[-0.908,0,0,0.419]],
  leftWrist:[[0.1795,0.2562,-0.3392,0.8872],[0.1787,0.2587,-0.3415,0.8857],[0.1744,0.2756,-0.3552,0.8761],[0.1706,0.293,-0.3711,0.8645],[0.1712,0.2958,-0.3773,0.8607],[0.1719,0.2951,-0.3783,0.8604],[0.1765,0.2778,-0.3663,0.8704],[0.1844,0.2469,-0.3441,0.8869],[0.1911,0.221,-0.3249,0.8995],[0.1924,0.2153,-0.3205,0.9022],[0.2019,0.1859,-0.31,0.9103],[0.2088,0.1628,-0.3009,0.9162],[0.2154,0.1394,-0.2912,0.9216],[0.2211,0.1179,-0.2816,0.9262],[0.226,0.0986,-0.2729,0.9299],[0.2299,0.0822,-0.2654,0.9327],[0.233,0.0687,-0.2591,0.9348],[0.2371,0.0504,-0.2505,0.9373],[0.2391,0.0418,-0.2465,0.9383],[0.2393,0.0406,-0.246,0.9384],[0.2392,0.041,-0.2461,0.9384],[0.2289,0.0856,-0.2661,0.9324],[0.204,0.1788,-0.3072,0.9122],[0.1918,0.2188,-0.3241,0.9002]],
}
const meridianBones=Object.keys(meridianQ) as (keyof typeof meridianQ)[]
const carryRestQ:Record<string,Quaternion>={
  pelvis:rotation(2,-6,0),spine:rotation(3,-3,0),chest:rotation(3,-4,0),
  neck:rotation(-3,3,0),head:rotation(-2,4,0),
  rightClavicle:rotation(0,-3,2),leftClavicle:rotation(0,-4,-2),
  rightShoulder:rotation(6,-8,-11),rightElbow:rotation(-32),rightWrist:rotation(10,-16,6),
  leftShoulder:rotation(4,6,8),leftElbow:rotation(-20),leftWrist:rotation(0,0,0),
}
type SwipeState={rearToe?:[number,number]}
function slashSwipe({pose,f,c,body,hand,foot}:Frame,state?:SwipeState,toeLocal?:readonly [number,number,number]){
  // Locate active Meridian knot interval (f=0..86 matches Meridian 0..1.57 s 1:1; f=80..96 eases into standing carry).
  const fm=Math.min(86,Math.max(0,f))
  let ki=0
  while(ki<meridianKnots.length-2&&fm>meridianKnots[ki+1])ki++
  const f0=meridianKnots[ki],f1=meridianKnots[ki+1]
  const u=f1>f0?(fm-f0)/(f1-f0):0
  const settle=c([0,0,0],[80,0,0],[89,.55,.06],[96,1,0])

  // Exact Meridian pelvis trajectory (x, y, rootZ) eased into calm standing stance at f=80..96.
  const pA=meridianPel[ki],pB=meridianPel[ki+1]
  const pelX=(pA[0]+(pB[0]-pA[0])*u)*(1-settle)
  const pelY=(pA[1]+(pB[1]-pA[1])*u)*(1-settle)+.94*settle
  const rootZ=pA[2]+(pB[2]-pA[2])*u
  pose.translations[2]=rootZ
  body(pelX,pelY,-.02*settle)

  // Exact Meridian retargeted local bone rotations via shortest-arc quaternion slerp (zero Euler gimbal lock).
  const qa=new Quaternion(),qb=new Quaternion()
  for(const b of meridianBones){
    const arr=meridianQ[b]
    qa.set(arr[ki][0],arr[ki][1],arr[ki][2],arr[ki][3])
    qb.set(arr[ki+1][0],arr[ki+1][1],arr[ki+1][2],arr[ki+1][3])
    if(qa.dot(qb)<0)qb.set(-qb.x,-qb.y,-qb.z,-qb.w)
    qa.slerp(qb,u)
    if(settle>1e-4){
      const rest=carryRestQ[b]
      qb.copy(rest)
      if(qa.dot(qb)<0)qb.set(-qb.x,-qb.y,-qb.z,-qb.w)
      qa.slerp(qb,settle)
    }
    qa.toArray(pose.rotations,4*pose.skeleton.index(b))
  }

  // Smooth outward head-clearance arc during the wind-up sweep (f=6..24) so the katana
  // passes cleanly outside the left side of the head (min skull distance >= 23 cm on both rigs)
  // before settling into the exact behind-shoulder Meridian coil at f=24.
  const headClear=c([0,0,0],[6,0,0],[16,1,0],[24,0,0],[96,0,0])
  if(headClear>1e-4){
    const fwd=new Vector3(0,0,1)
    const premulWorld=(boneName:string,degAngle:number)=>{
      const idx=pose.skeleton.index(boneName),p=pose.skeleton.parents[idx]
      const w=forwardKinematics(pose)
      const pQ=p<0?new Quaternion():new Quaternion().fromArray(w.rotations,4*p)
      const curW=new Quaternion().fromArray(w.rotations,4*idx)
      const nextW=new Quaternion().setFromAxisAngle(fwd,degAngle*rad).multiply(curW)
      pQ.invert().multiply(nextW).normalize().toArray(pose.rotations,4*idx)
    }
    premulWorld('rightShoulder',-12*headClear)
    premulWorld('rightWrist',-24*headClear)
  }

  // Exact Meridian footwork:
  // - Right foot starts planted forward (z=+0.20, f=0..28), pushes off (f=28..34), lifts & plants
  //   behind on toes at z=0.54 (f=48..78, pinned rightToe XZ), then gathers to z=0.98 at f=92.
  const rFootX=c([0,-.16,0],[24,-.16,0],[32,-.22,0],[40,-.13,0],[48,-.12,0],[78,-.12,0],[92,-.15,0],[96,-.15,0])
  const rFootY=c([0,0,0],[28,0,0],[36,.04,0],[41,.07,0],[48,0,-.02,0],[78,0,0],[85,.07,0],[92,0,-.02,0],[96,0,0])
  const rFootZ=c([0,.20,0],[26,.20,0],[34,.24,0],[41,.28,.02],[48,.54,0],[78,.54,0],[92,.98,0],[96,.98,0])
  const rFootYaw=c([0,-7,0],[26,-7,0],[36,-14,0],[48,-32,0],[78,-32,0],[92,-10,0],[96,-10,0])
  const rFootPitch=c([0,0,0],[26,0,0],[34,26,0],[40,36,0],[48,26,0],[78,26,0],[85,14,0],[92,0,0],[96,0,0])
  const rFootCurl=c([0,0,0],[26,0,0],[34,14,0],[48,15,0],[78,15,0],[85,8,0],[92,0,0],[96,0,0])
  const rFootPlant=f<=28||f>=48&&f<=78||f>=92
  foot('right',rFootX,rFootY,rFootZ,rFootYaw,rFootPitch,rFootCurl,rFootPlant)
  if(state&&toeLocal&&f>=48&&f<=78){
    const ra=pose.skeleton.index('rightAnkle')
    const toeWorld=()=>{
      const w=forwardKinematics(pose)
      const q=new Quaternion().fromArray(w.rotations,4*ra)
      return new Vector3(...toeLocal).applyQuaternion(q).add(new Vector3().fromArray(w.translations,3*ra))
    }
    if(Math.abs(f-48)<1e-4){
      const t0=toeWorld()
      state.rearToe=[t0.x,t0.z]
    }else if(state.rearToe){
      let ax=rFootX,az=rFootZ
      for(let iter=0;iter<3;iter++){
        const cur=toeWorld()
        const dx=state.rearToe[0]-cur.x,dz=state.rearToe[1]-cur.z
        if(Math.hypot(dx,dz)<.0005)break
        ax+=dx;az+=dz
        foot('right',ax,rFootY,az,rFootYaw,rFootPitch,rFootCurl,rFootPlant)
      }
    }
  }

  // - Left foot starts planted behind (z=-0.40, f=0..25), drives high forward (f=26..39), slams
  //   flat forward at z=1.22 (f=40..86), then settles cleanly to z=1.12 at f=94.
  foot('left',
    c([0,.14,0],[25,.14,0],[32,.09,0],[40,.16,0],[86,.16,0],[94,.15,0],[96,.15,0]),
    c([0,0,0],[25,0,0,.01],[35,.15,0],[40,0,-.05,0],[86,0,0],[90,.04,0],[94,0,-.01,0],[96,0,0]),
    c([0,-.40,0],[25,-.40,0],[33,.46,.16],[40,1.22,.02,0],[86,1.22,0],[94,1.12,0],[96,1.12,0]),
    c([0,-10,0],[25,-10,0],[35,4,0],[40,7,0],[86,7,0],[94,7,0],[96,7,0]),
    c([0,24,0],[25,24,0],[35,34,0],[38,14,0],[40,0,0],[86,0,0],[90,6,0],[94,0,0],[96,0,0]),
    c([0,12,0],[25,12,0],[35,16,0],[40,0,0],[86,0,0],[90,4,0],[94,0,0],[96,0,0]),
    f<=25||f>=40&&f<=86||f>=94)

  hand('right',[0,84,0],[24,86,0],[42,88,0],[66,84,0],[90,80,0],[96,80,0])
  hand('left',[0,48,0],[24,56,0],[48,72,0],[66,66,0],[88,18,0],[96,18,0])
}

export function authorCombat(rig:Rig,ground:GroundConstraint){
  const {skeleton}=rig,{clearFloor}=bindGround(skeleton,ground)
  function take(name:string,length:number,animate:(sample:Frame)=>void,events:Record<string,unknown>={}){
    const poses=Array.from({length:length*4+1},(_,i)=>{
      const sample=frame(rig,i/4)
      animate(sample)
      const {pose}=sample
      applyJointLimits(pose)
      clearFloor(pose,forwardKinematics(pose))
      return pose
    })
    const clip=clipFromPoses(skeleton,name,poses,240)
    const metadata={family:'combat',gait:'idle',events}
    return {clip,loop:false,metadata}
  }
  const slashRelease:SlashRelease={},swipeState:SwipeState={}
  return [
    take('combatReady',2,s=>guard(s,false)),take('katanaCarry',2,s=>guard(s,true)),
    take('katanaGuard',2,s=>guard(s,true,true)),
    take('tablePickup',33,pickup,{equip:16,reachEnd:18,end:33}),
    take('katanaSlash',86,s=>slash(s,slashRelease,rig.toe),{cancel:38}),
    take('katanaSlash2',96,s=>slashSwipe(s,swipeState,rig.toe),{cancel:54}),
    take('carbineAimNeutral',2,s=>carbine(s,0)),take('carbineAimUp',2,s=>carbine(s,35)),
    take('carbineAimDown',2,s=>carbine(s,-35)),
    take('carbineRecoil',14,s=>carbine(s,0),{end:14})
  ]
}
