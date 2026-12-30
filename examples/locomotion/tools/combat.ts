import {Euler,Matrix4,Quaternion,Vector3} from 'three'
import {createPose,forwardKinematics} from '@bungine/renderer/animation'
import {createLimbSolver} from '@bungine/renderer/animation/ik'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {bindGround,clipFromPoses,type GroundConstraint} from '../../../pipeline/animation-clips/src/cook.ts'
import type {createRig} from '../rig.ts'
import {foregrip,grip,gripReach,inHand,palm,pommel,reach} from '../props.ts'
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
  const origin=new Vector3(0,stanceHeight+(pumps?.102:.044),-.023)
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

function guard({pose,pumps,stance,joint,hand}:Frame,sword:boolean,raised=false){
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
  reach(pose,'right',handPos,bladeQ.clone().multiply(grip.katana.clone().invert()),palm,new Vector3(-.52,-1,-.22))
  applyJointLimits(pose)
  const prop=inHand(forwardKinematics(pose),'katana')
  const propQ=new Quaternion(...prop.rotation)
  const pommelPos=new Vector3(...pommel.position).applyQuaternion(propQ).add(new Vector3(...prop.position))
  gripReach(pose,'left',pommelPos,propQ.clone().multiply(new Quaternion(...pommel.rotation)),pommel.palm!,new Vector3(.72,-.58,-.35))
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
function slash({pose,f,c,pumps,body,joint,hand,foot}:Frame,rel?:SlashRelease,toeLocal?:readonly [number,number,number]){
  const lift=pumps?.062:0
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
  // Head & neck counter-rotate sharply to stay locked forward on the target while the
  // shoulders coil -86 deg right and whip +92 deg left (posture stabilizer refines roll=0).
  joint('neck',
    c([0,-3,0],[13,-16,0],[21,12,0],[29,-24,0],[61,-22,0],[80,-3,0],[86,-3,0]),
    c([0,5,0],[14,38,0],[21,34,0],[29,-38,0],[62,-36,0],[80,5,0],[86,5,0]))
  joint('head',
    c([0,-2,0],[14,-14,0],[22,10,0],[30,-22,0],[62,-20,0],[81,-2,0],[86,-2,0]),
    c([0,6,0],[14,36,0],[22,32,0],[30,-36,0],[62,-34,0],[81,6,0],[86,6,0]))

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
      const solvedPole=new Vector3()
      gripReach(pose,'left',pt,qPom,pommel.palm!,prefPole,solvedPole)
      if(rel)rel.pole=solvedPole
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

// Hit 2: Meridian-style explosive rightward lunge swipe (86 frames, cancel at 44).
// Modeled directly on Meridian's slashStudy (4-angle reference):
// - f=0..16: starts right-foot-forward (matching Hit 1's finish!), drops low and pulls the
//   sword UP across the left shoulder/ear with the blade laid back diagonally over the back.
// - f=16..24: explosive 1.80 m airborne lunge pushing off the right foot, left knee driving
//   high forward while holding the high-left coil through the air.
// - f=24..27: left foot slams down forward as the right arm whips DOWN & LOW past the left
//   knee, slicing horizontally rightward across the front target plane.
// - f=28..48: rising Meridian high-right follow-through with right arm extended high behind
//   the right shoulder and left arm tucked compactly across the chest.
// - f=48..86: wide Meridian drop-arc down to the right flank and athletic recovery.
type SwipeState={pole?:Vector3,rearToe?:[number,number]}
function slashSwipe({pose,f,c,pumps,body,joint,hand,foot}:Frame,state?:SwipeState,toeLocal?:readonly [number,number,number]){
  const lift=pumps?.062:0
  // Big Meridian forward lunge: 1.80 m total travel with airborne launch f=16..24!
  const rootZ=c([0,0,0],[12,.14,.02],[18,.62,.10],[23,1.28,.12],[29,1.80,0],[60,1.80,0],[78,1.82,0],[86,1.82,0])
  pose.translations[2]=rootZ
  const pelX=c([0,.04,0],[12,.09,0],[20,.02,-.02],[28,-.06,0],[40,-.07,0],[56,-.05,0],[76,0,0],[86,0,0])
  const pelY=c([0,.68,0],[12,.66,0],[17,.80,.04],[21,.92,0],[25,.74,-.04],[29,.65,-.01],[40,.64,0],[56,.70,.005],[70,.86,.024],[80,.94,0],[86,.94,0])
  const pelZ=c([0,.06,0],[12,.02,0],[21,.08,.02],[29,.12,0],[40,.13,0],[56,.10,0],[78,-.02,0],[86,-.02,0])
  body(pelX,pelY,pelZ)

  // Staggered Meridian torso coil (+76 deg left windup -> aggressive forward pitch -> -72 deg right finish):
  joint('pelvis',
    c([0,20,0],[12,24,0],[20,26,0],[26,24,0],[32,22,0],[46,20,0],[60,15,0],[78,3,0],[86,2,0]),
    c([0,30,0],[14,34,0],[20,22,-4],[25,-6,-10],[30,-28,0],[46,-28,0],[60,-20,0],[78,-6,0],[86,-6,0]),
    c([0,-4,0],[14,-6,0],[22,-2,0],[30,6,0],[56,5,0],[78,0,0],[86,0,0]))
  joint('spine',
    c([0,14,0],[13,16,0],[21,18,0],[27,16,0],[33,14,0],[47,13,0],[61,10,0],[79,3,0],[86,3,0]),
    c([0,18,0],[15,20,0],[21,12,-4],[26,-4,-8],[31,-20,0],[47,-20,0],[61,-14,0],[79,-3,0],[86,-3,0]),
    c([0,-3,0],[15,-4,0],[23,-1,0],[31,4,0],[57,3,0],[79,0,0],[86,0,0]))
  joint('chest',
    c([0,12,0],[14,14,0],[22,14,0],[28,12,0],[34,12,0],[48,11,0],[62,8,0],[80,3,0],[86,3,0]),
    c([0,22,0],[16,24,0],[22,14,-4],[27,-4,-8],[32,-24,0],[48,-24,0],[62,-16,0],[80,-4,0],[86,-4,0]),
    c([0,-3,0],[16,-4,0],[24,-1,0],[32,4,0],[58,3,0],[80,0,0],[86,0,0]))
  joint('neck',
    c([0,-18,0],[14,-20,0],[22,-20,0],[32,-16,0],[58,-14,0],[80,-3,0],[86,-3,0]),
    c([0,-32,0],[15,-34,0],[22,-18,0],[32,32,0],[58,24,0],[80,5,0],[86,5,0]))
  joint('head',
    c([0,-16,0],[15,-18,0],[23,-18,0],[33,-14,0],[59,-12,0],[81,-2,0],[86,-2,0]),
    c([0,-30,0],[16,-32,0],[23,-16,0],[33,30,0],[59,22,0],[81,6,0],[86,6,0]))

  // Meridian shoulder throw: right clavicle drives forward-up across left chest on coil,
  // then whips up & back-right into the high-right follow-through!
  joint('rightClavicle',
    c([0,-2,0],[14,-4,0],[24,4,0],[32,-10,0],[48,-8,0],[62,-2,0],[80,0,0],[86,0,0]),
    c([0,22,0],[14,24,0],[24,8,-6],[32,-22,0],[48,-20,0],[62,-10,0],[80,-3,0],[86,-3,0]),
    c([0,8,0],[14,10,0],[24,2,0],[32,-14,0],[48,-12,0],[62,-4,0],[80,2,0],[86,2,0]))
  joint('leftClavicle',
    c([0,4,0],[14,4,0],[26,6,0],[48,4,0],[80,0,0],[86,0,0]),
    c([0,12,0],[14,14,0],[26,18,0],[48,14,0],[80,-4,0],[86,-4,0]),
    c([0,-4,0],[14,-4,0],[26,-8,0],[48,-6,0],[80,-2,0],[86,-2,0]))

  // Meridian alternating lunge footwork:
  // - Right foot starts FORWARD (z=0.26, matching Hit 1's finish!), pushes off into airborne
  //   leap at f=16..20, then plants cleanly behind on lifted toes at z=1.38 (f=28..60, pinned
  //   rightToe XZ!), gathering to z=1.74 at f=74 before left settles.
  const rFootX=c([0,-.19,0],[15,-.20,0],[28,-.20,0],[60,-.20,0],[74,-.15,0],[86,-.15,0])
  const rFootY=c([0,0,0],[16,0,0],[21,.16,.02],[25,.10,-.03],[28,0,-.02,0],[60,0,0],[67,.07,0],[74,0,-.02,0],[86,0,0])
  const rFootZ=c([0,.26,0],[16,.26,0],[22,.82,.12],[28,1.38,0],[60,1.38,0],[74,1.74,0],[86,1.74,0])
  const rFootYaw=c([0,-4,0],[16,-6,0],[28,-16,0],[60,-16,0],[74,-10,0],[86,-10,0])
  const rFootPitch=c([0,0,0],[16,10,0],[21,30,0],[28,26,0],[60,26,0],[67,14,0],[74,0,0],[86,0,0])
  const rFootCurl=c([0,0,0],[16,6,0],[21,15,0],[28,15,0],[60,15,0],[67,8,0],[74,0,0],[86,0,0])
  const rFootPlant=f<=16||f>=28&&f<=60||f>=74
  foot('right',rFootX,rFootY,rFootZ,rFootYaw,rFootPitch,rFootCurl,rFootPlant)
  if(state&&toeLocal&&f>=28&&f<=60){
    const ra=pose.skeleton.index('rightAnkle')
    const toeWorld=()=>{
      const w=forwardKinematics(pose)
      const q=new Quaternion().fromArray(w.rotations,4*ra)
      return new Vector3(...toeLocal).applyQuaternion(q).add(new Vector3().fromArray(w.translations,3*ra))
    }
    if(Math.abs(f-28)<1e-4){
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

  // Left foot starts loaded behind (z=-0.26), launches into Meridian's high-knee airborne lunge
  // at f=14..24 (y peak = 0.26 m!), slams flat forward at z=2.16 (f=25..76), then settles to z=1.90.
  foot('left',
    c([0,.19,0],[14,.19,0],[20,.20,0],[25,.22,0],[76,.22,0],[84,.15,0],[86,.15,0]),
    c([0,0,0],[13,0,0,.02],[19,.26,0],[25,0,-.06,0],[76,0,0],[80,.04,0],[84,0,-.01,0],[86,0,0]),
    c([0,-.26,0],[13,-.26,0],[20,1.08,.26],[25,2.16,.04,0],[76,2.16,0],[84,1.90,0],[86,1.90,0]),
    c([0,8,0],[14,8,0],[25,12,0],[76,12,0],[84,8,0],[86,8,0]),
    c([0,14,0],[14,16,0],[18,24,0],[22,-10,0],[25,0,0],[76,0,0],[80,6,0],[84,0,0],[86,0,0]),
    c([0,8,0],[14,10,0],[21,-4,0],[25,0,0],[76,0,0],[80,4,0],[84,0,0],[86,0,0]),
    f<=13||f>=25&&f<=76||f>=84)

  // Meridian compact left arm: trails low-back during windup coil (00:00.400), then tucks
  // tightly across the lower chest/sternum during the cut & high-right follow-through (00:00.900),
  // then relaxes back to idle carry.
  joint('leftShoulder',
    c([0,18,0],[14,24,0],[22,-18,-4],[28,-38,0],[48,-36,0],[66,-14,2],[80,4,0],[86,4,0]),
    c([0,8,0],[14,12,0],[22,-16,-4],[28,-34,0],[48,-32,0],[66,-10,2],[80,6,0],[86,6,0]),
    c([0,14,0],[14,18,0],[22,12,0],[28,10,0],[48,10,0],[66,10,0],[80,8,0],[86,8,0]))
  joint('leftElbow',
    c([0,-48,0],[14,-56,0],[22,-84,-4],[28,-98,0],[48,-96,0],[66,-56,3],[80,-22,0],[86,-20,0]))
  joint('leftWrist',
    c([0,0,0],[28,10,0],[48,8,0],[74,0,0],[86,0,0]),
    c([0,0,0],[28,-14,0],[48,-12,0],[74,0,0],[86,0,0]),
    0)

  // Neutral right-arm recovery target (katanaCarry) for blending smoothly out of the wide drop.
  joint('rightShoulder',6,-8,-11)
  joint('rightElbow',-32)
  joint('rightWrist',10,-16,6)
  applyJointLimits(pose)

  // Exact Meridian 4-beat right-arm trajectory solved via limit-aware gripReach:
  // 1. f=0..18: COIL high near left shoulder/ear (+0.26 X, 1.24 Y), blade laid diagonally back-right!
  // 2. f=24..26: LOW FRONT CUT past the left knee (-0.14 X, 0.66 Y, +0.58 Z), blade slicing flat right!
  // 3. f=30..48: HIGH-RIGHT EXTENDED FINISH (-0.64 X, 1.40 Y, -0.38 Z), blade high right-and-back!
  // 4. f=52..66: WIDE MERIDIAN DROP-ARC (-0.54 X, 0.90 Y, -0.20 Z) -> blend smoothly into carry f=66..86!
  const rs=pose.skeleton.index('rightShoulder'),re=pose.skeleton.index('rightElbow'),rw=pose.skeleton.index('rightWrist')
  const rBones=[rs,re,rw] as const
  const carryBlend=c([0,0,0],[64,0,0],[74,.55,.05],[84,1,0],[86,1,0])
  if(carryBlend<.999){
    const restR=rBones.map(b=>new Quaternion().fromArray(pose.rotations,4*b))
    const hx=c([0,.26,0],[16,.28,0],[21,.16,-.04],[25,-.14,-.08],[30,-.62,-.04],[34,-.66,0],[48,-.64,0],[58,-.56,.01],[66,-.44,.02],[86,-.30,0])
    const hy=c([0,1.20,0],[16,1.24,0],[21,1.06,-.06],[25,.66,-.04],[30,1.34,.06],[34,1.42,0],[48,1.38,-.01],[58,.96,-.04],[66,.86,0],[86,.86,0])+lift
    const hz=rootZ+c([0,.14,0],[16,.16,0],[21,.34,.06],[25,.58,0],[30,-.28,-.06],[34,-.38,0],[48,-.36,0],[58,-.24,.02],[66,.08,.03],[86,.22,0])
    const bdx=c([0,-.80,0],[16,-.82,0],[21,-.55,.06],[25,-.78,-.04],[30,-.86,0],[48,-.86,0],[58,-.88,0],[66,-.52,.04],[86,-.28,0])
    const bdy=c([0,.44,0],[16,.42,0],[21,.32,-.06],[25,-.02,-.02],[30,.28,.02],[48,.24,0],[58,-.18,-.03],[66,-.34,0],[86,-.42,0])
    const bdz=c([0,-.40,0],[16,-.38,0],[21,.68,.12],[25,.62,-.04],[30,-.42,-.06],[48,-.44,0],[58,-.44,0],[66,.78,.08],[86,.86,0])
    const ehx=c([0,.0,0],[16,.0,0],[25,-.35,0],[34,-.25,0],[58,.0,0],[86,.10,0])
    const ehy=c([0,-1.0,0],[16,-1.0,0],[25,.35,0],[34,-.85,0],[58,1.0,0],[86,.95,0])
    const ehz=c([0,.0,0],[16,.0,0],[25,-.85,0],[34,.45,0],[58,.0,0],[86,.30,0])
    const bq=bladeBasis(new Vector3(bdx,bdy,bdz),new Vector3(ehx,ehy,ehz))
    const qWrist=bq.clone().multiply(grip.katana.clone().invert())
    const guide=new Vector3(
      c([0,-.10,0],[16,-.10,0],[25,-.75,0],[34,-.55,0],[58,-.65,0],[86,-.45,0]),
      c([0,-.60,0],[16,-.60,0],[25,-.55,0],[34,-.80,0],[58,-.70,0],[86,-.85,0]),
      c([0,.80,0],[16,.80,0],[25,-.35,0],[34,-.25,0],[58,-.30,0],[86,-.25,0])
    ).normalize()
    const pref=state?.pole?state.pole.clone().lerp(guide,.40).normalize():guide
    const outP=new Vector3()
    gripReach(pose,'right',new Vector3(hx,hy,hz),qWrist,palm,pref,outP)
    if(state)state.pole=outP
    if(carryBlend>.001){
      rBones.forEach((b,k)=>{
        const solved=new Quaternion().fromArray(pose.rotations,4*b)
        if(solved.dot(restR[k])<0)restR[k].set(-restR[k].x,-restR[k].y,-restR[k].z,-restR[k].w)
        solved.slerp(restR[k],carryBlend).toArray(pose.rotations,4*b)
      })
    }
  }

  hand('right',[0,84,0],[16,86,0],[26,88,0],[56,84,0],[80,80,0],[86,80,0])
  hand('left',[0,48,0],[16,56,0],[28,72,0],[52,66,0],[74,18,0],[86,18,0])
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
    take('katanaSlash2',86,s=>slashSwipe(s,swipeState,rig.toe),{cancel:44}),
    take('carbineAimNeutral',2,s=>carbine(s,0)),take('carbineAimUp',2,s=>carbine(s,35)),
    take('carbineAimDown',2,s=>carbine(s,-35)),
    take('carbineRecoil',14,s=>carbine(s,0),{end:14})
  ]
}
