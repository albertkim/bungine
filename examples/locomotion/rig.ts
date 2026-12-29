import {createSkeleton,type JointLimit,type BoneSpec,type Vec3} from '@bungine/renderer/animation'

export type Kind='male'|'female'

// Pitch about X, roll about Z, axial rotation about Y. The runtime uses
// axis cross along for its second swing axis, hence the reversed Z interval.
type Range=[number,number]
function joint([min,max]:Range,pitch:Range,[lo,hi]:Range):JointLimit{
  return {kind:'swingTwist',axis:[0,1,0],min,max,swing:{along:[1,0,0],u:pitch,v:[-hi,-lo]}}
}
function hinge(min:number,max:number):JointLimit{
  return {kind:'hinge',axis:[1,0,0],min,max}
}

// The ground frame is separate from the pelvis. Rest axes all align with
// the ground frame, including the pump's elevated ankle. +X is actor left.
export function createRig(kind:Kind){
  const pumps=kind==='female'
  const ankle=pumps?.156:.09,thigh=pumps?.455:.46,shin=pumps?.443:.44
  const heel:Vec3=[0,-ankle,pumps?-.017:-.059]
  const ball:Vec3=[0,-ankle,pumps?.127:.143]
  const toe:Vec3=[0,-ankle,pumps?.208:.218]
  const maxToeFlex=pumps?.24:1.22
  const bones:BoneSpec[]=[]
  function add(name:string,parent:number,limit:JointLimit,x:number,y:number,z=0){
    return bones.push({name,parent,limit,translation:[x,y,z]})-1
  }
  const root=add('root',-1,{kind:'free'},0,0)
  const pelvis=add('pelvis',root,joint([-.85,.85],[-.7,1],[-.65,.65]),0,ankle+thigh+shin)
  const spine=add('spine',pelvis,joint([-.52,.52],[-.4,.8],[-.44,.44]),0,.12)
  const chest=add('chest',spine,joint([-.61,.61],[-.44,.61],[-.44,.44]),0,pumps?.145:.16)
  const neck=add('neck',chest,joint([-.78,.78],[-.52,.52],[-.44,.44]),0,pumps?.215:.24)
  const head=add('head',neck,joint([-.7,.7],[-.61,.61],[-.35,.35]),0,.1,.012)
  add('jaw',head,hinge(0,.52),0,.013,.04)
  for(const side of ['left','right']){
    const sign=side==='left'?1:-1
    const outward=(lo:number,hi:number):Range=>sign>0?[lo,hi]:[-hi,-lo]
    add(side+'Eye',head,joint([-.7,.7],[-.6,.6],[0,0]),sign*.031,.078,.083)
    const hip=add(side+'Hip',pelvis,joint([-.87,.87],[-2.36,.61],outward(-.58,1.05)),sign*(pumps?.098:.093),0)
    const knee=add(side+'Knee',hip,hinge(0,2.66),0,-thigh)
    const foot=add(side+'Ankle',knee,joint([-.44,.44],pumps?[-.92,.61]:[-.61,1],[-.48,.48]),0,-shin)
    add(side+'Toe',foot,hinge(-maxToeFlex,.52),0,-ankle+.02,ball[2])
    const clavicle=add(side+'Clavicle',chest,joint([-.52,.52],[-.35,.35],outward(-.3,.61)),sign*.024,pumps?.166:.185)
    const shoulder=add(side+'Shoulder',clavicle,joint([-1.57,1.57],[-2.8,1.4],outward(-.7,2.8)),sign*(pumps?.151:.184),0)
    // Allow a small carrying angle and forearm roll alongside flexion.
    const elbow=add(side+'Elbow',shoulder,{kind:'swingTwist',axis:[-1,0,0],min:0,max:2.62,swing:.2},sign*.036,pumps?-.296:-.329)
    const wrist=add(side+'Wrist',elbow,joint([-1.4,1.4],[-.58,.58],[-1.22,1.22]),sign*.012,pumps?-.251:-.276)
    add(side+'Thumb',wrist,joint([-.8,.8],[-.7,.7],[-1,1]),-sign*.013,-.039,.036)
    for(const [i,finger] of ['Index','Middle','Ring','Little'].entries()){
      const base=add(side+finger,wrist,joint([-.2,.2],[-.35,.35],outward(-1.6,.44)),0,-.092+i*.002,.029-.019*i)
      add(side+finger+'Tip',base,{kind:'hinge',axis:[0,0,-sign],min:0,max:1.92},0,-.04)
    }
  }
  return {skeleton:createSkeleton(bones,['leftPlant','rightPlant']),heel,ball,toe,maxToeFlex,
    maxDorsiflexion:pumps?.085:.43}
}
