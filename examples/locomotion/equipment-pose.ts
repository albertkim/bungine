import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {blend,copyPose,createPose,forwardKinematics,type Pose,type Vec3} from '@bungine/renderer/animation'
import {createInteraction,type InteractionTransform} from '@bungine/renderer/animation/interactions'
import type {Weapon} from './equipment.ts'
import type {ObserveReach} from './posture.ts'
import {rig,fingers} from './rig.ts'

const initial=createPose(rig),mix=MathUtils.lerp,ease=MathUtils.smoothstep
const model=createPose(rig),angles=new Euler(),q=new Quaternion(),r=new Quaternion(),point=new Vector3()
const right=createInteraction(rig,['RightArm','RightForeArm','RightHand'])
const left=createInteraction(rig,['LeftArm','LeftForeArm','LeftHand'])
const half=Math.PI/2
function turn(x:number,y:number,z=0){
  return q.setFromEuler(angles.set(x,y,z,'YXZ'))
}

// The hand's local +Z points toward the thumb. Match it to the handle axis.
function handle(side:number,tilt:number,yaw:number){
  r.copy(turn(-tilt,yaw))
  return r.multiply(turn(-half,-side*half)).toArray()
}
const rightPalm:Vec3=[-.083,-.035,0],leftPalm:Vec3=[.083,-.035,0]

export function equipPose(pose:Pose,kind:Weapon,aim:number,pitch:number,grip:number,
  rack:InteractionTransform|undefined,observe?:ObserveReach,dockWeight=1,stance=0,cover=0,clearance=0):InteractionTransform{
  const rifle=kind==='rifle',pistol=kind==='pistol',sabre=kind==='sabre'
  if(rack&&!grip)return rack
  copyPose(pose,initial)
  const dock=rack?dockWeight:0
  const yaw=mix(sabre?mix(.11,.66,aim):rifle?-.25:pistol?-.04:.14,.16,dock)
  const lean=mix(mix(.08+.15*cover,.19+.22*cover,aim),.32,dock)
  const support=sabre?0:pistol?ease(1-dock,.15,.85):1
  const guide=kind==='longsword'?ease(dock,.22,.88):0
  const rotations=pose.rotations
  function set(name:string,x:number,y:number,z=0){
    turn(x,y,z).toArray(rotations,4*rig.index(name))
  }
  function add(name:string,x:number,y:number){
    const i=4*rig.index(name)
    r.fromArray(rotations,i).multiply(turn(x,y)).toArray(rotations,i)
  }
  for(const joint of ['Spine1','Spine2','Chest'])add(joint,lean/3,yaw/3)

  // Shoulder blades follow the tuck and the lift clear of the rack.
  const tuck=cover*(1-aim),raise=sabre?clearance*(1-dock)*(1-aim):0
  set('RightShoulder',0,mix(.12,.27,aim+dock)+.086*tuck-.054*raise,-.02-.065*tuck-.055*raise)
  if(support)set('LeftShoulder',0,mix(-.24,-.44,aim+dock)-.107*tuck,.02+.071*tuck)

  forwardKinematics(pose,model)
  // Share the correction through the neck, including when the crouch folds the torso.
  r.fromArray(model.rotations,4*rig.index('Chest')).invert().multiply(turn(mix(mix(.09+.14*cover,pitch,aim),.49,dock),0))
  q.identity().slerp(r,1/3)
  for(const joint of ['Neck1','Neck2','Head'])q.toArray(rotations,4*rig.index(joint))

  const neck=point.fromArray(model.translations,3*rig.index('Neck1'))
  function held(x:number,y:number,z:number,tilt:number,pan:number):InteractionTransform{
    return {position:[neck.x+x,neck.y+y,neck.z+z],rotation:turn(tilt,pan).toArray()}
  }
  function between(a:InteractionTransform,b:InteractionTransform,t:number,lift:number):InteractionTransform{
    const [x,y,z]=a.position,[u,v,w]=b.position
    return {position:[mix(x,u,t),mix(y,v,t)+lift,mix(z,w,t)],
      rotation:r.fromArray(a.rotation).slerp(q.fromArray(b.rotation),t).toArray()}
  }
  const rest=rifle?between(held(-.09,-.328+.17*clearance,.26-.032*(1-stance),.77-.62*clearance,.46),held(-.12,-.183,.19,.82,.53),cover,0):
    pistol?held(-.02,-.49+.31*clearance,.367-.036*(1-stance),.81-.62*clearance,0):sabre?held(-.325,-.605+.22*clearance,.096,2.03-.9*clearance,-.28):held(-.069,-.514+.18*clearance,.287-.016*clearance,1.94-.78*clearance,-.58)
  const raised=rifle?held(-.177,.005-.29*Math.sin(pitch),.07+(.29-.018*(1-stance))*Math.cos(pitch),pitch,0):
    pistol?held(-.012,.065-.55*Math.sin(pitch),.055+(.55-.059*(1-stance))*Math.cos(pitch),pitch,0):
    sabre?held(-.13,-.316,.636,1.04,-.14):held(-.025,-.25,.45,.78,.06)
  // Lift out of the cradle before turning the tip toward the course.
  const prop=dock&&rack?between(rest,rack,dock,.17*Math.sin(Math.PI*dock)):
    between(rest,raised,aim,(.045+.115*cover)*Math.sin(Math.PI*aim))
  function socket(held:InteractionTransform['rotation'],yaw:number){
    if(!rack||!dock)return held
    const world=r.fromArray(rest.rotation).multiply(q.fromArray(held)).slerp(turn(0,yaw),dock)
    return q.fromArray(prop.rotation).invert().multiply(world).toArray()
  }
  // Seed the elbow bend in its local flexion plane before solving to the socket.
  set('RightArm',0,.22,1.34)
  set('RightForeArm',mix(rifle||pistol?-.54:sabre?-1.13:mix(-1.43,-1.13,aim),1.23,dock),1.2)
  const rightGrip=socket(rifle?handle(-1,.48,mix(.17,.4,aim)):pistol?handle(-1,.18,.33):
    sabre?handle(-1,.64,.33):handle(-1,mix(.53,.51,aim),mix(.95,.59,aim)),half+(pistol?.33:.12))
  const main=right.solve(pose,prop,{position:[0,0,0],rotation:rightGrip,palm:rightPalm},
    {pole:[mix(-.81,-.42,dock),mix(.87,.36,dock),-.19],limits:true})
  if(grip===1)observe?.('RightHand',main)
  function layerArm(weight:number){
    for(const bone of ['LeftShoulder','LeftArm','LeftForeArm','LeftHand']){
      const k=4*rig.index(bone)
      q.fromArray(initial.rotations,k).slerp(r.fromArray(rotations,k),weight).toArray(rotations,k)
    }
  }
  if(sabre&&aim){
    set('LeftShoulder',0,.07,-.17)
    set('LeftArm',.18,.48,-.78)
    set('LeftForeArm',-.32,-.39)
    set('LeftHand',.04,-.05,-.08)
    layerArm(aim)
  }
  if(support){
    set('LeftArm',0,-.22,-1.34)
    set('LeftForeArm',mix(rifle||pistol?-.67:mix(-1.26,-.67,aim),1.34,dock),-1.2)
    const position:Vec3=rifle?[0,.055,.27-.07*aim]:pistol?[.033,-.025,.018]:[-.1*guide,mix(-.125,.285,guide),-.047*guide]
    const rotation=socket(rifle?handle(1,.23,mix(-.74,-.47,aim)):pistol?handle(1,.18,-.34):
      handle(1,mix(.83,.44,aim),mix(-1.47,-.65,aim)),-half-.27)
    const second=left.solve(pose,prop,{position,rotation,palm:leftPalm},
      {pole:[.53+(rifle?.47:0)*cover*(1-aim),.43,-.14],limits:true})
    if(guide){
      const i=4*rig.index('LeftHand')
      q.fromArray(rotations,i).slerp(r.identity(),.3*Math.sin(Math.PI*guide)).toArray(rotations,i)
    }
    if(support<1)layerArm(support)
    if(grip===1&&!guide&&support===1)observe?.('LeftHand',second)
  }
  fingers(pose,ease(grip,.65,1),.85*guide+.63*(1-support),'Left')
  if(sabre||kind==='longsword'){
    set('RightThumb1',.65,.54,.56)
    set('RightThumb2',0,0,1.04)
    set('RightThumb3',0,0,.78)
    if(!sabre){
      set('LeftThumb1',.65*(1-guide),-.54,-.56*(1-guide))
      set('LeftThumb2',0,0,-1.04*(1-guide))
      set('LeftThumb3',0,0,-.78*(1-guide))
    }
  }
  if(grip<1)blend(initial,pose,grip,pose)
  return prop
}
