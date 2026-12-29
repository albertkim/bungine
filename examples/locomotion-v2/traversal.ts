import {Euler,Matrix4,MathUtils,Quaternion,Vector3} from 'three'
import {blend as blendPose,copyPose,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {createInteraction} from '@bungine/renderer/animation/interactions'
import {createMotionWarp} from '@bungine/renderer/animation/warping'
import {capsuleRadius,type probeLedge} from '../locomotion/course.ts'
import type {Take} from './library.ts'

const dt=1/60,up=new Vector3(0,1,0),pitchAxis=new Vector3(1,0,0)
const position=(pose:Pose,bone:number)=>new Vector3().fromArray(pose.translations,3*bone)
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)
export type Obstacle=NonNullable<ReturnType<typeof probeLedge>>

export function createCrossing(pose:Pose){
  const {skeleton}=pose
  const euler=new Euler(),joint=new Quaternion(),adjustment=new Quaternion()
  const armModel=createPose(skeleton),freeArm=createPose(skeleton)
  const hands=(['left','right'] as const).map(side=>({
    side,
    s:side==='left'?1:-1,clavicle:4*skeleton.index(side+'Clavicle'),
    solve:createInteraction(skeleton,[side+'Shoulder',side+'Elbow',side+'Wrist']).solve
  }))
  return (ledge:Obstacle,take:Take,x:number,y:number,z:number,yaw:number)=>{
    const vault=ledge.kind==='vault'
    const origin={x,y,z,yaw},[nx,,nz]=ledge.normal,[ex,top,ez]=ledge.edge
    const facing=yaw+wrap(Math.atan2(-nx,-nz)-yaw)
    const distance=vault?.82:.79
    function path(frame:number){
      const [,rise,travel]=take.bound.rootMotion('root',0,frame*dt).translation
      return {x:origin.x+travel*Math.sin(origin.yaw),y:origin.y+rise,z:origin.z+travel*Math.cos(origin.yaw),yaw:origin.yaw}
    }
    // Finish steering before loading the palm, then keep the lip fixed.
    const plant=vault?20:14
    // When already against the wall, make room for the knees on the
    // loading step, before the free shoe swings past the near corner.
    const gap=(x-ex)*nx+(z-ez)*nz
    const approach=MathUtils.lerp(10,plant,MathUtils.smoothstep(gap,capsuleRadius,distance))
    const entry=path(approach)
    const offset=Math.hypot(entry.x-x,entry.z-z)-distance
    const align=createMotionWarp(0,approach,entry,{x:ex-nx*offset,y:entry.y,z:ez-nz*offset,yaw:facing})
    const clearance=ledge.depth+capsuleRadius+.29
    const settle=vault?createMotionWarp(29,41,align(41,path(41)),
      {x:ex-nx*clearance,y:origin.y,z:ez-nz*clearance,yaw:facing}):undefined
    // Sweep the unloaded knee out around the lip before bringing the
    // trailing foot up. Keep the supporting leg and hand sockets independent.
    function clearLip(tick:number,target:Pose){
      if(vault)return
      const hip=4*skeleton.index('leftHip'),shoulder=4*skeleton.index('rightShoulder')
      const sweep=MathUtils.smoothstep(tick,48,60)*(1-MathUtils.smoothstep(tick,64,74))
      adjustment.setFromAxisAngle(up,.68*sweep)
      joint.fromArray(target.rotations,hip).premultiply(adjustment).toArray(target.rotations,hip)
      euler.setFromQuaternion(joint.fromArray(target.rotations,shoulder),'YXZ')
      if(euler.x>0){
        euler.x*=.48
        joint.setFromEuler(euler).toArray(target.rotations,shoulder)
      }
    }

    function support(tick:number,x:number,y:number,z:number,yaw:number,vy:number){
      const forward=(ex-x)*Math.sin(yaw)+(ez-z)*Math.cos(yaw)
      const across=(ex-x)*Math.cos(yaw)-(ez-z)*Math.sin(yaw)
      const prop={position:[across,top-y,forward],rotation:new Quaternion().setFromAxisAngle(up,facing-yaw).toArray()} as const
      for(const {s,clavicle,solve,side} of hands){
        if(vault&&s===1)continue
        // Release the right palm early as the right knee rises past the lip,
        // keeping the left hand supporting the mantle until the hips drive up.
        const contact=plant+(s===1?-1:0),release=vault?28:s===1?57:37
        const fade=vault||s===1?11:8
        const weight=MathUtils.smoothstep(tick,1,contact-2)*(1-MathUtils.smoothstep(tick,release,release+fade))
        if(!weight)continue
        copyPose(pose,freeArm)
        const load=weight*clamp((vy+.9)*.05,.1)
        joint.fromArray(pose.rotations,clavicle).multiply(adjustment.setFromEuler(euler.set(-.3*load,0,-s*load)))
          .toArray(pose.rotations,clavicle)
        const palm=new Quaternion().setFromEuler(euler.set(-Math.PI/2,0,s*Math.PI/2,'ZXY'))
        const reach=1-MathUtils.smoothstep(tick,contact-7,contact)
        const push=MathUtils.smoothstep(tick,release-1,release+9)
        const clearance=.14*reach+(vault?.24:.14)*push
        const width=vault||s===1?.28:.342,depth=(vault?.163:.095)-reach*.32
        const wrist=new Vector3(s*width,.047+clearance,depth-.07).applyQuaternion(new Quaternion(...prop.rotation)).add(new Vector3(...prop.position))
        forwardKinematics(pose,armModel)
        const upper=skeleton.index(side+'Shoulder'),mid=skeleton.index(side+'Elbow'),end=skeleton.index(side+'Wrist')
        const a=position(pose,mid),b=position(pose,end)
        const goal=wrist.sub(position(armModel,upper))
        const flex=Math.acos(MathUtils.clamp((goal.lengthSq()-a.lengthSq()-b.lengthSq()-2*a.x*b.x)/(2*a.y*b.y),-.86,.997))
        const elbow=new Quaternion().setFromAxisAngle(pitchAxis,-flex)
        const axis=a.clone().add(b.applyQuaternion(elbow))
        function plane(line:Vector3,hint:Vector3){
          const z=line.clone().normalize(),x=hint.clone().cross(z).normalize()
          return new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(x,z.clone().cross(x),z))
        }
        const pole=new Vector3(s*.54,-.27,-.55)
        const shoulder=new Quaternion().fromArray(armModel.rotations,clavicle).invert()
          .multiply(plane(goal,pole)).multiply(plane(axis,a).invert())
        shoulder.toArray(pose.rotations,4*upper)
        elbow.toArray(pose.rotations,4*mid)
        // Roll onto the fingertips when the forearm approaches vertical.
        // The wrist stops at its own range, so shift the socket by the
        // remaining projected finger length instead of forcing more flexion.
        const socket={position:[s*width,.036+clearance,depth],rotation:palm.toArray(),palm:[0,-.07,0]} as const
        solve(pose,prop,socket,{limits:true,softZone:.01})
        forwardKinematics(pose,armModel)
        const finger=new Vector3(0,-.165,0).applyQuaternion(joint.fromArray(armModel.rotations,4*end))
        const height=Math.max(.025,.017-finger.y*.60)+clearance
        solve(pose,prop,{position:[s*width-finger.x*.43,height,depth-finger.z*.43],rotation:palm.toArray()},
          {limits:true,softZone:.01})
        blendPose(freeArm,pose,weight,pose)
      }
    }
    return {vault,support,clearLip,advance(frame:number){
      const aligned=align(frame,path(frame))
      if(settle){
        const root=settle(frame,aligned)
        // Keep the far heel off the cap until the free foot has crossed.
        root.y+=.075*MathUtils.smoothstep(frame,10,18)*(1-MathUtils.smoothstep(frame,24,35))
        return root
      }
      // Leave room for the drive knee and shoe until both clear the wall.
      const space=.10*MathUtils.smoothstep(frame,10,19)*(1-MathUtils.smoothstep(frame,44,53))
      aligned.x+=nx*space
      aligned.z+=nz*space
      return aligned
    }}
  }

}
