import {runnerLimits} from './limits.ts'
import {createSkeleton,type BoneSpec,type Pose} from '@bungine/renderer/animation'
import type {MotionSchema} from '@bungine/renderer/animation/matching'

// Metres, Y up, Z forward. The first 30 channels follow the SOMA joint order.
// Local X runs along the arm in the bind pose. The fingers curl toward -Y.
export const sides=['Left','Right'] as const
export const digits=['Thumb','Index','Middle','Ring','Little'] as const
const joints:BoneSpec[]=[]
function joint(name:string,parent:number,x:number,y:number,z:number){
  return joints.push({name,parent,translation:[x,y,z]})-1
}
joint('Hips',-1,0,1.02,0)
joint('Spine1',0,0,.05,0)
joint('Spine2',1,0,.071,0)
joint('Chest',2,0,.076,-.008)
joint('Neck1',3,0,.263,-.006)
joint('Neck2',4,0,.077,.023)
joint('Head',5,0,.061,.02)
joint('Jaw',6,0,.005,.031)
joint('LeftEye',6,.032,.054,.076)
joint('RightEye',6,-.032,.054,.076)
for(const side of sides){
  const s=side==='Left'?1:-1
  const shoulder=joint(side+'Shoulder',3,s*.015,.232,.051)
  joint(side+'Arm',shoulder,s*.15,0,-.055)
  joint(side+'ForeArm',shoulder+1,s*.287,0,0)
  const hand=joint(side+'Hand',shoulder+2,s*.271,0,0)
  joint(side+'HandThumbEnd',hand,s*.123,-.032,.048)
  joint(side+'HandMiddleEnd',hand,s*.19,-.003,0)
}
for(const side of sides){
  const s=side==='Left'?1:-1
  const hip=joint(side+'Leg',0,s*.1,-.084,.026)
  joint(side+'Shin',hip,0,-.433,-.008)
  joint(side+'Foot',hip+1,0,-.422,-.035)
  joint(side+'ToeBase',hip+2,0,-.051,.133)
}
export const fingerLengths=[[.038,.032,.025],[.04,.026,.021],[.045,.029,.022],[.042,.028,.02],[.033,.021,.018]]
for(const side of sides){
  const s=side==='Left'?1:-1
  for(const [d,digit] of digits.entries()){
    let parent=side==='Left'?13:19
    for(let i=0;i<3;i++){
      const x=i?fingerLengths[d][i-1]:[.031,.094,.098,.094,.084][d]
      parent=joint(side+digit+(i+1),parent,s*x,!i&&!d?-.013:0,i?0:[.032,.029,.009,-.011,-.031][d])
    }
  }
}
export const rig=createSkeleton(joints,['leftPlant','rightPlant'],runnerLimits())
export const horizons=[.2,.4,.6]
export const schema:MotionSchema={
  positions:['LeftFoot','RightFoot','Hips'],velocities:['LeftFoot','RightFoot'],
  curves:rig.curves,horizons,facing:true
}
export function fingers(pose:Pose,grip:number,open=0,hand?:string){
  for(const side of sides){
    const s=side==='Left'?1:-1
    for(const [d,digit] of digits.entries())for(let i=0;i<3;i++){
      const a=-s*(d?[.19,.32,.18][i]+grip*[.94,1.02,.7][i]:[.4,.25,.15][i]+grip*.34)*.5*(hand===side||hand==='both'?1-open:1)
      const b=!d&&!i?-s*.42:0
      pose.rotations.set([Math.sin(b)*Math.sin(a),Math.sin(b)*Math.cos(a),Math.cos(b)*Math.sin(a),Math.cos(b)*Math.cos(a)],4*rig.index(side+digit+(i+1)))
    }
  }
}
