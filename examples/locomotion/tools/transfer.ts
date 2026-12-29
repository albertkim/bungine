import {Euler,Quaternion,Vector3} from 'three'
import {retargetSoma,somaGround,type SomaRigSpec,type SomaSource,type SomaTake,type SomaStyleProfile} from '../../../pipeline/animation-clips/src/index.ts'
import type {createRig,Kind} from '../rig.ts'

const sides=['left','right'] as const
const limb=(side:string)=>({
  clavicle:side+'Clavicle',shoulder:side+'Shoulder',elbow:side+'Elbow',wrist:side+'Wrist',
  hip:side+'Hip',knee:side+'Knee',ankle:side+'Ankle',toe:side+'Toe'
})
const bones={
  root:'root',pelvis:'pelvis',spine:'spine',chest:'chest',neck:'neck',head:'head',left:limb('left'),right:limb('right')
}

export function profile({skeleton,heel,ball,toe,maxToeFlex,maxDorsiflexion}:ReturnType<typeof createRig>,kind:Kind){
  const pumps=kind==='female'
  const spec:SomaRigSpec={
    skeleton,bones,contactCurves:['leftPlant','rightPlant'],handAxis:[0,-1,0],clavicleDrop:.105,
    footwear:{heel,ball,toe,maxToeFlex,maxDorsiflexion,rollScale:pumps?.60:1}
  }
  const shoe=pumps?'pumps':'trainers'
  const ground=somaGround(spec)
  function transfer(source:SomaSource,take:SomaTake,surface?:SomaStyleProfile['ground']){
    // Scale a ramp's run by the same leg ratio as its rise, including the padded laps.
    const leg=(side:string)=>['Knee','Ankle'].reduce((length,bone)=>
      length+new Vector3().fromArray(skeleton.rest.translations,3*skeleton.index(side+bone)).length(),0)
    const sourceLeg=(suffix:string)=>{
      const at=(bone:string)=>new Vector3(...source.rest[source.names.indexOf(bone+suffix)])
      return at('shin').distanceTo(at('thigh'))+at('foot').distanceTo(at('shin'))
    }
    const travelScale=surface?(leg('left')/sourceLeg('L')+leg('right')/sourceLeg('R'))/2:1
    return retargetSoma(source,take,spec,{
      ground:surface,travelScale,
      swingOffsets:take.cleanup?.swingOffsets?.[shoe],
      modifyPose(pose,{frame}){
        const a=Math.max(0,frame-4),b=Math.min(take.path.length-1,frame+4)
        const speed=source.fps*Math.hypot(take.path[b][0]-take.path[a][0],take.path[b][1]-take.path[a][1])/(b-a)
        const run=Math.max(0,Math.min(1,(speed-1.7)/1.15))
        const sprint=Math.max(0,Math.min(1,(speed-3.3)/1.85))
        const effort=run*.37+sprint*.63
        // Athletic carriage preserves the model's asymmetrical timing and arm swing.
        const offset=(name:string,pitch:number)=>{
          const j=4*skeleton.index(name)
          new Quaternion().fromArray(pose.rotations,j).multiply(new Quaternion().setFromEuler(new Euler(pitch,0,0)))
            .toArray(pose.rotations,j)
        }
        offset('spine',sprint*.066)
        offset('neck',-sprint*.054)
        const curl=(name:string,x:number,y:number,z:number)=>
          new Quaternion().setFromEuler(new Euler(x,y,z,'YXZ')).toArray(pose.rotations,4*skeleton.index(name))
        for(const side of sides){
          const s=side==='left'?1:-1
          const q=new Quaternion().fromArray(pose.rotations,4*skeleton.index(side+'Elbow'))
          const fold=Math.max(0,1.67-2*Math.atan2(Math.abs(q.x),Math.abs(q.w)))
          offset(side+'Elbow',-effort*.46*fold)
          // Bring the wrists closer on the broader male rig.
          if(!pumps){
            const shoulder=4*skeleton.index(side+'Shoulder')
            const drape=new Quaternion().setFromEuler(new Euler(0,0,-s*.048))
            drape.multiply(new Quaternion().fromArray(pose.rotations,shoulder)).toArray(pose.rotations,shoulder)
          }
          // Soften the sideways bend from SOMA's middle-finger landmark.
          const wrist=4*skeleton.index(side+'Wrist')
          const hand=new Quaternion().fromArray(pose.rotations,wrist)
          const angles=new Euler().setFromQuaternion(hand,'YXZ')
          angles.z*=.35
          hand.setFromEuler(angles).toArray(pose.rotations,wrist)
          curl(side+'Thumb',.13,-s*.16,-s*.16)
          for(const [j,finger] of ['Index','Middle','Ring','Little'].entries()){
            curl(side+finger,(j-1.5)*.035,0,-s*(.18+.045*j+.48*effort))
            curl(side+finger+'Tip',0,0,-s*(.24+.07*j+.64*effort))
          }
        }
      }
    })
  }
  return {transfer,ground,profile:'athletic-'+shoe}
}
