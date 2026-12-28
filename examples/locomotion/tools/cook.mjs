// node examples/locomotion/tools/cook.mjs <folder containing the original SOMA takes>
import {readKimodo,extractStride,leftStrike,transition} from './kimodo.mjs'
import {mkdirSync,writeFileSync,readFileSync} from 'node:fs'
import {dirname,join,resolve} from 'node:path'
import {fileURLToPath} from 'node:url'
import {loadClipPack} from '@bungine/renderer/animation/clips'
import {analyzeClip} from '@bungine/renderer/animation/diagnostics'
import {heelsTakes,performanceLoops} from './foundations.mjs'
import {walkSpeed} from '../motor.ts'
import {gaits,captures} from '../gaits.ts'
import {importGait} from './import-gait.mjs'
import {createPose,forwardKinematics} from '@bungine/renderer/animation'
import {MathUtils,Quaternion,Vector3} from 'three'
import {buildClipPack,mirrorClip} from '../../../pipeline/animation-clips/src/index.ts'
import {buildMotionDatabase} from '../../../pipeline/motion-database/src/index.ts'
import {loadMotionDatabase} from '@bungine/renderer/animation/matching'
import {rig,schema} from '../rig.ts'
import {isLoop,unpack} from '../library.ts'

const source=process.argv[2]
const target=new URL('../../../public/locomotion/',import.meta.url)
mkdirSync(target,{recursive:true})
// Keep the braking crouch while limiting backward lean from hips to neck.
function limitLean(take){
  const pose=createPose(rig),axis=new Vector3(1,0,0)
  const spine=rig.index('Spine1'),neck=rig.index('Neck1')
  for(let i=0;i<take.frames;i++){
    const row=take.rotations.subarray(i*120,i*120+120)
    pose.rotations.set(row)
    const world=forwardKinematics(pose)
    const point=j=>new Vector3().fromArray(world.translations,3*j)
    const torso=point(neck).sub(point(0))
    const lean=Math.atan2(-torso.z,torso.y)
    // Ease in over one degree. The hips-to-spine segment stays fixed.
    const excess=lean-MathUtils.degToRad(5)
    const correction=excess*MathUtils.smoothstep(excess,0,MathUtils.degToRad(1))
    if(!correction)continue
    const parent=new Quaternion().fromArray(row)
    const localAxis=axis.clone().applyQuaternion(parent.invert())
    const delta=new Quaternion().setFromAxisAngle(localAxis,correction)
    delta.multiply(new Quaternion().fromArray(row,4*spine)).toArray(row,4*spine)
  }
}

// Clean up the capture on the runner's shorter arms. Preserve the swing
// timing and elbow plane, opening each elbow as it travels behind the ribs.
function cleanLimbs(take,standing=false,flight=false){
  const pose=createPose(rig)
  for(let i=0;i<take.frames;i++){
    const row=take.rotations.subarray(i*120,(i+1)*120)
    pose.rotations.set(row)
    const model=forwardKinematics(pose)
    const point=j=>new Vector3().fromArray(model.translations,3*j)
    function turn(j,axis,angle){
      const parent=new Quaternion().fromArray(model.rotations,4*rig.parents[j])
      const change=new Quaternion().setFromAxisAngle(axis.applyQuaternion(parent.invert()),angle)
      change.multiply(new Quaternion().fromArray(row,4*j)).toArray(row,4*j)
    }
    for(const arm of [11,17]){
      const upper=point(arm+1).sub(point(arm)),lower=point(arm+2).sub(point(arm+1))
      const bend=upper.angleTo(lower)
      const back=MathUtils.smoothstep(-upper.z,0,.27)
      const load=standing?Math.exp(-((i-4)**2)/5):0
      const drive=standing?Math.exp(-((i-9)**2)/10):0
      const target=standing?(.32*load+.48*drive):flight?Math.max(0,bend-2.35):Math.max(0,bend-1.78+.47*back)*.84
      const axis=lower.clone().cross(upper).normalize()
      turn(arm+1,axis,Math.min(bend*.65,target))
      if(standing){
        turn(arm,new Vector3(1,0,0),.55*load-.26*drive)
      }
    }
    // Overfolded recovery knees put the calf inside the thigh. Ease into
    // the flexion limit before full tuck, leaving the support leg intact.
    for(const knee of [23,27]){
      const q=new Quaternion().fromArray(row,4*knee)
      const angle=2*Math.acos(Math.min(1,Math.abs(q.w)))
      if(angle>2.27){
        const limit=2.27+.3*(1-Math.exp(-(angle-2.27)/.3))
        q.slerp(new Quaternion(),1-limit/angle).toArray(row,4*knee)
      }
    }
  }
  return take
}

function processTakes(){
  const entries=[]
  const joints=rig.names.slice(0,30)
  const pairs={
    bones:joints.filter(n=>n.startsWith('Left')).map(n=>[n,n.replace('Left','Right')]),
    curves:[['leftPlant','rightPlant']]
  }
  function append(name,take,speed,angle=0,mirror=false,role='action'){
    const {frames,rotations,roots,contacts}=take
    const direction=new Quaternion().setFromAxisAngle(new Vector3(0,1,0),angle)
    const duration=(frames-1)/30*(speed?take.speed/speed:1)
    const times=Float64Array.from({length:frames},(_,i)=>i===frames-1?duration:i*duration/(frames-1))
    const tracks=[]
    function channel(name,path,width){
      const values=new Float32Array(frames*width)
      tracks.push({name,path,times,values})
      return values
    }
    const hips=channel('Hips','translation',3)
    const turns=joints.map(n=>channel(n,'rotation',4))
    const plants=rig.curves.map(n=>channel(n,'curve',1))
    for(let i=0;i<frames;i++){
      const root=new Vector3().fromArray(roots,i*3).applyQuaternion(direction)
      root.y+=.031
      root.toArray(hips,i*3)
      turns.forEach((values,joint)=>{
        const q=new Quaternion().fromArray(rotations,120*i+4*joint)
        if(!joint)q.premultiply(direction)
        q.toArray(values,i*4)
      })
      plants.forEach((values,foot)=>{
        const sample=d=>{
          const frame=take.loop?(i+d+frames-1)%(frames-1):MathUtils.clamp(i+d,0,frames-1)
          return contacts[frame*2+foot]
        }
        values[i]=.16*sample(-1)+.68*sample(0)+.16*sample(1)
      })
    }
    let clip={name,duration,tracks}
    if(mirror){
      const reflected=mirrorClip(rig,clip,pairs)
      // Keep the same channel order on both sides for reproducible clip signatures.
      clip.tracks=tracks.map(t=>reflected.tracks.find(r=>r.name===t.name&&r.path===t.path))
    }
    entries.push({clip,metadata:{role,x:(mirror?-1:1)*Math.sin(angle)*speed,z:Math.cos(angle)*speed}})
  }
  function take(id,minSeconds,maxSeconds){
    const stride=extractStride(readKimodo(join(source,id)),{minSeconds,maxSeconds})
    console.log(id,stride.start,stride.end,stride.speed.toFixed(2))
    return stride
  }

  for(const {name,take:id,seconds,speed,angle,mirror,clean} of captures){
    const stride=leftStrike(take(id,...seconds),mirror)
    append(name,clean?cleanLimbs(stride):stride,speed,angle,mirror,'gait')
  }
  // Remove the source centre-of-mass flight. The motor supplies gravity and
  // horizontal travel while the take retains the hips' movement around it.
  for(const [id,name,speed] of [['idle','Standing jump',0],['walk','Walking jump',1.6],
    ['jog','Running jump',3.15],['sprint','Sprint jump',5.55]]){
    const jump=cleanLimbs(readKimodo(join(source,'jump-pass',speed?'v2':'v3',id)),!speed,true)
    const land=speed?25:29
    const contacts=new Float32Array(2*jump.frames)
    for(let i=0;i<jump.frames;i++){
      const t=MathUtils.clamp(i-8,0,land-8)
      jump.roots[i*3+1]-=4.905*t*(land-8-t)/900
      jump.roots[i*3+2]-=i*speed/30
      if(!speed&&(i<=8||i>=land))contacts[2*i]=contacts[2*i+1]=1
      if(speed&&i>=Math.max(0,Math.round((speed-1)*1.4))&&i<=8)contacts[i*2]=1
      if(speed&&i>=land&&i<=land+Math.round(14/speed))contacts[i*2+1]=1
    }
    append(name,{...jump,contacts},0)
    if(speed)append(name+' R',{...jump,contacts},0,0,true)
  }
  for(const [name,id] of [['Jog stop','jog140'],['Sprint stop','sprint626'],['Start','start428']]){
    const clip=transition(readKimodo(join(source,'brake',id)))
    if(name.endsWith('stop'))limitLean(clip)
    cleanLimbs(clip)
    append(name+' L',clip,0)
    append(name+' R',clip,0,0,true)
  }
  return entries
}
const file=new URL('strides.bin',target)
// Rebuild only authored additions. Never discard the bundled captures or one-shots.
const entries=source?processTakes():loadClipPack(readFileSync(file),rig).filter(e=>!e.metadata.custom&&e.clip.name!=='Ready'&&e.clip.name!=='Walk')

const folder=dirname(fileURLToPath(new URL('../gaits.ts',import.meta.url)))
for(const gait of gaits){
  if(!gait.name.trim()||['Walk','Ready'].includes(gait.name)||entries.some(e=>e.clip.name===gait.name))throw Error('Missing or duplicate gait name: '+gait.name)
  const {clip,metadata}=await importGait({...gait,source:resolve(folder,gait.source)})
  const {x,z}=metadata
  const issues=analyzeClip(rig,clip,{loop:true,floor:0,placement:t=>({position:[x*t,0,z*t]}),
    contacts:['Left','Right'].map((side,i)=>({bone:side+'ToeBase',curve:rig.curves[i],offset:[0,-.03,.014]}))})
  const counts=Object.entries(Object.groupBy(issues,i=>i.kind)).map(([kind,list])=>list.length+' '+kind)
  console.log(clip.name,counts.join(', ')||'No diagnostic warnings')
  entries.push({clip,metadata:{role:'gait',custom:true,x,z}})
}
for(const [style,speed] of Object.entries(walkSpeed)){
  const takes=style==='heels'?heelsTakes(entries):entries
  const pack=buildClipPack(rig,[...performanceLoops(style,speed),...takes])
  const strides=unpack(pack).filter(isLoop)
  const database=buildMotionDatabase(rig,schema,strides.map(({clip,x,z})=>({
    clip,loop:true,travel:(_,h)=>({position:[x*h,0,z*h],facing:[0,1]})
  })),60)
  const db=loadMotionDatabase(database,rig,strides.map(s=>s.clip))
  console.log(style,db.size,'searchable frames')
  const stem=style==='athletic'?'strides':style
  writeFileSync(new URL(stem+'.bin',target),pack)
  writeFileSync(new URL(stem+'.bmm',target),database)
}
