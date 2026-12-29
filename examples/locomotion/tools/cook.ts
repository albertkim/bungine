/// <reference types="node" />
import {createHash} from 'node:crypto'
import {mkdirSync,readFileSync,writeFileSync} from 'node:fs'
import {gunzipSync} from 'node:zlib'
import {assertClipAudit,auditClips,clipFromPoses,formatClipAudit,type SomaSource,type SomaTake} from '../../../pipeline/animation-clips/src/index.ts'
import {cookMotionPack} from '../../../pipeline/motion-database/src/index.ts'
import {createRig} from '../rig.ts'
import {gaits,type Take} from '../library.ts'
import {traversal} from './traversal.ts'
import {profile} from './transfer.ts'

const directory=new URL('../../../public/locomotion/',import.meta.url)
const bytes=readFileSync(new URL('source.json.gz',import.meta.url))
const source:SomaSource=JSON.parse(gunzipSync(bytes).toString())
if(source.version!==3)throw Error('Expected a traced MotionBricks source')
const sourceSha256=createHash('sha256').update(bytes).digest('hex')
const positions=['pelvis','leftAnkle','rightAnkle','leftWrist','rightWrist']

// Transitions use their destination gait, stops use the incoming gait.
function describe(name:string,{first,last,path}:SomaTake):Omit<Take,'clip'|'loop'>{
  const action=(['turn','start','stop','cut','pivot'] as const).find(prefix=>name.startsWith(prefix))
  const label=name.split('To').at(-1)!.toLowerCase()
  const gait=action==='turn'?'idle':gaits.find(g=>label.includes(g))
  if(!gait)throw Error('Missing gait for '+name)
  const family=action??(name.includes('To')?'transition':name.includes('Arc')?'arc':gait)
  let distance=0
  for(let i=first+1;i<=last;i++)distance+=Math.hypot(path[i][0]-path[i-1][0],path[i][1]-path[i-1][1])
  const angle=path[last][2]-path[first][2],speed=distance*source.fps/(last-first)
  return {family,gait,lead:name.includes('Right')?-1:1,angle,speed,offset:0}
}

const packs=(['male','female'] as const).map(kind=>{
  const rig=createRig(kind),{skeleton}=rig
  const {transfer,ground,profile:profileName}=profile(rig,kind)
  const provenance={sourceSha256,model:source.model,profile:profileName}
  const entries=Object.entries(source.takes).map(([name,take])=>{
    const clip=clipFromPoses(skeleton,name,transfer(source,take),source.fps,{ground})
    return {clip,loop:take.loop,metadata:{...describe(name,take),provenance}}
  })
  // Keep constrained limbs in FP32. Snorm16 rounding can push a joint past its limit.
  const quantizeRotations=new Set(skeleton.names.filter(n=>!/(Ankle|Toe|Hip|Knee|Elbow|Shoulder|Wrist|Clavicle)$/.test(n)))
  const {pack,database,clips,size}=cookMotionPack(skeleton,[...entries,...traversal(rig)],{
    root:'root',positions,velocities:positions,curves:skeleton.curves,horizons:[.2,.4,.6],facing:true
  },{rate:source.fps,quantizeRotations,searchable:entry=>entry.metadata.family!=='traversal'})
  const actions=clips.slice(entries.length).map(clip=>({clip,loop:false}))
  const decoded=clips.slice(0,entries.length).map(clip=>({clip,loop:source.takes[clip.name].loop}))
  const contacts=ground.feet
  const reports=auditClips({
    skeleton,root:'root',contacts,fps:source.fps,torso:{pelvis:'pelvis',neck:'neck'},
    posture:{pelvis:'pelvis',knees:['leftKnee','rightKnee']}
  },decoded)
  console.log(kind,clips.length,'takes,',pack.length,'bytes,',size,'motion rows,',database.length,'bytes')
  console.log(formatClipAudit(reports))
  assertClipAudit(reports,{violations:0,penetrationMm:0,driftMm:2,rejectDuplicates:true})
  assertClipAudit(reports.filter(r=>!source.takes[r.name].allowAirborne),{maxAirborneFrames:0})
  for(const factor of [2,4,8]){
    const fps=source.fps*factor
    const samples=auditClips({skeleton,root:'root',contacts,fps},decoded)
    assertClipAudit(samples,{penetrationMm:0,violations:0})
    console.log(kind,fps,'Hz checked',samples.length,'takes')
  }
  // A ledge and a ballistic arc have different support surfaces from
  // level locomotion. Audit decoded articulation on the full authoring grid.
  const traversalReports=auditClips({skeleton,root:'root',contacts,fps:240},actions)
  assertClipAudit(traversalReports,{violations:0})
  for(const r of traversalReports)console.log(kind,r.name,r.frames,'samples, limits',r.violations)
  return {kind,pack,database}
})

mkdirSync(directory,{recursive:true})
for(const {kind,pack,database} of packs){
  writeFileSync(new URL(kind+'.bin',directory),pack)
  writeFileSync(new URL(kind+'.bmm',directory),database)
}
