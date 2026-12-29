/// <reference types="node" />
import {createHash} from 'node:crypto'
import {mkdirSync,readFileSync,writeFileSync} from 'node:fs'
import {gunzipSync} from 'node:zlib'
import {assertClipAudit,auditClips,clipFromPoses,formatClipAudit,type SomaSource,type SomaTake} from '../../../pipeline/animation-clips/src/index.ts'
import {cookMotionPack} from '../../../pipeline/motion-database/src/index.ts'
import {Quaternion,Vector3} from 'three'
import {copyPose,createAnimator,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {createLimbSolver} from '@bungine/renderer/animation/ik'
import {applyJointLimits,inspectJointLimits} from '@bungine/renderer/animation/limits'
import {bindGround,type GroundConstraint} from '../../../pipeline/animation-clips/src/cook.ts'
import {createRig} from '../rig.ts'
import {gaits,type Take} from '../library.ts'
import {authorCombat} from './combat.ts'
import {traversal} from './traversal.ts'
import {profile} from './transfer.ts'

const directory=new URL('../../../public/locomotion/',import.meta.url)
const bytes=readFileSync(new URL('source.json.gz',import.meta.url))
const source:SomaSource=JSON.parse(gunzipSync(bytes).toString())
if(source.version!==3)throw Error('Expected a traced MotionBricks source')
const sourceSha256=createHash('sha256').update(bytes).digest('hex')
const slopeBytes=readFileSync(new URL('slopes.json.gz',import.meta.url))
const slopes:SomaSource=JSON.parse(gunzipSync(slopeBytes).toString())
if(slopes.version!==3||slopes.names.length!==30||slopes.fps!==source.fps)throw Error('Expected 30-joint SOMA v3 slopes')
const slopeSha256=createHash('sha256').update(slopeBytes).digest('hex')
const strafeBytes=readFileSync(new URL('strafe.json.gz',import.meta.url))
const strafe:SomaSource=JSON.parse(gunzipSync(strafeBytes).toString())
if(strafe.version!==3||strafe.names.length!==30||strafe.fps!==source.fps)throw Error('Expected 30-joint SOMA v3 backpedals')
const strafeSha256=createHash('sha256').update(strafeBytes).digest('hex')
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

// The supporting probe is the uphill toe or downhill heel. Hold that
// probe through each stance, including one spanning the loop boundary.
function rampClip(rig:ReturnType<typeof createRig>,ground:GroundConstraint,name:string,poses:Pose[],grade:number){
  const {skeleton}=rig
  const floor=(_:number,z:number)=>grade*z
  const root=3*skeleton.index('root'),pelvis=3*skeleton.index('pelvis')
  for(const {translations:p} of poses){
    // Strip only the plane from in-place playback, preserving hip bounce.
    const rise=grade*p[root+2]
    p[pelvis+1]+=p[root+1]-rise
    p[root+1]=rise
  }
  const solve=createLimbSolver(skeleton),{legs,clearFloor}=bindGround(skeleton,ground)
  const count=poses.length-1,run=poses[count].translations[root+2]
  const index=(i:number)=>(i+count)%count
  const anchor=grade>0?2:0
  const model=poses.map(p=>forwardKinematics(p))
  for(const {hip,knee,ankle,sole,channel} of legs){
    const planted=(i:number)=>poses[index(i)].curves[channel]>.5
    for(let i=0;i<count;i++){
      if(!planted(i)||planted(i-1))continue
      let end=i+1
      while(planted(end))end++
      const mid=Math.floor((i+end)/2),pivot=sole(model[index(mid)])[anchor]
      for(let f=i;f<end;f++){
        const j=index(f),pose=poses[j],world=model[j]
        const target=pivot.clone()
        target.z+=(Math.floor(mid/count)-Math.floor(f/count))*run
        target.y=grade*target.z+.0008
        const pole=new Vector3().fromArray(world.translations,3*knee)
        const orientation=new Quaternion().fromArray(world.rotations,4*ankle)
        for(let pass=0;pass<3;pass++){
          const shift=target.clone().sub(sole(world)[anchor])
          if(shift.length()<.0001)break
          const point=new Vector3().fromArray(world.translations,3*ankle).add(shift)
          solve(pose,[hip,knee,ankle],point.toArray(),{pole:pole.toArray(),orientation:orientation.toArray(),limits:true})
          forwardKinematics(pose,world)
        }
      }
    }
  }
  copyPose(poses[0],poses[count])
  poses[count].translations[root+2]+=run
  poses[count].translations[root+1]+=grade*run
  // A local rotation interpolation can push a constrained ankle past its
  // stop or arc a sole through the plane between two good SOMA frames.
  const player=createAnimator(skeleton).bind(clipFromPoses(skeleton,name,poses,slopes.fps))
  const factor=240/slopes.fps
  const samples=Array.from({length:count*factor+1},(_,i)=>{
    const pose=player.sample(i/240)
    if(i%factor){
      const j=Math.floor(i/factor)
      for(const {channel} of legs){
        // The intervening shoe is already moving during a contact change.
        if((poses[j].curves[channel]>.5)!==(poses[j+1].curves[channel]>.5))pose.curves[channel]*=.5
      }
    }
    applyJointLimits(pose)
    clearFloor(pose,forwardKinematics(pose),floor)
    return pose
  })
  return clipFromPoses(skeleton,name,samples,240)
}

const packs=(['male','female'] as const).map(kind=>{
  const rig=createRig(kind),{skeleton}=rig
  const {transfer,ground,profile:profileName}=profile(rig,kind)
  const provenance={sourceSha256,model:source.model,profile:profileName}
  const entries=Object.entries(source.takes).map(([name,take])=>{
    const clip=clipFromPoses(skeleton,name,transfer(source,take),source.fps,{ground})
    return {clip,loop:take.loop,metadata:{...describe(name,take),provenance}}
  })
  const ramps=Object.entries(slopes.takes).map(([name,take])=>{
    const grade='grade' in take.recipe?take.recipe.grade:undefined
    if(typeof grade!=='number'||!Number.isFinite(grade)||!take.loop)throw Error('Invalid ramp '+name)
    const poses=transfer(slopes,take,(_,z)=>grade*z)
    const clip=rampClip(rig,ground,name,poses,grade)
    const metadata={...describe(name,take),family:'slope' as const,grade,
      provenance:{sourceSha256:slopeSha256,model:slopes.model,profile:profileName}}
    return {clip,loop:true,metadata}
  })
  const backpedals=Object.entries(strafe.takes).map(([name,take])=>{
    const clip=clipFromPoses(skeleton,name,transfer(strafe,take),strafe.fps,{ground})
    const metadata={...describe(name,take),family:'strafe' as const,
      provenance:{sourceSha256:strafeSha256,model:strafe.model,profile:profileName}}
    return {clip,loop:take.loop,metadata}
  })
  // Keep constrained limbs in FP32. Snorm16 rounding can push a joint past its limit.
  const quantizeRotations=new Set(skeleton.names.filter(n=>!/(Ankle|Toe|Hip|Knee|Elbow|Shoulder|Wrist|Clavicle)$/.test(n)))
  const authored=[...traversal(rig),...authorCombat(rig,ground)]
  const {pack,database,clips,size}=cookMotionPack(skeleton,[...entries,...ramps,...authored,...backpedals],{
    root:'root',positions,velocities:positions,curves:skeleton.curves,horizons:[.2,.4,.6],facing:true
  },{rate:source.fps,quantizeRotations,searchable:entry=>!['traversal','slope','combat','strafe'].includes(entry.metadata.family)})
  const actions=clips.slice(entries.length+ramps.length,-backpedals.length)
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
  for(const [i,{metadata:{grade}}] of ramps.entries()){
    const clip=clips[entries.length+i]
    for(const fps of [30,60,120,240]){
      const report=auditClips({skeleton,root:'root',contacts,fps,floor:(_,z)=>grade*z,
        torso:{pelvis:'pelvis',neck:'neck'},posture:{pelvis:'pelvis',knees:['leftKnee','rightKnee']}},[{clip,loop:true}])
      console.log(kind,fps,formatClipAudit(report))
      assertClipAudit(report,{violations:0,penetrationMm:0,driftMm:2,maxAirborneFrames:0,rejectDuplicates:true})
    }
  }
  const strafes=clips.slice(-backpedals.length).map(clip=>({clip,loop:strafe.takes[clip.name].loop}))
  for(const fps of [30,60,120,240]){
    const report=auditClips({skeleton,root:'root',contacts,fps,torso:{pelvis:'pelvis',neck:'neck'},
      posture:{pelvis:'pelvis',knees:['leftKnee','rightKnee']}},strafes)
    console.log(kind,fps,formatClipAudit(report))
    assertClipAudit(report,{violations:0,penetrationMm:0,driftMm:2,rejectDuplicates:true})
    assertClipAudit(report.filter(r=>!strafe.takes[r.name].allowAirborne),{maxAirborneFrames:0})
  }
  // A ledge and a ballistic arc have different support surfaces from
  // level locomotion. Audit decoded articulation on the full authoring grid.
  // Sample the actual clocks. Standing jump and drop end on an odd 60 Hz
  // tick, so fitting a rounded 30 Hz frame count would retime both takes.
  const animator=createAnimator(skeleton)
  for(const clip of actions){
    const bound=animator.bind(clip)
    for(const fps of [30,60,120,240]){
      const count=Math.ceil(clip.duration*fps)
      let violations=0
      for(let i=0;i<=count;i++)violations+=inspectJointLimits(bound.sample(Math.min(i/fps,clip.duration)),()=>{})
      if(violations)throw Error(kind+' '+clip.name+' joint violations at '+fps+' Hz: '+violations)
      if(fps===240)console.log(kind,clip.name,count+1,'samples, limits',violations)
    }
  }
  return {kind,pack,database}
})

mkdirSync(directory,{recursive:true})
for(const {kind,pack,database} of packs){
  writeFileSync(new URL(kind+'.bin',directory),pack)
  writeFileSync(new URL(kind+'.bmm',directory),database)
}
