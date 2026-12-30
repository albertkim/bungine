/// <reference types="node" />
import {createHash} from 'node:crypto'
import {mkdirSync,readFileSync,writeFileSync} from 'node:fs'
import {gunzipSync} from 'node:zlib'
import {Quaternion,Vector3} from 'three'
import {createAnimator,createPose,forwardKinematics,type Clip,type Pose,type Skeleton} from '@bungine/renderer/animation'
import {createLimbSolver} from '@bungine/renderer/animation/ik'
import {inspectJointLimits} from '@bungine/renderer/animation/limits'
import {loadMotionDatabase} from '@bungine/renderer/animation/matching'
import {clipFromPoses,type SomaSource,type SomaTake} from '../../../pipeline/animation-clips/src/index.ts'
import {bindGround,type GroundConstraint} from '../../../pipeline/animation-clips/src/cook.ts'
import {cookMotionPack} from '../../../pipeline/motion-database/src/index.ts'
import {horizons,type Stance} from '../library.ts'
import {createRig} from '../rig.ts'
import {authorCombat} from './combat.ts'
import {traversal} from './traversal.ts'
import {profile} from './transfer.ts'

type CardTake=SomaTake & {
  floorY?:number[],
  recipe:{
    stance:Stance,role?:string,speed_tier?:string,from_tier?:string,
    turn_deg?:number,travel_deg?:number,support?:string,flagged?:boolean
  }
}
const directory=new URL('../../../public/locomotion/',import.meta.url)
const bytes=readFileSync(new URL('dancecard.json.gz',import.meta.url))
const source:Omit<SomaSource,'takes'> & {takes:Record<string,CardTake>}=JSON.parse(gunzipSync(bytes).toString())
if(source.version!==3||source.names.length!==30||source.fps!==30)throw Error('Expected traced 30-joint SOMA v3')
const sourceSha256=createHash('sha256').update(bytes).digest('hex')
const positions=['pelvis','leftAnkle','rightAnkle','leftWrist','rightWrist']

// A deep stance or reversal can exhaust the ankle's range after retargeting.
// Keep the loaded probe still. A second contact also constrains shoe yaw.
function plant(poses:Pose[],ground:GroundConstraint,allowRoll:boolean){
  const {skeleton}=poses[0],solve=createLimbSolver(skeleton),world=forwardKinematics(poses[0])
  const {legs,clearFloor}=bindGround(skeleton,ground)
  const position=(j:number)=>new Vector3().fromArray(world.translations,3*j)
  const rotation=(j:number)=>new Quaternion().fromArray(world.rotations,4*j)
  for(const {hip,knee,ankle,toe,length,sole,channel} of legs){
    let last:Vector3[]=[]
    for(const pose of poses){
      if(pose.curves[channel]<=.5){last=[];continue}
      forwardKinematics(pose,world)
      const base=position(hip),orientation=rotation(ankle)
      const axis=position(ankle).sub(base).normalize()
      const pole=base.clone().add(axis.clone().cross(new Vector3(1,0,0).applyQuaternion(rotation(hip))))
      const origin=sole(world)
      const height=(points:Vector3[])=>Math.min(...points.map(v=>v.y))
      const low=height(origin)
      const near=origin.map((v,j)=>v.y-low<.005&&last[j]?.y<.006)
      const index=near[2]?2:near[1]?1:near[0]?0:origin.findIndex(v=>v.y===low)
      const anchor=near[index]?last[index]:origin[index]
      const other=near.findIndex((ok,j)=>ok&&j!==index)
      const yaw=(points:Vector3[])=>Math.atan2(points[index].x-points[other].x,points[index].z-points[other].z)
      const up=new Vector3(0,1,0)
      if(other!==-1)orientation.premultiply(new Quaternion().setFromAxisAngle(up,yaw(last)-yaw(origin)))
      // Reserve a little dorsiflexion for subframes on a loaded toe.
      // Roll the heel up at the hinge without pitching the forefoot.
      const limit=skeleton.limits[ankle]
      let bend=0
      if(allowRoll&&limit?.kind==='swingTwist'&&typeof limit.swing==='object'&&origin[0].y>low+.01){
        const pitch=2*Math.atan(pose.rotations[4*ankle]/pose.rotations[4*ankle+3])
        const hinge=skeleton.limits[toe]
        const flex=2*Math.atan(pose.rotations[4*toe]/pose.rotations[4*toe+3])
        if(hinge?.kind==='hinge')bend=Math.max(0,Math.min(flex-hinge.min,limit.swing.u[0]+.045-pitch))
        if(bend){
          const roll=new Quaternion().setFromAxisAngle(new Vector3(1,0,0),bend)
          orientation.multiply(roll)
          new Quaternion().fromArray(pose.rotations,4*toe).premultiply(roll.invert()).toArray(pose.rotations,4*toe)
        }
      }
      let actual=origin
      for(let pass=0;pass<16;pass++){
        const delta=anchor.clone().sub(actual[index])
        delta.y=.0008-height(actual)
        const twist=other<0?0:Math.atan2(Math.sin(yaw(last)-yaw(actual)),Math.cos(yaw(last)-yaw(actual)))
        if((pass||!bend)&&delta.length()<.00003&&Math.abs(twist)<.0002)break
        if(pass&&Math.abs(twist)>.0002)pole.sub(base).applyAxisAngle(axis,-twist*.8).add(base)
        const target=position(ankle).add(delta)
        const reach=base.distanceTo(target)
        if(reach>length-.0005&&legs.every(l=>l.channel===channel||pose.curves[l.channel]<=.5)){
          const drop=(reach-length+.0005)*1.3
          pose.translations[3*skeleton.index(ground.pelvis)+1]-=drop
          base.y-=drop
          pole.y-=drop
        }
        solve(pose,[hip,knee,ankle],target.toArray(),{pole:pole.toArray(),orientation:orientation.toArray(),limits:true})
        forwardKinematics(pose,world)
        actual=sole(world)
      }
      last=actual
    }
  }
  for(const pose of poses)clearFloor(pose,forwardKinematics(pose,world))
}

// Solve subkeys in the frame of the moving floor. Reinsert the terrain track
// after refinement, so local hip motion never leaks into a trajectory query.
function danceClip(name:string,take:CardTake,{transfer,ground}:ReturnType<typeof profile>,floorY:number[]){
  const isLoop=!!take.loop
  if(!isLoop&&(take.first!==0||take.last!==floorY.length-1)||!floorY.every(Number.isFinite))
    throw Error('Invalid dance card '+name)
  // A slow shoe can still be lifting off. End the lock when both SOMA
  // probes unload at a stance boundary, before retargeting the next swing.
  const n=take.contacts.length
  const contacts=take.contacts.map((_,f):[number,number]=>{
    const [lh,lt,rh,rt]=take.rawContacts[f]
    const prev=isLoop?(f-1+n)%n:f-1,next=isLoop?(f+1)%n:f+1
    function supported(side:number,confidence:number){
      if(take.contacts[prev]?.[side]<.5&&confidence<.06)return 0
      if(take.contacts[next]?.[side]<.5&&confidence<.35)return 0
      return take.contacts[f][side]
    }
    return [supported(0,Math.max(lh,lt)),supported(1,Math.max(rh,rt))]
  })
  const poses=transfer(source,{...take,contacts},isLoop?undefined:(_,__,f)=>floorY[f])
  const {skeleton}=poses[0]
  const root=3*skeleton.index('root'),pelvis=3*skeleton.index('pelvis')
  // Leave the elbow a small swing reserve. Slerp between poses at the
  // hard stop can otherwise exceed it as the forearm twists.
  const elbows=['leftElbow','rightElbow'].map(name=>4*skeleton.index(name))
  for(const [f,{translations:p,rotations:q}] of poses.entries()){
    for(const j of elbows){
      const limit=skeleton.limits[j/4]
      if(limit?.kind!=='swingTwist'||typeof limit.swing!=='number')continue
      const max=Math.sin((limit.swing-.002)/2),swing=Math.hypot(q[j+1],q[j+2])
      if(swing>max){
        const elbow=new Quaternion().fromArray(q,j)
        elbow.y*=max/swing
        elbow.z*=max/swing
        elbow.normalize().toArray(q,j)
      }
    }
    if(!isLoop){
      p[pelvis+1]+=p[root+1]-floorY[f]
      p[root+1]=0
    }
  }
  plant(poses,ground,take.recipe.stance==='standing')
  const clip=clipFromPoses(skeleton,name,poses,source.fps,{ground})
  if(!isLoop){
    const track=clip.tracks.find(t=>t.name==='root'&&t.path==='translation')!
    const values=Float32Array.from(track.values)
    floorY.forEach((y,f)=>values[3*f+1]=y)
    track.values=values
  }
  return clip
}

function audit(skeleton:Skeleton,ground:GroundConstraint,clip:Clip,floorY:number[]){
  const player=createAnimator(skeleton).bind(clip),pose=createPose(skeleton),world=createPose(skeleton)
  const root=skeleton.index('root'),pelvis=skeleton.index('pelvis')
  const {legs}=bindGround(skeleton,ground)
  let drift=0,penetration=0,violations=0,height=0
  const drifts:number[]=[]
  // A heel unloading onto a planted toe is not a planted heel. Establish
  // which probes carry weight at both ends of each native interval.
  const loaded=floorY.map((y,f)=>{
    forwardKinematics(player.sample(f/source.fps,pose),world)
    return legs.map(({sole,channel})=>sole(world).map(p=>pose.curves[channel]>.5&&p.y-y<=.005))
  })
  for(const hz of [30,60,120,240]){
    const anchors=legs.map(()=>new Map<number,Vector3>())
    const factor=hz/source.fps
    const count=(floorY.length-1)*factor
    for(let i=0;i<=count;i++){
      player.sample(i/hz,pose)
      forwardKinematics(pose,world)
      const f=Math.floor(i/factor),t=i/factor-f
      const y=floorY[f]+t*((floorY[f+1]??floorY[f])-floorY[f])
      if(Math.abs(pose.translations[3*root+1]-y)>1e-6)throw Error('Root height mismatch '+clip.name)
      violations+=inspectJointLimits(pose,()=>{})
      for(const [side,{sole}] of legs.entries()){
        const points=sole(world)
        for(const [j,p] of points.entries()){
          const clearance=p.y-y
          penetration=Math.max(penetration,-clearance*1000)
          const held=anchors[side]
          if(!loaded[f][side][j]||t&&!loaded[f+1][side][j]){held.delete(j);continue}
          p.y=0
          const anchor=held.get(j)
          if(anchor){
            const d=p.distanceTo(anchor)*1000
            drift=Math.max(drift,d)
            if(hz===30)drifts.push(d)
          }else held.set(j,p)
        }
      }
      if(hz===30)height+=(world.translations[3*pelvis+1]-y)/(count+1)
    }
  }
  drifts.sort((a,b)=>a-b)
  const p95=drifts.length?drifts[Math.floor(drifts.length*.95)]:0
  if(p95>2||drift>5||penetration>0||violations>0)
    console.log(clip.name,'30–240 Hz', {p95:+p95.toFixed(2),drift:+drift.toFixed(2),penetration,violations,height:+height.toFixed(3)})
  if(!(penetration===0&&violations===0))throw Error('Invalid decoded motion '+clip.name)
}

function verifyRows(skeleton:Skeleton,clips:Clip[],database:Uint8Array){
  const db=loadMotionDatabase(database,skeleton,clips,{indexed:true})
  const animator=createAnimator(skeleton)
  let rows=0,peak=0
  for(const clip of clips){
    if(!Object.hasOwn(source.takes,clip.name)||source.takes[clip.name].recipe.flagged)continue
    const tk=source.takes[clip.name],isLoop=!!tk.loop
    const player=animator.bind(clip),dt=1/source.fps
    const last=isLoop?Math.round(clip.duration*source.fps)-1:tk.last-Math.round(horizons.at(-1)!*source.fps)
    const first=isLoop?0:1
    let previous=isLoop?player.sample(clip.duration-dt,undefined,{loop:true}):player.sample(0)
    for(let i=first;i<=last;i++){
      const time=i*dt,pose=player.sample(time,undefined,{loop:isLoop})
      const trajectory=horizons.map(horizon=>{
        const {translation,rotation}=player.rootMotion('root',time,time+horizon,isLoop)
        const forward=new Vector3(0,0,1).applyQuaternion(new Quaternion().fromArray(rotation))
        return {horizon,position:translation,facing:[forward.x,forward.z]}
      })
      const match=db.search({pose,previous,dt,trajectory},{eligible:c=>c===clip})
      if(!match||match.clip!==clip||Math.abs(match.time-time)>1e-6||match.cost>1e-8)
        throw Error('Motion round-trip failed at '+clip.name+' frame '+i)
      peak=Math.max(peak,match.cost)
      previous=pose
      rows++
    }
  }
  if(rows!==db.size)throw Error('Unexpected searchable motion rows')
  console.log(rows,'round trips, peak cost',peak)
}

console.log('SOMA SHA-256',sourceSha256)
const packs=(['male','female'] as const).map(kind=>{
  const rig=createRig(kind),{skeleton}=rig
  const style=profile(rig,kind),{ground}=style
  const provenance={sourceSha256,model:source.model,profile:style.profile}
  // Use the same mean leg ratio as profile.transfer so the grade survives retargeting.
  const scale=bindGround(skeleton,ground).legs.reduce((sum,{length},i)=>{
    const rest=(bone:string)=>new Vector3(...source.rest[source.names.indexOf(bone+(i?'R':'L'))])
    const shin=rest('shin')
    return sum+length/(shin.distanceTo(rest('thigh'))+shin.distanceTo(rest('foot')))
  },0)/2
  const animator=createAnimator(skeleton)
  const pelvis=skeleton.index('pelvis')
  const quatYaw=(q:readonly number[]|Float32Array)=>Math.atan2(2*(q[3]*q[1]+q[0]*q[2]),1-2*(q[0]*q[0]+q[1]*q[1]))
  const cards=Object.entries(source.takes).map(([name,take])=>{
    const isLoop=!!take.loop
    const floorY=isLoop?Array(take.path.length).fill(0):(take.floorY??Array(take.path.length).fill(0)).map(y=>y*scale)
    const clip=danceClip(name,take,style,floorY)
    const {stance,role='move',speed_tier:rawTier='any',from_tier:fromTier,turn_deg:turnDeg=0,travel_deg:travelDeg,support='any',flagged=false}=take.recipe
    const bound=animator.bind(clip)
    // Derive speedTier cleanly for height transitions too so runtime never matches filenames.
    let speedTier=rawTier
    if(role==='transition'&&speedTier==='any'){
      const rm=bound.rootMotion('root',0,clip.duration,false).translation
      const avgSpd=Math.hypot(rm[0],rm[2])/Math.max(.1,clip.duration)
      speedTier=avgSpd<.35?'idle':avgSpd<1.75?'walk':'jog'
    }
    let entryStart=role==='start'?.12:0
    let entryEnd=role==='start'?.55:role==='idle'?1.6:clip.duration
    // Derive cut plant-entry window directly from the clip's own root yaw curve.
    if(role==='cut'&&!isLoop){
      const totalTurn=Math.abs(quatYaw(bound.rootMotion('root',0,clip.duration,false).rotation))
      if(totalTurn>.6){
        let tTurn=.85
        for(let t=.2;t<clip.duration-.4;t+=.05){
          if(Math.abs(quatYaw(bound.rootMotion('root',t,clip.duration,false).rotation))<totalTurn*.75){tTurn=t;break}
        }
        entryStart=Math.max(.25,tTurn-.60)
        entryEnd=Math.max(entryStart+.35,tTurn-.05)
      }else{
        entryStart=.30;entryEnd=.85
      }
    }
    // Derive crouch/stand transition entry window from the clip's own pelvis-Y inflection curve.
    if(role==='transition'&&!isLoop){
      const sampleY=(t:number)=>bound.sample(t,undefined,{inPlace:'root'}).translations[3*pelvis+1]
      const y0=sampleY(.05),y1=sampleY(Math.max(.1,clip.duration-.15))
      const span=y1-y0
      let tInflect=stance==='crouch'?1.0:.7
      if(Math.abs(span)>.08){
        const thresh=y0+span*.22
        for(let t=.1;t<clip.duration-.5;t+=.05){
          const y=sampleY(t)
          if(span<0?y<=thresh:y>=thresh){tInflect=t;break}
        }
      }
      entryStart=Math.max(.1,tInflect-.18)
      entryEnd=Math.min(clip.duration-.45,tInflect+.25)
    }
    // Precompute static clip speed, grade, and spin diagnostics at cook time so runtime
    // library loading stays thin and avoids re-scanning root tracks on startup.
    const rmFull=bound.rootMotion('root',0,clip.duration,false).translation
    const clipGrade=rmFull[2]>.15?Math.max(-.6,Math.min(.6,rmFull[1]/rmFull[2])):0
    let loopSpeed=0
    if(isLoop){
      const path=clip.tracks.find(t=>t.name==='root'&&t.path==='translation')
      if(path&&clip.duration>0){
        let dist=0
        for(let i=1;i<path.times.length;i++){
          dist+=Math.hypot(path.values[i*3]-path.values[(i-1)*3],path.values[i*3+2]-path.values[(i-1)*3+2])
        }
        loopSpeed=dist/clip.duration
      }
    }
    let maxSpinRate=0
    if(role==='cut'&&clip.duration>1/30){
      const steps=Math.floor(clip.duration*30)
      for(let f=0;f<steps;f++){
        const q=bound.rootMotion('root',f/30,(f+1)/30,false).rotation
        const spin=Math.abs(2*Math.atan2(q[1],q[3]))*30
        if(spin>maxSpinRate)maxSpinRate=spin
      }
    }
    const metadata={
      family:'dancecard',stance,role,speedTier,fromTier,support,loop:isLoop,
      turnAngle:turnDeg*Math.PI/180,
      travelAngle:typeof travelDeg==='number'?travelDeg*Math.PI/180:undefined,
      entryStart,entryEnd,clipGrade,loopSpeed,maxSpinRate,
      searchable:!flagged,provenance
    }
    return {clip,metadata,loop:isLoop,floorY}
  })
  const actions=[...traversal(rig),...authorCombat(rig,ground)].map(entry=>({
    ...entry,metadata:{...entry.metadata,searchable:false}
  }))
  // Keep joints that reach a stop in FP32. SNORM16 rounding can exceed a hard limit.
  const quantizeRotations=new Set(skeleton.names.filter(n=>!/(pelvis|spine|chest|neck|head|Ankle|Toe|Hip|Knee|Elbow|Shoulder|Wrist|Clavicle)$/.test(n)))
  const {pack,database,clips,size}=cookMotionPack(skeleton,[...cards,...actions],{
    root:'root',positions,velocities:positions,curves:skeleton.curves,horizons,facing:true,elevation:true
  },{rate:source.fps,quantizeRotations,searchable:entry=>entry.metadata.searchable})
  console.log(kind,clips.length,'takes,',pack.length,'bytes,',size,'motion rows,',database.length,'bytes')
  cards.forEach(({floorY},i)=>audit(skeleton,ground,clips[i],floorY))
  verifyRows(skeleton,clips,database)
  return {kind,pack,database}
})
mkdirSync(directory,{recursive:true})
for(const {kind,pack,database} of packs){
  writeFileSync(new URL(kind+'.bin',directory),pack)
  writeFileSync(new URL(kind+'.bmm',directory),database)
}
