import {closeSync,mkdirSync,openSync,readFileSync,writeFileSync} from 'node:fs'
import {resolve,relative} from 'node:path'
import {parseArgs} from 'node:util'
import {createAnimator,createPose} from '@bungine/renderer/animation'
import {createMotionAnalysis} from '@bungine/renderer/animation/diagnostics'
import {unpack} from '../library.ts'
import {course,createMotor,walkSpeed,dt,ground,stepMotor} from '../motor.ts'
import {createPlayback} from '../playback.ts'
import {createLabMonitor} from '../monitor.ts'
import {rig,sides} from '../rig.ts'
import {sole,heelSole} from '../feet.ts'
import {scenarios} from './scenarios.mjs'
import {createMetrics} from './metrics.mjs'
import {createCoordination} from './coordination.mjs'
import {report} from './report.mjs'

const {values:args,positionals}=parseArgs({allowPositionals:true,options:{
  style:{type:'string',default:'athletic'},stress:{type:'boolean'},scenario:{type:'string'},gait:{type:'string'},trace:{type:'boolean'},chains:{type:'string'}
}})
const rules=args.chains===undefined?undefined:JSON.parse(readFileSync(args.chains,'utf8').replace(/^\uFEFF/,''))
const preview=args.gait!==undefined
const names=args.stress?Object.keys(scenarios):[args.gait??args.scenario??'course']
if(positionals.length>1||[args.stress,args.scenario,args.gait].filter(v=>v!==undefined).length>1||
  !preview&&!Object.hasOwn(scenarios,names[0])){
  throw Error('Choose --gait NAME, --stress or --scenario '+Object.keys(scenarios).join('|'))
}
const output=resolve(positionals[0]??'.artifacts/locomotion')
const folder=name=>resolve(output,names.length===1||name==='course'?'.':name)
const style=args.style
if(!Object.hasOwn(walkSpeed,style))throw Error('Choose --style athletic or heels')
const pack=style==='athletic'?'strides':style
const read=file=>readFileSync(new URL('../../../public/locomotion/'+file,import.meta.url))
const library=unpack(read(pack+'.bin'))
const database=preview?null:read(pack+'.bmm')
const contacts=sides.map(name=>({name,probes:(style==='heels'?heelSole:sole).map(([toe,y,z])=>({
  bone:name+(toe?'ToeBase':'Foot'),offset:[0,y,z]
}))}))

// Keep the strongest sample of each burst. Scores compare measurements to their own thresholds.
function rank(issues,frames){
  const active=new Map(),incidents=[]
  for(const issue of issues){
    const {kind,bone,frame,value,limit}=issue,key=kind+'/'+bone
    const score=issue.score??(kind==='invalid'?1:kind==='rapid-cut'?limit/Math.max(dt,value):limit>0?value/limit:1)
    const unit=issue.unit??({'joint-speed':'rad/s','joint-limit':'rad','rapid-cut':'s',invalid:''}[kind]??'m')
    const group=({'low coordination':'Coordination','estimated overlap':'Estimated overlap','root-acceleration':'Motion',unsupported:'Support',
      slide:'Contacts',drift:'Contacts',penetration:'Contacts'})[kind]??bone
    let burst=active.get(key)
    if(!burst||frame-burst.end>3||issue.coordination?.from>burst.end){
      burst={start:frame,score:0}
      active.set(key,burst)
      incidents.push(burst)
    }
    burst.end=frame
    if(score>burst.score)Object.assign(burst,issue,{score,unit,group,clip:frames[frame].clip})
  }
  return incidents.sort((a,b)=>b.score-a.score||a.frame-b.frame)
}

function gaitPreview(name,m){
  const gaits=library.filter(s=>s.role==='gait'),stride=gaits.find(s=>s.clip.name===name)
  if(!stride)throw Error('Choose --gait '+gaits.map(s=>s.clip.name).join('|'))
  const {clip,x,z}=stride,bound=createAnimator(rig).bind(clip),pose=createPose(rig)
  m.vx=x
  m.vz=z
  // Stay on the flat grid east of the course, even when travelling left.
  const start=course.halfWidth+Math.max(0,-2*x*clip.duration)
  return {
    pose,
    planted:()=>true, // Only the recorded plant curves gate contacts, without foot locks.
    stats:()=>({Cuts:0}),
    status:()=>({clip:name}),
    crate:()=>({x:m.crateX,y:m.crateY,z:m.crateZ,yaw:m.crateYaw}),
    advance(frame,observe,stage){
      const time=frame*dt
      if(time>=2*clip.duration)return false
      m.x=start+x*time
      m.z=z*(time-clip.duration)
      bound.sample(time,pose,{loop:true})
      stage('clip',pose)
      return true
    }
  }
}

function scenarioReplay(name,m){
  const next=scenarios[name](m),playback=createPlayback(library,database)
  return {...playback,advance(frame,observe,stage){
    const input=next(m)
    if(!input)return false
    stepMotor(m,input)
    playback.step(m,input,true,observe,stage)
    return true
  }}
}

function replay(scenario){
  const m=createMotor(style),playback=preview?gaitPreview(scenario,m):scenarioReplay(scenario,m)
  const frames=[],poses=[],issues=[],monitor=createLabMonitor(issue=>issues.push(issue),style)
  const metrics=createMetrics(issue=>issues.push({...issue,frame:frames.length}))
  const coordination=createCoordination(rig,dt,frames,issues,rules)
  let cuts=0
  const motion=createMotionAnalysis(rig,{bones:[...rig.names.slice(0,30),...coordination.bones],root:'Hips',floor:ground,contacts})
  const dir=folder(scenario)
  mkdirSync(dir,{recursive:true})
  const trace=args.trace?openSync(resolve(dir,'stages.ndjson'),'w'):null
  try{
    while(playback.advance(frames.length,monitor.begin(),motion.stage)){
      const frame=frames.length
      const {x,y,z,yaw}=m
      const walking=m.grounded&&m.vault===null&&!m.clamber&&m.runningJump<0&&!m.windup&&
        (m.crouched||Math.hypot(m.vx,m.vz)<1.8)
      const sample=motion.sample(playback.pose,dt,{position:[x,y,z],rotation:[0,Math.sin(yaw/2),0,Math.cos(yaw/2)],
        expectSupport:walking,planted:new Set(sides.filter((_,i)=>m.grounded&&playback.planted(i)&&playback.pose.curves[i]>=.8))})
      if(trace!==null)writeFileSync(trace,JSON.stringify({frame,...sample})+'\n')
      const prop=playback.equipped?.(),crate=playback.crate(m)
      const values={...metrics(playback.pose,m,sample,prop,crate),...monitor.sample(playback,m)}
      for(const issue of sample.issues)issues.push({...issue,frame})
      for(const [key,value] of Object.entries(values)){
        if(value===null)continue
        if(!Number.isFinite(value))throw Error('Non-finite '+key+' at frame '+frame)
        values[key]=Math.round(value*100000)/100000
        if(key.startsWith('Estimated overlap / ')&&value>.01){
          issues.push({kind:'estimated overlap',bone:key.split(' / ')[1],frame,value,limit:.01})
        }
      }
      const count=playback.stats().Cuts
      coordination.add(frame,sample.stages,count!==cuts)
      cuts=count
      const support=sample.contacts.filter(c=>c.supported).map(c=>c.name)
      const {translations,rotations}=playback.pose
      // Copy final transforms before the next tick overwrites the pose.
      poses.push(Buffer.from(new Float32Array([x,y,z,yaw,crate.x,crate.y,crate.z,crate.yaw,...translations,...rotations]).buffer))
      frames.push({clip:playback.status().clip,values,support,events:sample.events,prop})
    }
  }finally{if(trace!==null)closeSync(trace)}
  coordination.flush()
  issues.sort((a,b)=>a.frame-b.frame)
  const incidents=rank(issues,frames)
  const links=names.map(name=>({name,href:relative(dir,resolve(folder(name),'analysis.html')).replaceAll('\\','/')}))
  const data={style,fps:1/dt,scenario,scenarios:links,frames,issues,incidents}
  writeFileSync(resolve(dir,'analysis.json'),JSON.stringify(data))
  writeFileSync(resolve(dir,'analysis.html'),report(data,Buffer.concat(poses)))
  const href=relative(output,resolve(dir,'analysis.html')).replaceAll('\\','/')
  const kinds=Object.fromEntries(Object.entries(Object.groupBy(incidents,i=>i.kind)).map(([kind,list])=>{
    const rank=incidents.indexOf(list[0])+1
    return [kind,{count:list.length,link:href+'#incident='+rank,peak:list[0]}]
  }))
  const events=frames.flatMap(f=>f.events)
  const touchdowns=Object.fromEntries(sides.map(s=>[s,events.filter(e=>e.name===s&&e.kind==='touchdown').length]))
  console.log(scenario,frames.length,'frames,',incidents.length,'incidents',resolve(dir,'analysis.html'))
  return {scenario,frames:frames.length,stats:monitor.stats(),touchdowns,kinds,top:incidents.slice(0,10)}
}
writeFileSync(resolve(output,'summary.json'),JSON.stringify(names.map(replay),null,2))
