import {closeSync,mkdirSync,openSync,readFileSync,writeFileSync} from 'node:fs'
import {resolve,relative} from 'node:path'
import {parseArgs} from 'node:util'
import {createMotionAnalysis} from '@bungine/renderer/animation/diagnostics'
import {unpack} from '../library.ts'
import {createMotor,dt,ground,stepMotor} from '../motor.ts'
import {createPlayback} from '../playback.ts'
import {createLabMonitor} from '../monitor.ts'
import {rig,sides} from '../rig.ts'
import {sole} from '../feet.ts'
import {scenarios} from './scenarios.mjs'
import {createMetrics} from './metrics.mjs'
import {report} from './report.mjs'

const {values:args,positionals}=parseArgs({allowPositionals:true,options:{
  stress:{type:'boolean'},scenario:{type:'string'},trace:{type:'boolean'}
}})
const names=args.stress?Object.keys(scenarios):[args.scenario??'course']
if(positionals.length>1||args.stress&&args.scenario||!Object.hasOwn(scenarios,names[0])){
  throw Error('Choose --stress or --scenario '+Object.keys(scenarios).join('|'))
}
const output=resolve(positionals[0]??'.artifacts/locomotion')
const folder=name=>resolve(output,names.length===1||name==='course'?'.':name)
const read=ext=>readFileSync(new URL('../../../public/locomotion/strides.'+ext,import.meta.url))
const library=unpack(read('bin')),database=read('bmm')
const contacts=sides.map(name=>({name,probes:sole.map(([toe,y,z])=>({
  bone:name+(toe?'ToeBase':'Foot'),offset:[0,y,z]
}))}))

// Keep the strongest sample of each burst. Scores compare measurements to their own thresholds.
function rank(issues,frames){
  const active=new Map(),incidents=[]
  for(const issue of issues){
    const {kind,bone,frame,value,limit}=issue,key=kind+'/'+bone
    const score=kind==='invalid'?1:kind==='rapid-cut'?limit/Math.max(dt,value):limit>0?value/limit:1
    const unit=issue.unit??({'joint-speed':'rad/s','joint-limit':'rad','rapid-cut':'s',invalid:''}[kind]??'m')
    const group=({'estimated overlap':'Estimated overlap','root-acceleration':'Motion',unsupported:'Support',
      slide:'Contacts',drift:'Contacts',penetration:'Contacts'})[kind]??bone
    let burst=active.get(key)
    if(!burst||frame-burst.end>3){
      burst={start:frame,score:0}
      active.set(key,burst)
      incidents.push(burst)
    }
    burst.end=frame
    if(score>burst.score)Object.assign(burst,issue,{score,unit,group,clip:frames[frame].clip})
  }
  return incidents.sort((a,b)=>b.score-a.score||a.frame-b.frame)
}

function replay(scenario){
  const m=createMotor(),next=scenarios[scenario](m),playback=createPlayback(library,database)
  const metrics=createMetrics(),frames=[],poses=[],issues=[],monitor=createLabMonitor(issue=>issues.push(issue))
  const motion=createMotionAnalysis(rig,{bones:rig.names.slice(0,30),root:'Hips',floor:ground,contacts})
  const dir=folder(scenario)
  mkdirSync(dir,{recursive:true})
  const trace=args.trace?openSync(resolve(dir,'stages.ndjson'),'w'):null
  try{
    for(let input;input=next(m);){
      const frame=frames.length
      stepMotor(m,input)
      playback.step(m,input,true,monitor.begin(),motion.stage)
      const {x,y,z,yaw}=m
      const walking=m.grounded&&m.vault===null&&!m.clamber&&m.runningJump<0&&!m.windup&&
        (m.crouched||Math.hypot(m.vx,m.vz)<1.8)
      const sample=motion.sample(playback.pose,dt,{position:[x,y,z],rotation:[0,Math.sin(yaw/2),0,Math.cos(yaw/2)],
        expectSupport:walking,planted:new Set(sides.filter((_,i)=>m.grounded&&playback.planted(i)&&playback.pose.curves[i]>=.8))})
      if(trace!==null)writeFileSync(trace,JSON.stringify({frame,...sample})+'\n')
      const values={...metrics(playback.pose,m,sample),...monitor.sample(playback,m)}
      for(const issue of sample.issues)issues.push({...issue,frame})
      for(const [key,value] of Object.entries(values)){
        if(value===null)continue
        if(!Number.isFinite(value))throw Error('Non-finite '+key+' at frame '+frame)
        values[key]=Math.round(value*100000)/100000
        if(key.startsWith('Estimated overlap / ')&&value>.01){
          issues.push({kind:'estimated overlap',bone:key.split(' / ')[1],frame,value,limit:.01})
        }
      }
      const support=sample.contacts.filter(c=>c.supported).map(c=>c.name)
      const crate=playback.crate(m),{translations,rotations}=playback.pose
      // Copy final transforms before the next tick overwrites the pose.
      poses.push(Buffer.from(new Float32Array([x,y,z,yaw,crate.x,crate.y,crate.z,crate.yaw,...translations,...rotations]).buffer))
      frames.push({clip:playback.status().clip,values,support,events:sample.events})
    }
  }finally{if(trace!==null)closeSync(trace)}
  const incidents=rank(issues,frames)
  const links=names.map(name=>({name,href:relative(dir,resolve(folder(name),'analysis.html')).replaceAll('\\','/')}))
  const data={fps:1/dt,scenario,scenarios:links,frames,issues,incidents}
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
