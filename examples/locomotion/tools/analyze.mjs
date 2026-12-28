import {mkdirSync,readFileSync,writeFileSync} from 'node:fs'
import {resolve} from 'node:path'
import {unpack} from '../library.ts'
import {createMotor,dt,stepMotor} from '../motor.ts'
import {createPlayback} from '../playback.ts'
import {createLabMonitor} from '../monitor.ts'
import {route} from '../route.ts'
import {createMetrics} from './metrics.mjs'
import {report} from './report.mjs'

const read=ext=>readFileSync(new URL('../../../public/locomotion/strides.'+ext,import.meta.url))
const playback=createPlayback(unpack(read('bin')),read('bmm'))
const m=createMotor(),demo=route(),metrics=createMetrics()
const frames=[],issues=[],monitor=createLabMonitor(issue=>issues.push(issue))
for(let input;input=demo(m);){
  stepMotor(m,input)
  playback.step(m,input,true,monitor.begin())
  const values={...metrics(playback.pose,m),...monitor.sample(playback,m)}
  for(const key in values)if(values[key]!==null){
    if(!Number.isFinite(values[key]))throw Error('Non-finite '+key+' at frame '+frames.length)
    values[key]=Math.round(values[key]*100000)/100000
  }
  for(const [name,value] of Object.entries(values)){
    if(name.startsWith('Estimated overlap / ')&&value>.01){
      issues.push({kind:'estimated overlap',bone:name.split(' / ')[1],frame:frames.length,value,limit:.01})
    }
  }
  frames.push({clip:playback.status().clip,values})
}
const data={fps:1/dt,frames,issues}
const output=resolve(process.argv[2]??'.artifacts/locomotion')
mkdirSync(output,{recursive:true})
writeFileSync(resolve(output,'analysis.json'),JSON.stringify(data))
writeFileSync(resolve(output,'analysis.html'),report(data))
console.log(resolve(output,'analysis.html'),frames.length,'frames',monitor.stats())
