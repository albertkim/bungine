import type {Skeleton} from './core.ts'
import type {MotionAnalysisSample} from './analysis.ts'
import type {Vec3} from './rig.ts'
import {multiply,rotate} from './math.ts'

export type CoordinationRule={
  name:string
  driver:string
  /** Include actor placement. The response is always relative to its parent. */
  world?:boolean
  /** Measure swing of this local direction, ignoring twist about it. */
  axis?:Vec3
  response:readonly string[]
  /** Minimum driver excursion in radians and minimum response/driver ratio. */
  minimum:number
  ratio:number
}
type Stages=MotionAnalysisSample['stages']
export type CoordinationMeasurement={
  frame:number
  name:string
  first:number
  last:number
  from:number
  to:number
  driver:number
  response:number
  /** Present only for a shortfall. Pairs are driver and response radians. */
  evidence?:Record<string,[number,number]>
}

function compile(rig:Skeleton,rule:CoordinationRule){
  const {name,driver,response,minimum,ratio,axis,world=false}=rule
  if(typeof name!=='string'||!name.trim()||typeof world!=='boolean'||!Array.isArray(response)||
    !(minimum>0&&minimum<=Math.PI&&ratio>0&&Number.isFinite(minimum)&&Number.isFinite(ratio)))throw Error('Invalid coordination rule: '+name)
  rig.index(driver)
  const ids=response.map(b=>rig.index(b))
  if(!ids.length||ids.some((id,i)=>i&&rig.parents[id]!==ids[i-1]))throw Error('Expected serial response: '+name)
  let direction:Float32Array|undefined
  if(axis!==undefined){
    if(!Array.isArray(axis)||axis.length!==3||!axis.every(Number.isFinite))throw Error('Invalid axis: '+name)
    const length=Math.hypot(...axis)
    if(!length||!Number.isFinite(length))throw Error('Invalid axis: '+name)
    direction=Float32Array.from(axis,x=>x/length)
  }
  const local=new Float32Array(4)
  function read({joints}:Stages[string]){
    const q=Float32Array.from(world?joints[driver].worldRotation:joints[driver].rotation)
    const a=direction?new Float32Array(3):q
    if(direction)rotate(a,0,q,0,direction,0)
    const b=new Float32Array([0,0,0,1])
    for(const joint of response){
      local.set(joints[joint].rotation)
      multiply(b,0,b,0,local,0)
    }
    // Normalize in double precision so a static Float32 pose reads as zero.
    return [a,b].map(v=>{
      const n=Math.hypot(...v)
      return Array.from(v,x=>x/n)
    })
  }
  return {name,minimum,ratio,read}
}

// Angular diameter catches reversals without accumulating small oscillations.
function excursion(rows:number[][][],key:number,start:number,end:number){
  const width=rows[0][key].length
  let cosine=1
  for(let i=start;i<end;i++)for(let j=i+1;j<=end;j++){
    const a=rows[i][key],b=rows[j][key]
    let dot=0
    for(let k=0;k<width;k++)dot+=a[k]*b[k]
    cosine=Math.min(cosine,width===4?Math.abs(dot):dot)
  }
  return Math.acos(Math.max(-1,cosine))*(width===4?2:1)
}

/** Fixed-rate offline review. Samples are retained until the centred window closes.
 * Pass cut=true on the first frame of a new segment. Flush after the last frame. */
export function createCoordinationAnalysis(rig:Skeleton,rules:readonly CoordinationRule[],dt:number){
  if(!(dt>0&&Number.isFinite(dt)))throw Error('Invalid coordination timestep')
  const radius=Math.max(1,Math.round(.125/dt)),pad=Math.round(.1/dt)
  const checks=rules.map(rule=>compile(rig,rule))
  if(new Set(checks.map(c=>c.name)).size!==checks.length)throw Error('Duplicate coordination name')
  const bones=[...new Set(rules.flatMap(rule=>[rule.driver,...rule.response]))]
  const history:{frame:number,stages:Stages,final:number[][][]}[]=[]
  let cursor=0
  function measure(out:CoordinationMeasurement[]){
    const {frame,stages}=history[cursor]
    const start=Math.max(0,cursor-radius),end=Math.min(history.length-1,cursor+radius)
    if(end-start>=radius)for(const [index,rule] of checks.entries()){
      const window=history.map(h=>h.final[index])
      const driver=excursion(window,0,start,end)
      const response=excursion(window,1,0,window.length-1)
      const item:CoordinationMeasurement={frame,name:rule.name,driver,response,
        first:history[start].frame,last:history[end].frame,from:history[0].frame,to:history.at(-1)!.frame}
      out.push(item)
      if(driver<rule.minimum||response>=rule.ratio*driver)continue
      const evidence:Record<string,[number,number]>=Object.create(null)
      for(const name of Object.keys(stages)){
        if(!history.every(h=>Object.hasOwn(h.stages,name)))continue
        const rows=name==='final'?window:history.map(h=>rule.read(h.stages[name]))
        evidence[name]=[excursion(rows,0,start,end),excursion(rows,1,0,rows.length-1)]
      }
      item.evidence=evidence
    }
    if(++cursor>radius+pad){history.shift();cursor--}
  }
  function reset(){history.length=cursor=0}
  function flush(){
    const out:CoordinationMeasurement[]=[]
    while(cursor<history.length)measure(out)
    reset()
    return out
  }
  function add(frame:number,stages:Stages,cut=false){
    const out=cut?flush():[]
    if(!checks.length)return out
    for(const bone of bones)if(!Object.hasOwn(stages.final.joints,bone))throw Error('Untracked coordination bone: '+bone)
    history.push({frame,stages,final:checks.map(rule=>rule.read(stages.final))})
    if(history.length>cursor+radius+pad)measure(out)
    return out
  }
  return {bones,add,flush,reset}
}
