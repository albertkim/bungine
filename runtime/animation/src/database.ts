import {wrap} from './root.ts'
import type {Clip} from './clip.ts'
import type {Skeleton} from './core.ts'
import {clipSignature,compileFeatures,motionRange,rigSignature,type MotionHeader,type MotionInput} from './features.ts'
import {createScorer} from './scoring.ts'
import type {MotionMatch} from './matching.ts'

export type SearchSettings={
  weights?:Partial<Record<'positions'|'velocities'|'curves'|'trajectory'|'elevation'|'facing',number>>
  eligible?:(clip:Clip,time:number)=>boolean
  /** Supply the current playback time advanced to the query instant. */
  continuation?:{clipId:string,time:number}
  transitionCost?:number
  diagnostics?:boolean
}
export type MotionSelection=MotionMatch & {continued:boolean,loop:boolean,costs?:Record<string,number>}

function readHeader(bytes:Uint8Array){
  const view=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength)
  if(bytes.length<8||view.getUint32(0)!==0x424d4d31)throw Error('Expected BMM1 motion database')
  const length=view.getUint32(4,true),offset=8+Math.ceil(length/4)*4
  if(offset>=bytes.length)throw Error('Truncated motion database')
  const header:MotionHeader=JSON.parse(new TextDecoder('utf-8',{fatal:true}).decode(bytes.subarray(8,8+length)))
  if(!header?.schema||!Array.isArray(header.clips)||!header.clips.length)throw Error('Invalid motion header')
  return {header,view,offset}
}

/** Load a baked feature table once. Each actor supplies its own pose history and playback cursor. */
export function loadMotionDatabase(bytes:Uint8Array,skeleton:Skeleton,clips:readonly Clip[],{indexed=false}={}){
  const {header,view,offset}=readHeader(bytes)
  if(header.rig!==rigSignature(skeleton))throw Error('Motion database rig mismatch')
  const {schema}=header
  const {stride,groups,pack}=compileFeatures(skeleton,schema)
  const library=new Map(clips.map(c=>[c.name,c]))
  if(library.size!==clips.length)throw Error('Duplicate clip name')
  let size=0
  const ranges=header.clips.map(({name,signature,steps,loop})=>{
    const clip=library.get(name)
    if(!clip||typeof loop!=='boolean'||clipSignature(clip)!==signature)throw Error('Missing, duplicate or stale motion clip: '+name)
    library.delete(name)
    const range=motionRange(schema,clip.duration,loop,steps)
    const start=size
    size+=range.count
    return {clip,start,loop,...range}
  })
  if(offset+size*stride*4!==bytes.length)throw Error('Motion feature table length mismatch')
  const data=new Float32Array(size*stride),query=new Float32Array(stride)
  for(let i=0;i<data.length;i++){
    data[i]=view.getFloat32(offset+4*i,true)
    if(!Number.isFinite(data[i]))throw Error('Invalid motion feature')
  }
  const scorer=createScorer(data,stride,groups,indexed)
  const byName=new Map(ranges.map(r=>[r.clip.name,r]))
  const owners=new Uint32Array(size)
  ranges.forEach((r,i)=>owners.fill(i,r.start,r.start+r.count))
  function sampleTime(index:number){
    const r=ranges[owners[index]]
    return r.timeAt(r.first+index-r.start)
  }
  function select(input:MotionInput,settings:SearchSettings):MotionSelection|null{
    pack(input,query,0)
    const {eligible,continuation,transitionCost,diagnostics,weights={}}=settings
    let current:number|undefined,time=0
    if(continuation){
      const range=byName.get(continuation.clipId)
      if(!range||!Number.isFinite(continuation.time))throw Error('Invalid motion continuation')
      const {start,first,count,step,loop,clip:{duration}}=range
      time=continuation.time
      if(loop){
        time=wrap(time,duration)
        current=start+Math.round(time/step)%count
      }else if(range.contains(time)){
        current=start+Math.min(count-1,Math.round(time/step)-first)
      }
      if(current!==undefined&&eligible&&!eligible(range.clip,time))current=undefined
    }
    const result=scorer.search(query,weights,{
      continuation:current,transitionCost,diagnostics,
      eligible:eligible?i=>i===current||eligible(ranges[owners[i]].clip,sampleTime(i)):undefined
    })
    if(!result)return null
    const {index}=result,{clip,loop}=ranges[owners[index]]
    const continued=index===current
    return {...result,clip,loop,continued,time:continued?time:sampleTime(index)}
  }
  // Each database reuses its feature and score scratch. Filters cannot recursively use it.
  let searching=false
  function search(input:MotionInput,settings:SearchSettings={}){
    if(searching)throw Error('Recursive motion search')
    searching=true
    try{return select(input,settings)}
    finally{searching=false}
  }
  return {size,search}
}
