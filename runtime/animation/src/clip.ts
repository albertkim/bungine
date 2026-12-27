import {copyPose,createPose,interpolateRotation,normalizeRotation,type Pose,type Skeleton} from './core.ts'
import {cycle,rootDelta,wrap} from './root.ts'

export type Track={
  name:string
  path:'translation'|'rotation'|'scale'|'curve'
  times:ArrayLike<number>
  values:ArrayLike<number>
  interpolation?:'linear'|'step'
}
export type ClipEvent={time:number,name:string,data?:unknown}
export type Clip={name:string,duration:number,tracks:readonly Track[],events?:readonly ClipEvent[]}
export type SampleOptions={loop?:boolean,inPlace?:string}

function bind(skeleton:Skeleton,clip:Clip){
  const {duration}=clip
  if(!Number.isFinite(duration)||duration<=0)throw Error('Expected positive clip duration')
  const seen=new Set<string>()
  const tracks=clip.tracks.map(({path,name,times,values,interpolation='linear'})=>{
    const id=path+':'+name
    if(seen.has(id))throw Error('Duplicate track '+id)
    seen.add(id)
    const curve=path==='curve'
    const index=curve?skeleton.curves.indexOf(name):skeleton.index(name)
    if(index<0)throw Error('Unknown curve '+name)
    const size=curve?1:path==='rotation'?4:3
    if(!['translation','rotation','scale','curve'].includes(path)||!['linear','step'].includes(interpolation)||
      !times.length||values.length!==size*times.length)throw Error('Invalid track '+id)
    const keys=Float64Array.from(times),data=Float32Array.from(values)
    if(times instanceof Float32Array&&keys[keys.length-1]===Math.fround(duration))keys[keys.length-1]=duration
    if(!data.every(Number.isFinite))throw Error('Nonfinite values for '+id)
    for(let i=0;i<keys.length;i++){
      if(!(keys[i]>=0&&keys[i]<=duration)||i&&keys[i]<=keys[i-1])throw Error('Unordered or out-of-range keys for '+id)
      if(size===4)normalizeRotation(data,i*size)
    }
    const field=curve?'curves':path==='translation'?'translations':path==='rotation'?'rotations':'scales'
    return {index,field,size,offset:index*size,keys,data,step:interpolation==='step'} as const
  })
  const events=(clip.events??[]).map(e=>{
    if(!e.name?.trim()||!(e.time>=0&&e.time<=duration))throw Error('Invalid clip event')
    return {...e}
  }).sort((a,b)=>a.time-b.time)
  function evaluate(channels:typeof tracks,t:number,out:Pose){
    for(const track of channels){
      const {keys,data,offset,field,size,step}=track
      let lo=0,hi=keys.length
      while(lo+1<hi){
        const mid=(lo+hi)>>>1
        if(keys[mid]<=t)lo=mid
        else hi=mid
      }
      const a=lo*size,b=hi*size,dst=out[field]
      if(step||t<=keys[lo]||hi===keys.length){
        for(let k=0;k<size;k++)dst[offset+k]=data[a+k]
      }else{
        const f=(t-keys[lo])/(keys[hi]-keys[lo])
        if(size===4)interpolateRotation(dst,offset,data,a,data,b,f)
        else for(let k=0;k<size;k++)dst[offset+k]=data[a+k]*(1-f)+data[b+k]*f
      }
    }
  }
  function sample(time:number,out=createPose(skeleton),options?:SampleOptions):Pose{
    if(!Number.isFinite(time))throw Error('Expected finite sample time')
    copyPose(skeleton.rest,out)
    evaluate(tracks,options?.loop?wrap(time,duration):time,out)
    if(options?.inPlace!==undefined){
      const i=rootIndex(skeleton,options.inPlace)
      for(let k=0;k<3;k++)out.translations[i*3+k]=skeleton.rest.translations[i*3+k]
      for(let k=0;k<4;k++)out.rotations[i*4+k]=skeleton.rest.rotations[i*4+k]
    }
    return out
  }
  const roots=new Map<number,typeof tracks>()
  let scratch:Pose|undefined
  return {
    sample,
    rootMotion(name:string,from:number,to:number,loop=false){
      const i=rootIndex(skeleton,name)
      if(!roots.has(i))roots.set(i,tracks.filter(t=>t.index===i&&(t.field==='translations'||t.field==='rotations')))
      const channels=roots.get(i)!,p=scratch??=createPose(skeleton)
      return rootDelta(time=>{
        evaluate(channels,time,p)
        return {translation:p.translations.slice(i*3,i*3+3),rotation:p.rotations.slice(i*4,i*4+4)}
      },duration,from,to,loop)
    },
    /** Intervals exclude the starting instant and include the ending instant, in either direction. */
    eventsBetween(from:number,to:number,loop=false){
      const result:ClipEvent[]=[]
      if(!Number.isFinite(from)||!Number.isFinite(to))throw Error('Expected finite event interval')
      if(!events.length||from===to)return result
      const forward=from<to
      const start=loop?cycle(Math.min(from,to),duration)-1:0
      const end=loop?cycle(Math.max(from,to),duration):0
      for(let c=start;c<=end;c++){
        for(const event of events){
          const stamp=event.time===duration?(c+1)*duration:c*duration+event.time
          const time=near(stamp,from)?from:near(stamp,to)?to:stamp
          if(forward?time>from&&time<=to:time<from&&time>=to)result.push({...event,time})
        }
      }
      return forward?result:result.reverse()
    }
  }
}
function rootIndex(skeleton:Skeleton,name:string){
  const i=skeleton.index(name)
  if(skeleton.parents[i]!==-1)throw Error('Expected a root joint: '+name)
  return i
}
function near(a:number,b:number){
  return Math.abs(a-b)<=Number.EPSILON*Math.max(Math.abs(a),Math.abs(b))
}

/** Bind and validate once per clip identity. Treat input clips as immutable. */
export function createAnimator(skeleton:Skeleton){
  const cache=new WeakMap<Clip,ReturnType<typeof bind>>()
  function bindClip(clip:Clip){
    let bound=cache.get(clip)
    if(!bound){
      bound=bind(skeleton,clip)
      cache.set(clip,bound)
    }
    return bound
  }
  return {
    skeleton,bind:bindClip,
    sample(clip:Clip,time:number,out?:Pose,options?:SampleOptions){
      return bindClip(clip).sample(time,out,options)
    }
  }
}
