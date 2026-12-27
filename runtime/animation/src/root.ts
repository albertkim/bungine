import {multiply,rotate} from './math.ts'

export type RootMotion={translation:Float32Array,rotation:Float32Array}

export function cycle(time:number,duration:number){
  const ratio=time/duration,nearest=Math.round(ratio)
  const count=Math.abs(ratio-nearest)<=Number.EPSILON*Math.abs(ratio)?nearest:Math.floor(ratio)
  if(!Number.isSafeInteger(count)||Math.abs(count)>=Number.MAX_SAFE_INTEGER)throw Error('Time exceeds loop precision')
  return count
}

export function wrap(time:number,duration:number){
  const local=time-cycle(time,duration)*duration
  return local>=duration?0:Math.max(0,local)
}

function relative(a:RootMotion,b:RootMotion){
  const translation=new Float32Array(3),rotation=new Float32Array(4)
  for(let i=0;i<3;i++)translation[i]=b.translation[i]-a.translation[i]
  rotate(translation,0,a.rotation,0,translation,0,true)
  multiply(rotation,0,a.rotation,0,b.rotation,0,true)
  return {translation,rotation}
}

function append(a:RootMotion,b:RootMotion){
  const translation=new Float32Array(3),rotation=new Float32Array(4)
  rotate(translation,0,a.rotation,0,b.translation,0)
  for(let i=0;i<3;i++)translation[i]+=a.translation[i]
  multiply(rotation,0,a.rotation,0,b.rotation,0)
  return {translation,rotation}
}

// Compose full cycles as rigid transforms. A turning clip changes its travel direction each lap.
export function rootDelta(read:(time:number)=>RootMotion,duration:number,from:number,to:number,loop:boolean):RootMotion{
  if(!Number.isFinite(from)||!Number.isFinite(to))throw Error('Expected finite motion interval')
  if(!loop)return relative(read(from),read(to))
  const first=cycle(from,duration),last=cycle(to,duration)
  const a=read(from-first*duration),b=read(to-last*duration)
  if(first===last)return relative(a,b)
  const forward=to>from,start=read(forward?0:duration),end=read(forward?duration:0)
  let delta=relative(a,end),lap=relative(start,end)
  for(let n=Math.abs(last-first)-1;n>0;n=Math.floor(n/2)){
    if(n%2)delta=append(delta,lap)
    if(n>1)lap=append(lap,lap)
  }
  return append(delta,relative(start,b))
}
