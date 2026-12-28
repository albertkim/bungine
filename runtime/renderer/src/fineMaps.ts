import type {Draw,V} from './api'

type Transfer={layer:number,controller:AbortController}
type Resident={layer:number,fade:number}
type Upload=(layer:number,slice:number,nextFrame:()=>Promise<void>,signal:AbortSignal)=>Promise<void>

export function fineMapStream(slots:number,stagingBytes:number,upload:Upload,publish:(layer:number,value:number)=>void){
  const residents=Array.from<Resident|undefined>({length:slots})
  const scores=new Map<number,number>(),failed=new Set<number>()
  let transfer:Transfer|undefined,resume:(()=>void)|undefined
  let uploads=0,cancellations=0,evictions=0,failures=0,last=0

  function score(layer:number,draw:Draw,eye:V,priority=1){
    if(failed.has(layer))return
    const {p,s}=draw
    const distance=Math.hypot(p[0]-eye[0],p[1]-eye[1],p[2]-eye[2])
    const value=priority*Math.max(...s)/Math.max(.01,distance)
    if(value>(scores.get(layer)??0))scores.set(layer,value)
  }

  function cancel(){
    if(!transfer||transfer.controller.signal.aborted)return
    transfer.controller.abort()
    cancellations++
    resume?.()
  }

  async function start(layer:number,slice:number){
    const controller=new AbortController()
    transfer={layer,controller}
    const {signal}=controller
    async function nextFrame(){
      signal.throwIfAborted()
      await new Promise<void>(resolve=>{resume=resolve})
      signal.throwIfAborted()
    }
    try{
      await upload(layer,slice,nextFrame,signal)
      if(signal.aborted)return
      residents[slice]={layer,fade:0}
      uploads++
    }catch(error){
      if(signal.aborted)return
      failed.add(layer)
      failures++
      console.warn('Fine maps unavailable',error)
    }finally{
      transfer=undefined
      resume=undefined
    }
  }

  function update(){
    const now=performance.now(),step=Math.min(.25,(now-last)/180)
    last=now
    // Keep a close contest stable, including while the winning layer decodes.
    function favor(layer:number){
      if(scores.has(layer))scores.set(layer,scores.get(layer)!*1.2)
    }
    for(const item of residents)if(item)favor(item.layer)
    if(transfer)favor(transfer.layer)
    const wanted=new Set([...scores.keys()].sort((a,b)=>scores.get(b)!-scores.get(a)!).slice(0,slots))
    scores.clear()
    if(transfer&&!wanted.has(transfer.layer))cancel()
    for(const [slice,item] of residents.entries()){
      if(!item)continue
      const keep=wanted.delete(item.layer)
      const fade=Math.max(0,Math.min(1,item.fade+(keep?step:-step)))
      if(!keep&&fade===0){
        // Queue lookup retirement before any subsequent writes to this slice.
        publish(item.layer,-1)
        residents[slice]=undefined
        evictions++
      }else if(fade!==item.fade){
        item.fade=fade
        publish(item.layer,(Math.round(fade*255)<<16)|slice)
      }
    }
    if(transfer){
      resume?.()
      resume=undefined
    }else{
      const slice=residents.indexOf(undefined)
      const layer=wanted.values().next().value
      if(slice>=0&&layer!==undefined)void start(layer,slice)
    }
  }

  function stats(id:(layer:number)=>string){
    return {slots,stagingBytes,uploads,cancellations,evictions,failures,
      resident:residents.flatMap(item=>item?[id(item.layer)]:[]),
      loading:transfer?id(transfer.layer):undefined}
  }
  function inspect(layer:number){
    const item=residents.find(r=>r?.layer===layer)
    if(item)return {state:item.fade===1?'resident':'fading',fade:item.fade}
    const loading=transfer?.layer===layer&&!transfer.controller.signal.aborted
    return {state:failed.has(layer)?'failed':loading?'loading':'base-only',fade:0}
  }
  return {score,update,stats,inspect,dispose:cancel}
}
