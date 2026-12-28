const stage=document.querySelector('main')!
const canvas=document.querySelector('canvas')!
const scene=document.querySelector<HTMLSelectElement>('#scene')!
const shot=document.querySelector<HTMLSelectElement>('#shot')!
const motionBtn=document.querySelector<HTMLButtonElement>('#motion')!
const full=document.querySelector<HTMLButtonElement>('#full')!
const run=document.querySelector<HTMLButtonElement>('#run')!
const save=document.querySelector<HTMLButtonElement>('#save')!
const notice=document.querySelector('#notice')!
const hardware=document.querySelector('#hardware')!
const live=document.querySelector('#live')!
const report=document.querySelector('#report')!
const variant=document.querySelector<HTMLSelectElement>('#variant')!
const url=new URL(location.href)
const id=url.searchParams.get('scene')??'lighting'
const lightingVariants=[
  new Option('Baked lighting','baked'),
  new Option('Placement AO','ao'),
  new Option('Surface effects','effects'),
  new Option('Bare surfaces','bare')
]
if(id==='lighting')for(const option of lightingVariants)variant.add(option)
if(id==='redwood')variant.add(new Option('Stream fine maps (1 slot)','streaming'))
const initialVariant=id==='lighting'?'baked':'default'
variant.value=url.searchParams.get('variant')??initialVariant
if(variant.selectedIndex<0)variant.value=initialVariant
variant.onchange=()=>{
  url.searchParams.set('variant',variant.value)
  location.assign(url)
}
let motionOn=url.searchParams.get('motion')==='on'
function syncMotionUI(){
  motionBtn.textContent=motionOn?'Motion: on':'Motion: off'
  motionBtn.setAttribute('aria-pressed',String(motionOn))
}
syncMotionUI()

const options={
  temporal:variant.value!=='temporal-off',
  graphics:{
    fineMapSlots:variant.value==='streaming'?1:0,
    ssao:variant.value==='ssao',
    msaa:variant.value==='msaa'?4 as const:1 as const,
    reflectionIntensity:variant.value==='reflections-off'?0:35,
    textureCompression:variant.value==='compression-off'?'none' as const:'auto' as const,
    materialBudgetMiB:variant.value==='compression-off'?512:256,
  }
}
const warmupMs=3000,measureMs=10000
const hint=`${warmupMs/1000} s warmup · ${measureMs/1000} s measurement`

// Scale the preview independently of the renderer's client-size input.
function fit(){
  const width=1920*Math.ceil(1/devicePixelRatio),height=width*9/16
  canvas.style.width=width+'px'
  canvas.style.height=height+'px'
  canvas.style.setProperty('--fit',String(Math.min(stage.clientWidth/width,stage.clientHeight/height)))
}
new ResizeObserver(fit).observe(stage)
fit()
scene.value=id
scene.onchange=()=>{
  url.searchParams.set('scene',scene.value)
  url.searchParams.delete('shot')
  url.searchParams.delete('variant')
  location.assign(url)
}

function fail(error:unknown){
  notice.textContent=error instanceof Error?error.message:String(error)
  notice.removeAttribute('hidden')
  run.disabled=shot.disabled=true
  scene.disabled=false
  report.textContent=live.textContent=''
}

function summary(values:number[]){
  if(!values.length)return null
  const sorted=[...values].sort((a,b)=>a-b)
  const percentile=(fraction:number)=>sorted[Math.ceil(fraction*sorted.length)-1]
  return {count:values.length,p50:percentile(.5),p95:percentile(.95)}
}

async function start(){
  if(id!=='lighting'&&id!=='grasslands'&&id!=='redwood')throw Error('Unknown scene. Choose a scene above.')
  const view=id==='lighting'?await (await import('./lighting/index')).load(id,variant.value):await (await import('./nature/index')).load(id)
  view.cameras.forEach((_,index)=>shot.add(new Option(`Shot ${index+1}`,String(index+1))))
  shot.value=url.searchParams.get('shot')??'1'
  if(shot.selectedIndex<0)shot.selectedIndex=0
  const {renderer,draw}=await view.create(canvas,options)
  renderer.setDynamicResolution(false)
  const {adapterInfo,samples}=renderer
  const {vendor,architecture,device,description}=adapterInfo
  const gpu=description||[vendor,architecture,device].filter(Boolean).join(' ')||'GPU name unavailable'
  const camera=()=>view.cameras[shot.selectedIndex]
  const startedAt=performance.now()
  draw(camera(),0,motionOn)
  notice.setAttribute('hidden','')
  full.hidden=!document.fullscreenEnabled
  full.onclick=()=>stage.requestFullscreen()
  const texMode=renderer.materialTextureBytes>1024
    ?`${renderer.compressedMaterials?'BC7/BC5':'RGBA8'} ${renderer.materialBaseSize}px${renderer.materialFineSize?` + ${renderer.materialFineSize}px`:''}`
    :'Untextured'
  hardware.textContent=`${gpu} · ${canvas.width} × ${canvas.height} · ${samples===1?'MSAA off':'4\u00d7 MSAA'} · ${texMode}`

  const panel=document.querySelector<HTMLElement>('#maps')!
  document.querySelector<HTMLButtonElement>('#textures')!.hidden=!renderer.materialTextureSets
  function showMaps(){
    const {baseSize,requestedSlots,capacity,slotsBudgetLimited,materials}=renderer.inspectMaterials()
    panel.querySelector('p')!.textContent='Albedo and normal map widths in pixels. Base and ORM maps use '+baseSize+' px.'+
      (requestedSlots?' Streaming slots '+capacity+' of '+requestedSlots+(slotsBudgetLimited?' (memory budget)':''):'')
    const body=panel.querySelector('tbody')!
    body.replaceChildren()
    for(const m of materials){
      const row=body.insertRow()
      if(m.reasons.length)row.className='reduced'
      const status=[m.state,...m.packed?['packed']:[],...m.reasons].join(' · ').replaceAll('-',' ')
      for(const value of [m.id,m.requested,m.allocated,m.resident,status])row.insertCell().textContent=String(value)
    }
  }
  panel.ontoggle=()=>{if(panel.matches(':popover-open'))showMaps()}

  let benchmark:((now:number)=>void)|undefined
  function idle(message:string){
    benchmark=undefined
    run.disabled=shot.disabled=scene.disabled=variant.disabled=motionBtn.disabled=false
    report.textContent=message
  }
  idle(hint)
  shot.onchange=()=>{
    url.searchParams.set('shot',shot.value)
    history.replaceState(null,'',url)
    save.hidden=true
    idle(hint)
  }
  motionBtn.onclick=()=>{
    motionOn=!motionOn
    syncMotionUI()
    if(motionOn)url.searchParams.set('motion','on')
    else url.searchParams.delete('motion')
    history.replaceState(null,'',url)
    save.hidden=true
    idle(hint)
  }
  document.addEventListener('visibilitychange',()=>{
    if(document.hidden&&benchmark)idle('Benchmark cancelled. Keep this tab visible during the run.')
  })

  run.onclick=()=>{
    run.disabled=shot.disabled=scene.disabled=variant.disabled=motionBtn.disabled=save.hidden=true
    const {width,height}=canvas
    const start=performance.now()
    const frameMs:number[]=[],gpuMs:number[]=[]
    let measuredAt=0,previous=0,lastSample=0,countdown=0
    benchmark=now=>{
      if(width!==canvas.width||height!==canvas.height)return idle('Render size changed. Run again.')
      if(now-start<warmupMs){
        const seconds=Math.ceil((warmupMs-now+start)/1000)
        if(seconds!==countdown)report.textContent=`Warming up · ${seconds} s`
        countdown=seconds
        return
      }
      if(!measuredAt){
        measuredAt=previous=now
        lastSample=(renderer.gpuSample??0)+1
      }else{
        frameMs.push(now-previous)
        previous=now
        const {gpuSample,gpuMs:elapsed}=renderer
        if(gpuSample!==undefined&&gpuSample>lastSample&&elapsed!==undefined&&elapsed>0){
          gpuMs.push(elapsed)
          lastSample=gpuSample
        }
      }
      const durationMs=now-measuredAt
      if(durationMs<measureMs){
        const seconds=Math.ceil((measureMs-durationMs)/1000)
        if(seconds!==countdown)report.textContent=`Measuring · ${seconds} s`
        countdown=seconds
        return
      }
      const fps=frameMs.length*1000/durationMs
      const frame=summary(frameMs)!,timing=summary(gpuMs)
      const result={
        scene:id,variant:variant.value,motion:motionOn,options,shot:Number(shot.value),camera:camera(),url:location.href,
        timestamp:new Date().toISOString(),browser:navigator.userAgent,
        adapter:{vendor,architecture,device,description},width,height,samples,
        compressedMaterials:renderer.compressedMaterials,
        textures:renderer.inspectMaterials(),
        materialTextureBytes:renderer.materialTextureBytes,
        memory:renderer.memory,
        fineMapStats:renderer.fineMapStats,
        stats:{...renderer.stats},
        warmupMs:measuredAt-start,durationMs,fps,frame,gpu:timing,frameMs,gpuMs,
      }
      save.onclick=()=>{
        const link=document.createElement('a')
        link.href=URL.createObjectURL(new Blob([JSON.stringify(result,null,2)],{type:'application/json'}))
        link.download=`bungine-${id}-${result.shot}.json`
        link.click()
        setTimeout(()=>URL.revokeObjectURL(link.href),1000)
      }
      save.hidden=false
      idle(`${frame.count} frames · ${fps.toFixed(1)} FPS · p95 ${frame.p95.toFixed(2)} ms\n`+
        (timing?`${timing.count} GPU samples · p50 ${timing.p50.toFixed(2)} ms · p95 ${timing.p95.toFixed(2)} ms`:'GPU timings unavailable'))
    }
  }

  let last=performance.now(),frames=0
  function render(now:number){
    try{
      draw(camera(),(now-startedAt)/1000,motionOn)
      benchmark?.(now)
      frames++
      if(now-last>=500){
        const {gpuMs,stats,memory}=renderer
        const timing=gpuMs?`${gpuMs.toFixed(2)} ms GPU`:'GPU timing unavailable'
        live.textContent=`${(frames*1000/(now-last)).toFixed(1)} FPS live · ${timing} · ${stats.triangles.toLocaleString()} triangles \u00b7 ${(memory.materials/1048576).toFixed(1)} MiB maps (${(memory.total/1048576).toFixed(1)} MiB VRAM)`
        const fine=renderer.fineMapStats
        if(fine){
          if(panel.matches(':popover-open'))showMaps()
          const state=fine.loading?'Loading '+fine.loading:fine.resident.join(', ')||'Base maps'
          live.textContent+=` · ${state} · ${fine.evictions} evictions`+(fine.failures?' · '+fine.failures+' failed':'')
        }
        last=now
        frames=0
      }
      requestAnimationFrame(render)
    }catch(error){
      benchmark=undefined
      fail(error)
    }
  }
  requestAnimationFrame(render)
}
start().catch(fail)
