import {controls} from './controls.ts'
import type {MoveInput} from './controller.ts'
import {demo,duration} from './demo.ts'
import {studio,views,type Mode} from './studio.ts'

const capture=new URLSearchParams(location.search).has('capture')
document.body.classList.toggle('capture',capture)
const status=document.querySelector('p')!

async function start(){
  const canvas=document.querySelector('canvas')!
  const scene=await studio(canvas)
  const reticle=document.getElementById('reticle')!
  const weapons=document.querySelectorAll('#weapons button')
  function updateHud(visible:Mode){
    const actor=scene.actors[visible==='female'?1:0].controller
    reticle.hidden=!actor.aiming||actor.weapon!=='carbine'
    for(const button of weapons)button.setAttribute('aria-pressed',String(button.id===actor.weapon))
  }
  let tick=0
  // Centre the recorded 11 × 16 m path, leaving both lanes clear.
  const demoStart={x:-5.5,z:3.85,yaw:0}
  let startPoint=demoStart,driver:Mode='demo'
  function rewind(){
    tick=0
    scene.reset(startPoint.x,startPoint.z,startPoint.yaw)
  }
  function seek(target:number,inputs?:readonly MoveInput[]){
    if(target<tick)rewind()
    while(tick<target){
      scene.step(driver,inputs?inputs[tick]:demo(tick))
      tick++
    }
  }
  status.hidden=true
  if(capture){
    rewind()
    let inputs:readonly MoveInput[]|undefined
    function trajectory(samples?:readonly MoveInput[],start=demoStart,actor:Mode='demo'){
      inputs=samples
      startPoint=start
      driver=actor
      rewind()
    }
    function frame(target:number,view:keyof typeof views,visible:Mode='demo'){
      if(!Number.isInteger(target)||target<0||target>(inputs?.length??duration))throw RangeError('Invalid frame')
      if(!Object.hasOwn(views,view))throw RangeError('Invalid view')
      if(visible!=='demo'&&!scene.actors.some(actor=>actor.kind===visible))throw RangeError('Invalid mode')
      seek(target,inputs)
      scene.render(visible,view)
      updateHud(visible)
    }
    Object.assign(window,{studio:{duration,frame,trajectory,responsiveness:(v:number)=>scene.setResponsiveness(v)}})
    return
  }

  const labels=document.querySelectorAll<HTMLOutputElement>('figcaption output')
  const pause=document.querySelector<HTMLButtonElement>('#pause')!
  const slider=document.querySelector<HTMLInputElement>('#frame')!
  const feel=document.querySelector<HTMLInputElement>('#feel')!
  const feelValue=document.querySelector<HTMLOutputElement>('#feel-value')!
  const speed=document.querySelector<HTMLSelectElement>('#speed')!
  const clock=document.querySelector('time')!
  const buttons=document.querySelectorAll('#modes button')
  const camera={...views.audience}
  const view=document.querySelector<HTMLSelectElement>('#view')!
  let preset:keyof typeof views='audience'
  let mode:Mode='demo',paused=false,character:Mode='male'
  function updateFeel(){
    const pct=feel.valueAsNumber
    scene.setResponsiveness(pct/100)
    const tag=pct<25?'Grounded':pct<75?'Balanced':'Snappy'
    feelValue.value=tag+' '+pct+'%'
  }
  feel.oninput=updateFeel
  updateFeel()
  function setView(name:keyof typeof views){
    preset=name
    view.value=name
    Object.assign(camera,views[name])
    if(mode!=='demo'&&name!=='audience'&&name!=='overview')camera.yaw-=scene.heading
  }
  view.onchange=()=>{
    if(view.value==='audience'||view.value==='rear'||view.value==='side'||view.value==='front'||view.value==='overview')setView(view.value)
  }
  slider.max=String(duration)
  function toggle(){
    paused=!paused
    pause.textContent=paused?'Resume':'Pause'
  }
  function reset(){
    startPoint=mode==='demo'?demoStart:{x:0,z:0,yaw:0}
    rewind()
    controlsState.clear()
    setView(mode==='demo'?'audience':'rear')
    if(paused)toggle()
  }
  function select(next:Mode,takeOver=false){
    mode=next
    if(mode!=='demo')character=mode
    for(const button of buttons)button.setAttribute('aria-pressed',String(button.id===mode))
    for(const [i,{kind}] of scene.actors.entries())labels[i].parentElement!.hidden=mode!=='demo'&&kind!==mode
    canvas.ariaLabel=mode==='demo'?'Male and female characters side by side':mode+' character'
    speed.hidden=slider.hidden=mode!=='demo'
    document.getElementById('touch')!.hidden=mode==='demo'
    if(!takeOver)reset()
    else{
      if(preset!=='audience'&&preset!=='overview')camera.yaw-=scene.heading
      if(paused)toggle()
    }
  }
  const controlsState=controls(document.querySelector('main')!,camera,toggle,reset,()=>{
    if(mode==='demo')select(character,true)
  })
  for(const option of ['demo','male','female'] as const){
    document.getElementById(option)!.onclick=()=>select(option)
  }
  pause.onclick=toggle
  document.getElementById('reset')!.onclick=reset
  slider.oninput=()=>{
    if(!paused)toggle()
    seek(slider.valueAsNumber)
  }
  select('demo')
  let last=performance.now(),accumulator=0
  function animate(now:number){
    const rate=mode==='demo'?Number(speed.value):1
    accumulator+=paused?0:Math.min((now-last)*.06,6)*rate
    last=now
    while(accumulator>=1){
      if(preset==='overview'&&controlsState.aiming())setView('rear')
      const input=controlsState.input()
      if(mode==='demo'&&tick===duration)rewind()
      scene.step(mode,mode==='demo'?demo(tick):input)
      tick++
      accumulator--
    }
    scene.render(mode,preset,camera)
    updateHud(mode)
    for(const [i,{kind,controller}] of scene.actors.entries()){
      if(mode!=='demo'&&mode!==kind)continue
      const {take,speed}=controller
      const label=(controller.action??take.clip.name).replace('Fwd','').replace(/([A-Z])/g,' $1').replace(/(90|180)/,' $1°')
      labels[i].value=label+' · '+speed.toFixed(2)+' m/s'
    }
    slider.value=String(tick)
    clock.textContent=(tick/60).toFixed(2)+' s'+(mode==='demo'?' / '+(duration/60).toFixed(2)+' s':'')
    requestAnimationFrame(animate)
  }
  requestAnimationFrame(animate)
}

start().catch(error=>{
  status.hidden=false
  status.textContent='Could not start Motion Studio. '+error.message
  console.error(error)
})
