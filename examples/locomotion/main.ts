import {controls,type OrbitCamera} from './controls.ts'
import type {Kind} from './rig.ts'
import type {PostureKey,PostureProfile} from './posture.ts'
import {studio} from './studio.ts'

const status=document.querySelector('p')!
const button=(id:string)=>document.querySelector<HTMLButtonElement>('#'+id)!
const views={
  rear:{yaw:Math.PI,pitch:-.18,distance:1},front:{yaw:0,pitch:-.18,distance:1},
  side:{yaw:-Math.PI/2,pitch:-.18,distance:1},overview:{yaw:Math.PI-.46,pitch:-.91,distance:1}
}

async function start(){
  const canvas=document.querySelector('canvas')!
  const scene=await studio(canvas)
  status.hidden=true
  if(new URLSearchParams(location.search).has('capture')){
    document.body.classList.add('capture')
    Object.assign(window,{studio:scene})
    return
  }
  const camera:OrbitCamera={...views.rear}
  const view=document.querySelector<HTMLSelectElement>('#view')!
  const feel=document.querySelector<HTMLInputElement>('#feel')!
  const value=document.querySelector<HTMLOutputElement>('#feel-value')!
  const label=document.querySelector<HTMLOutputElement>('figcaption output')!
  const paces=document.querySelectorAll('#paces button')
  const weapons=document.querySelectorAll('#weapons button')
  const reticle=document.getElementById('reticle')!
  const tuner=document.getElementById('tuner')!
  const tunerTitle=document.getElementById('tuner-title')!
  const riseSpeed=document.querySelector<HTMLInputElement>('#rise-speed')!
  const knobs=[...tuner.querySelectorAll<HTMLInputElement>('input[data-knob]')]
  let kind:Kind='male',paused=false,crouch=false,tunerWeapon:PostureKey='unarmed'
  const knobFormat=(k:keyof PostureProfile,v:number)=>
    k.endsWith('Deg')?Math.round(v)+'°':k==='speedScale'||k==='inertiaScale'?v.toFixed(2)+'×':k==='runStanceHold'?Math.round(v*100)+'%':Math.round(v*100)+'cm'
  function syncTuner(weapon:PostureKey){
    tunerWeapon=weapon
    const p=scene.controller.posture.profiles[weapon]
    tunerTitle.textContent=weapon[0].toUpperCase()+weapon.slice(1)+' Stance'
    for(const input of knobs){
      const key=input.dataset.knob as keyof PostureProfile
      input.value=String(p[key])
      input.nextElementSibling!.textContent=knobFormat(key,p[key])
    }
    const rs=scene.controller.posture.recoverySpeed
    riseSpeed.value=String(rs)
    riseSpeed.nextElementSibling!.textContent=rs.toFixed(2)+' m/s'
  }
  riseSpeed.oninput=()=>{
    const val=riseSpeed.valueAsNumber
    scene.controller.posture.recoverySpeed=val
    riseSpeed.nextElementSibling!.textContent=val.toFixed(2)+' m/s'
  }
  riseSpeed.onkeydown=e=>{if(e.key.startsWith('Arrow'))e.stopPropagation()}
  for(const input of knobs){
    input.oninput=()=>{
      const key=input.dataset.knob as keyof PostureProfile
      const val=input.valueAsNumber
      scene.controller.posture.profiles[tunerWeapon][key]=val
      input.nextElementSibling!.textContent=knobFormat(key,val)
    }
    input.onkeydown=e=>{if(e.key.startsWith('Arrow'))e.stopPropagation()}
  }
  tuner.addEventListener('pointerdown',e=>e.stopPropagation())
  tuner.addEventListener('wheel',e=>e.stopPropagation())
  button('stance').onclick=()=>{
    tuner.hidden=!tuner.hidden
    button('stance').setAttribute('aria-pressed',String(!tuner.hidden))
    if(!tuner.hidden)syncTuner(scene.controller.weapon)
  }
  button('tuner-reset').onclick=()=>{
    scene.controller.posture.resetPreset(tunerWeapon)
    syncTuner(tunerWeapon)
  }
  function toggle(){
    paused=!paused
    button('pause').textContent=paused?'Resume':'Pause'
  }
  function setCrouch(next:boolean){
    crouch=next
    button('crouch').setAttribute('aria-pressed',String(next))
  }
  function setFeel(){
    const n=feel.valueAsNumber
    scene.controller.responsiveness=n/100
    value.value=(n<25?'Grounded ':n>75?'Snappy ':'Balanced ')+n+'%'
  }
  function reset(){
    scene.reset(kind)
    setFeel()
    setCrouch(false)
    inputs.clear()
    view.value='rear'
    Object.assign(camera,views.rear)
    if(paused)toggle()
  }
  function switchActor(next:Kind){
    const {x,z,yaw}=scene.controller
    kind=next
    scene.reset(kind,x,z,yaw)
    setFeel()
    for(const b of document.querySelectorAll('#modes button'))b.setAttribute('aria-pressed',String(b.id===kind))
    canvas.ariaLabel=kind+' character on the motion course'
    document.querySelector('strong')!.textContent=kind==='male'?'Male · Trainers':'Female · Heels'
  }
  const inputs=controls(document.querySelector('main')!,camera,toggle,reset,()=>{})
  button('male').onclick=()=>switchActor('male')
  button('female').onclick=()=>switchActor('female')
  button('pause').onclick=toggle
  button('reset').onclick=reset
  button('crouch').onclick=()=>setCrouch(!crouch)
  window.addEventListener('keydown',e=>{
    if(e.code==='KeyC'&&!e.repeat&&!e.ctrlKey&&!e.metaKey)setCrouch(!crouch)
  })
  view.onchange=()=>{
    const preset=view.value
    if(preset==='rear'||preset==='front'||preset==='side'||preset==='overview'){
      Object.assign(camera,views[preset])
      if(preset!=='overview')camera.yaw-=scene.controller.yaw
    }
  }
  feel.oninput=setFeel
  feel.onkeydown=e=>{if(e.key.startsWith('Arrow'))e.stopPropagation()}
  switchActor('male')
  reset()
  let last=performance.now(),accumulator=0
  function animate(now:number){
    accumulator+=paused?0:Math.min((now-last)*.06,6)
    last=now
    while(accumulator>=1){
      if(inputs.aiming()&&view.value==='overview'){
        view.value='rear'
        Object.assign(camera,views.rear)
      }
      const input=inputs.input()
      if(button(input.gait).ariaPressed!=='true'){
        for(const pace of paces)pace.ariaPressed=String(pace.id===input.gait)
      }
      if(crouch)input.facingYaw=Math.PI-camera.yaw
      scene.step({...input,crouch})
      accumulator--
    }
    scene.render(camera,undefined,view.value==='overview')
    const c=scene.controller
    if(c.weapon!==tunerWeapon)syncTuner(c.weapon)
    reticle.hidden=!c.aiming||c.weapon!=='carbine'
    for(const b of weapons)b.setAttribute('aria-pressed',String(b.id===c.weapon))
    const name=c.action??c.take.clip.name
    label.value=name.replace(/([A-Z])/g,' $1')+' · '+c.speed.toFixed(2)+' m/s'
    requestAnimationFrame(animate)
  }
  requestAnimationFrame(animate)
}

start().catch(error=>{
  status.hidden=false
  status.textContent='Could not start Motion Studio. '+error.message
  console.error(error)
})
