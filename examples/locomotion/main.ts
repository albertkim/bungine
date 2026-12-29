import {controls,type OrbitCamera} from './controls.ts'
import type {Kind} from './rig.ts'
import type {PostureKey,PostureProfile} from './posture.ts'
import {studio} from './studio.ts'

const status=document.querySelector('p[role=status]')! as HTMLElement
const button=(id:string)=>document.querySelector<HTMLButtonElement>('#'+id)!
const views={
  rear:{yaw:Math.PI,pitch:-.18,distance:1},front:{yaw:0,pitch:-.18,distance:1},
  side:{yaw:-Math.PI/2,pitch:-.18,distance:1},overview:{yaw:Math.PI-.46,pitch:-.91,distance:1}
}
type ViewKey=keyof typeof views

function movementLabel(action:string|undefined,clipName:string,family:string|undefined,crouch:boolean,aiming:boolean,speed:number){
  if(action){
    if(action.includes('Slash'))return 'Slash'
    if(action.includes('Draw')||action.includes('Equip'))return 'Equip'
    if(action.includes('Holster'))return 'Holster'
    if(action.includes('Pickup')||action.includes('Swap'))return 'Pick up'
    return action.replace(/([A-Z])/g,' $1').trim()
  }
  if(family==='traversal'){
    if(clipName.includes('Vault'))return 'Vault'
    if(clipName.includes('Clamber'))return 'Clamber'
    if(clipName==='drop')return 'Drop'
    return 'Jump'
  }
  if(speed<.08)return crouch?(aiming?'Crouch aim':'Crouch'):aiming?'Aim':'Idle'
  if(crouch)return aiming?'Crouch aim':speed<1.9?'Crouch walk':'Crouch jog'
  if(aiming)return speed>5.0?'Sprint':speed<1.6?'Aim walk':'Aim run'
  return speed<2.2?'Walk':speed<5.0?'Run':'Sprint'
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
  const actorButtons=[...document.querySelectorAll<HTMLButtonElement>('#actors button')]
  const weaponButtons=[...document.querySelectorAll<HTMLButtonElement>('#weapons button')]
  const viewButtons=[...document.querySelectorAll<HTMLButtonElement>('#views button')]
  const feel=document.querySelector<HTMLInputElement>('#feel')!
  const feelValue=document.querySelector<HTMLOutputElement>('#feel-value')!
  const telemetry=document.querySelector<HTMLOutputElement>('#telemetry')!
  const clipName=document.querySelector<HTMLOutputElement>('#clip-name')!
  const reticle=document.getElementById('reticle')!
  const inspector=document.getElementById('inspector')!
  const tunerTitle=document.getElementById('tuner-title')!
  const riseSpeed=document.querySelector<HTMLInputElement>('#rise-speed')!
  const shortcuts=document.getElementById('shortcuts')!
  const pickupLabel=document.querySelector('#pickup span')!
  const attackLabel=document.querySelector('#attack span')!
  const knobs=[...inspector.querySelectorAll<HTMLInputElement>('input[data-knob]')]
  let kind:Kind='male',activeView:ViewKey='rear',paused=false,crouch=false,tunerWeapon:PostureKey='unarmed'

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

  function setSidebar(open:boolean){
    inspector.hidden=!open
    button('sidebar-toggle').setAttribute('aria-pressed',String(open))
    if(open)syncTuner(scene.controller.weapon)
  }
  function setShortcuts(open:boolean){
    shortcuts.hidden=!open
    button('help-toggle').setAttribute('aria-pressed',String(open))
  }
  shortcuts.addEventListener('pointerdown',e=>e.stopPropagation())
  shortcuts.addEventListener('mousedown',e=>e.stopPropagation())
  shortcuts.addEventListener('mouseup',e=>e.stopPropagation())
  shortcuts.addEventListener('wheel',e=>e.stopPropagation())

  button('sidebar-toggle').onclick=()=>setSidebar(inspector.hidden)
  button('help-toggle').onclick=()=>setShortcuts(shortcuts.hidden)
  button('help-close').onclick=()=>setShortcuts(false)
  button('tuner-reset').onclick=()=>{
    scene.controller.posture.resetPreset(tunerWeapon)
    syncTuner(tunerWeapon)
  }

  function setView(preset:ViewKey,alignToActor=true){
    activeView=preset
    Object.assign(camera,views[preset])
    if(alignToActor&&preset!=='overview')camera.yaw-=scene.controller.yaw
    for(const b of viewButtons)b.setAttribute('aria-pressed',String(b.dataset.view===preset))
  }
  function toggle(){
    paused=!paused
    button('pause').textContent=paused?'Resume':'Pause'
    button('pause').setAttribute('aria-pressed',String(paused))
  }
  function setCrouch(next:boolean){
    crouch=next
    button('crouch').setAttribute('aria-pressed',String(next))
  }
  function setFeel(){
    const n=feel.valueAsNumber
    scene.controller.responsiveness=n/100
    feelValue.value=(n<25?'Grounded ':n>75?'Snappy ':'Balanced ')+n+'%'
  }
  function reset(){
    scene.reset(kind)
    setFeel()
    setCrouch(false)
    inputs.clear()
    setView('rear',false)
    if(paused)toggle()
  }
  function switchActor(next:Kind){
    const {x,z,yaw}=scene.controller
    kind=next
    scene.reset(kind,x,z,yaw)
    setFeel()
    for(const b of actorButtons)b.setAttribute('aria-pressed',String(b.dataset.actor===kind))
    canvas.ariaLabel=kind+' character on the motion course'
  }

  const inputs=controls(document.querySelector('main')!,camera,toggle,reset,()=>{})
  for(const b of actorButtons){
    b.onclick=()=>switchActor(b.dataset.actor==='female'?'female':'male')
  }
  for(const b of viewButtons){
    b.onclick=()=>{
      const preset=b.dataset.view
      if(preset==='rear'||preset==='front'||preset==='side'||preset==='overview')setView(preset)
    }
  }
  button('pause').onclick=toggle
  button('reset').onclick=reset
  button('crouch').onclick=()=>setCrouch(!crouch)
  window.addEventListener('keydown',e=>{
    if(e.ctrlKey||e.metaKey)return
    if(e.code==='KeyC'&&!e.repeat)setCrouch(!crouch)
    else if((e.key==='?'||e.code==='Slash'&&e.shiftKey)&&!e.repeat)setShortcuts(shortcuts.hidden)
    else if(e.code==='Escape'&&!shortcuts.hidden)setShortcuts(false)
  })
  feel.oninput=setFeel
  feel.onkeydown=e=>{if(e.key.startsWith('Arrow'))e.stopPropagation()}

  // Keep sidebar open by default on desktop; collapsed on narrow viewports so the character stays unobstructed.
  setSidebar(window.innerWidth>860)
  switchActor('male')
  syncTuner('unarmed')
  reset()

  let last=performance.now(),accumulator=0
  function animate(now:number){
    accumulator+=paused?0:Math.min((now-last)*.06,6)
    last=now
    while(accumulator>=1){
      if(inputs.aiming()&&activeView==='overview')setView('rear',false)
      const input=inputs.input()
      scene.step({...input,crouch})
      accumulator--
    }
    scene.render(camera,undefined,activeView==='overview')
    const c=scene.controller
    if(c.weapon!==tunerWeapon)syncTuner(c.weapon)
    for(const b of weaponButtons)b.setAttribute('aria-pressed',String(b.dataset.weapon===c.weapon))
    reticle.hidden=!c.aiming||c.weapon!=='carbine'
    pickupLabel.textContent=c.weapon==='unarmed'?'Pick up':'Holster'
    attackLabel.textContent=c.weapon==='carbine'?'Fire':c.weapon==='katana'?'Slash':'Attack'
    const stateLabel=movementLabel(c.action,c.take.clip.name,c.take.family,crouch,c.aiming,c.speed)
    telemetry.value=stateLabel+' · '+c.speed.toFixed(2)+' m/s'
    clipName.value=c.action??c.take.clip.name
    requestAnimationFrame(animate)
  }
  requestAnimationFrame(animate)
}

start().catch(error=>{
  status.hidden=false
  status.textContent='Could not start Motion Studio. '+error.message
  console.error(error)
})
