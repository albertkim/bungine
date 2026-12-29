import type {Gait,MoveInput} from '../locomotion/controller.ts'

const keys=new Map([
  ['KeyW',[0,1]],['ArrowUp',[0,1]],['KeyS',[0,-1]],['ArrowDown',[0,-1]],
  ['KeyA',[-1,0]],['ArrowLeft',[-1,0]],['KeyD',[1,0]],['ArrowRight',[1,0]]
])
const paces: Gait[]=['walk','run','sprint']

export type OrbitCamera={yaw:number,pitch:number,distance:number}

export function controls(stage:HTMLElement,camera:OrbitCamera,toggle:()=>void,reset:()=>void,play:()=>void){
  const held=new Set<string>()
  const touch=document.getElementById('touch')!
  const buttons=paces.map(gait=>document.getElementById(gait)!)
  let pace:Gait='run',pending:string|undefined,orbit:PointerEvent|undefined,jump=false
  let equip:MoveInput['equip'],interact=false,fire=false,toggled=false,rmb=false,drag=0
  const aim=document.getElementById('aim')!
  const aiming=()=>toggled||rmb
  function updateAim(){
    aim.setAttribute('aria-pressed',String(aiming()))
    stage.classList.toggle('aim',aiming())
    if(aiming())camera.pitch=Math.max(-35*Math.PI/180,Math.min(35*Math.PI/180,camera.pitch))
  }
  const commands=['unarmed','katana','carbine','pickup','aim','attack'] as const
  function command(id:typeof commands[number]){
    play()
    if(id==='aim'){toggled=!toggled;updateAim()}
    else if(id==='pickup')interact=true
    else if(id==='attack')fire=true
    else equip=id
  }
  for(const id of commands)document.getElementById(id)!.onclick=()=>command(id)
  function gait(){
    if(held.has('ShiftLeft')||held.has('ShiftRight'))return 'sprint'
    if(held.has('AltLeft')||held.has('AltRight'))return 'walk'
    return pace
  }
  function select(value:Gait){
    pace=value
    for(const button of buttons)button.setAttribute('aria-pressed',String(button.id===gait()))
  }
  buttons.forEach((button,i)=>button.onclick=()=>select(paces[i]))
  select(pace)
  function clear(){
    held.clear()
    jump=toggled=rmb=interact=fire=false
    equip=undefined
    updateAim()
    pending=orbit=undefined
    select(pace)
  }
  function press(key:string){
    play()
    held.add(key)
    pending=key
  }
  window.addEventListener('blur',clear)
  document.addEventListener('click',event=>{
    if(event.detail>0&&event.target instanceof HTMLButtonElement)event.target.blur()
  })
  window.addEventListener('keydown',event=>{
    if(event.ctrlKey||event.metaKey)return
    const key=event.code
    if(event.target instanceof HTMLSelectElement&&key.startsWith('Arrow'))return
    if(keys.has(key)){
      event.preventDefault()
      if(!event.repeat)press(key)
    }else if(key.startsWith('Alt')||key.startsWith('Shift')){
      event.preventDefault()
      held.add(key)
      select(pace)
    }else if(!event.repeat){
      const index=['Digit1','Digit2','Digit3'].indexOf(key)
      const action=['Digit4','Digit5','Digit6','KeyE','KeyQ','KeyF'].indexOf(key)
      if(action>=0)command(commands[action])
      else if(index>=0)select(paces[index])
      else if(key==='KeyR')reset()
      else if(key==='KeyP')toggle()
      else if(key==='Space'&&!(event.target instanceof HTMLButtonElement||event.target instanceof HTMLSelectElement)){
        event.preventDefault()
        play()
        jump=true
      }
    }
  })
  window.addEventListener('keyup',event=>{
    held.delete(event.code)
    select(pace)
  })
  touch.onpointerdown=event=>{
    touch.setPointerCapture(event.pointerId)
    press('touch')
  }
  touch.onpointerup=touch.onpointercancel=touch.onlostpointercapture=()=>held.delete('touch')
  stage.oncontextmenu=event=>event.preventDefault()
  stage.addEventListener('wheel',event=>{
    event.preventDefault()
    const scale=Math.exp(event.deltaY*.0012)
    camera.distance=Math.max(.45,Math.min(2.2,camera.distance*scale))
  },{passive:false})
  stage.onpointerdown=event=>{
    if(event.button===2){
      play()
      rmb=true
      updateAim()
    }else if(event.button===0)drag=0
    else return
    stage.setPointerCapture(event.pointerId)
    orbit=event
  }
  stage.onpointermove=event=>{
    if(orbit?.pointerId!==event.pointerId&&!aiming())return
    const dx=orbit?event.clientX-orbit.clientX:event.movementX
    const dy=orbit?event.clientY-orbit.clientY:event.movementY
    drag+=Math.hypot(dx,dy)
    // Consistent game-style mouselook whether aiming or orbiting freely.
    const sensX=aiming()?.005:.0065
    const sensY=aiming()?.004:.0048
    camera.yaw+=dx*sensX
    camera.pitch-=dy*sensY
    if(aiming())updateAim()
    else camera.pitch=Math.max(-1.1,Math.min(.58,camera.pitch))
    if(orbit)orbit=event
  }
  function release(event:MouseEvent){
    if(event.button===2){rmb=false;updateAim()}
    else if(event.button===0&&drag<5)command('attack')
  }
  stage.onmousedown=event=>{
    if(event.button!==0)return
    if(aiming()){
      command('attack')
      drag=Infinity
    }else drag=0
  }
  stage.onmouseup=release
  stage.onpointerup=event=>{
    if(event.pointerType!=='mouse')release(event)
    orbit=undefined
  }
  stage.onpointercancel=stage.onlostpointercapture=()=>{
    orbit=undefined
    rmb=false
    updateAim()
  }

  function input():MoveInput{
    let side=0,forward=Number(held.has('touch')||pending==='touch')
    for(const [key,[x,z]] of keys){
      if(held.has(key)||key===pending){side+=x;forward+=z}
    }
    pending=undefined
    const magnitude=Math.max(1,Math.hypot(side,forward))
    side/=magnitude
    forward/=magnitude
    if(!side&&!forward){
      for(const pad of navigator.getGamepads()){
        if(!pad||pad.axes.length<2)continue
        const [x,y]=pad.axes,length=Math.hypot(x,y)
        if(length<=.16)continue
        play()
        const scale=Math.min(1,(length-.16)/.84)/length
        side=x*scale
        forward=-y*scale
        break
      }
    }
    const c=Math.cos(camera.yaw),s=Math.sin(camera.yaw)
    const aim=aiming()
    const input={x:side*c+forward*s,z:side*s-forward*c,gait:gait(),jump,aim,
      facingYaw:aim?Math.PI-camera.yaw:undefined,pitch:camera.pitch,equip,interact,fire}
    jump=interact=fire=false
    equip=undefined
    return input
  }
  return {input,clear,aiming}
}
