import type {Gait,MoveInput} from './controller.ts'

const keys=new Map([
  ['KeyW',[0,1]],['ArrowUp',[0,1]],['KeyS',[0,-1]],['ArrowDown',[0,-1]],
  ['KeyA',[-1,0]],['ArrowLeft',[-1,0]],['KeyD',[1,0]],['ArrowRight',[1,0]]
])
const paces: Gait[]=['walk','run','sprint']

export function controls(stage:HTMLElement,camera:{yaw:number,pitch:number},toggle:()=>void,reset:()=>void,play:()=>void){
  const held=new Set<string>()
  const touch=document.getElementById('touch')!
  const buttons=paces.map(gait=>document.getElementById(gait)!)
  let pace:Gait='run',pending:string|undefined,orbit:PointerEvent|undefined,jump=false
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
    jump=false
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
      if(index>=0)select(paces[index])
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
  stage.onpointerdown=event=>{
    if(orbit||event.button!==0)return
    stage.setPointerCapture(event.pointerId)
    orbit=event
  }
  stage.onpointermove=event=>{
    if(orbit?.pointerId!==event.pointerId)return
    camera.yaw-=(event.clientX-orbit.clientX)*.008
    camera.pitch=Math.max(-1.15,Math.min(-.05,camera.pitch+(event.clientY-orbit.clientY)*.005))
    orbit=event
  }
  stage.onpointerup=stage.onpointercancel=stage.onlostpointercapture=event=>{
    if(orbit?.pointerId===event.pointerId)orbit=undefined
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
    const input={x:side*c+forward*s,z:side*s-forward*c,gait:gait(),jump}
    jump=false
    return input
  }
  return {input,clear}
}
