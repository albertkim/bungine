import type { MotorInput } from './motor.ts'

type Readout={
  speed:number,clip:string,phase:number,frame:number,
  stats?:Record<string,string|number>,hint?:string
}

function element(id:string){return document.getElementById(id)!}

function write(node:Element,value:string){
  if(node.textContent!==value)node.textContent=value
}

export function createControls(){
  const canvas=document.querySelector('canvas')!
  const demo=element('demo'),pause=element('pause'),notice=element('notice'),hint=element('hint')
  const inspect=element('inspect'),panel=element('diagnostics'),stats=element('stats')
  const speed=element('speed'),clip=element('clip'),progress=element('progress'),phase=element('phase')
  const stick=element('stick'),thumb=element('thumb')
  const keys=new Set<string>()
  const camera={yaw:0,pitch:0.24,distance:4.5}
  let jump=false,interact=false,reset=false
  let across=0,forward=0
  let sprint=false,crouch=false
  let error='',firstFrame=true
  const options=['skeleton','path','taa','index'] as const
  const ui={
    canvas,...camera,demo:false,paused:false,diagnostics:false,
    skeleton:false,path:false,taa:true,index:true,
    takeReset(){
      const requested=reset
      reset=false
      return requested
    },
    input():MotorInput{
      const x=across+Number(keys.has('KeyD'))-Number(keys.has('KeyA'))
      const z=forward+Number(keys.has('KeyW'))-Number(keys.has('KeyS'))
      const sin=Math.sin(ui.yaw),cos=Math.cos(ui.yaw)
      // The motor checks vault eligibility before consuming a normal jump.
      const input={
        x:z*sin-x*cos,z:z*cos+x*sin,yaw:ui.yaw,
        walk:keys.has('AltLeft')||keys.has('AltRight'),
        sprint:sprint||keys.has('ShiftLeft')||keys.has('ShiftRight'),
        crouch:crouch||keys.has('KeyC'),strafe:keys.has('KeyQ'),
        jump,vault:jump,interact,
      }
      jump=interact=false
      return input
    },
    render(data:Readout){
      if(firstFrame){
        sync()
        firstFrame=false
      }
      const hideNotice=!error&&!ui.paused
      if(notice.hidden!==hideNotice)notice.hidden=hideNotice
      if(!notice.hidden)write(notice,error||'Paused')
      const hideHint=!data.hint||ui.paused||ui.demo||!!error
      if(hint.hidden!==hideHint)hint.hidden=hideHint
      if(!hint.hidden)write(hint,data.hint!)
      write(speed,data.speed.toFixed(1))
      write(clip,data.clip)
      write(phase,Math.round(data.phase*100)+'%')
      progress.style.transform='scaleX('+data.phase+')'
      if(!ui.diagnostics)return
      write(element('frame'),String(data.frame))
      let i=0
      for(const [name,value] of Object.entries(data.stats??{})){
        if(i===stats.childElementCount)stats.append(document.createElement('dt'),document.createElement('dd'))
        write(stats.children[i++],name)
        write(stats.children[i++],String(value))
      }
      while(stats.childElementCount>i)stats.lastElementChild!.remove()
    },
    error(message:string){
      error=message
      notice.hidden=false
      write(notice,message)
    },
  }

  function sync(){
    demo.ariaPressed=String(ui.demo)
    pause.classList.toggle('play',ui.paused)
    pause.ariaLabel=ui.paused?'Resume':'Pause'
    pause.title=pause.ariaLabel+' (P)'
    inspect.ariaExpanded=String(ui.diagnostics)
    panel.hidden=!ui.diagnostics
    element('sprint').ariaPressed=String(sprint)
    element('crouch').ariaPressed=String(crouch)
    for(const key of options){
      document.querySelector<HTMLInputElement>('#'+key)!.checked=ui[key]
    }
  }
  for(const key of options){
    const box=document.querySelector<HTMLInputElement>('#'+key)!
    box.onchange=()=>{ui[key]=box.checked}
  }

  function clear(){
    keys.clear()
    jump=interact=sprint=crouch=false
    forward=across=0
    thumb.style.transform=''
    sync()
  }
  demo.onclick=()=>{
    ui.demo=!ui.demo
    ui.paused=false
    clear()
  }
  pause.onclick=()=>{
    ui.paused=!ui.paused
    clear()
  }
  element('reset').onclick=()=>{
    reset=true
    ui.demo=ui.paused=false
    Object.assign(ui,camera)
    clear()
  }
  inspect.onclick=()=>{
    ui.diagnostics=!ui.diagnostics
    sync()
  }
  function press(code:string){
    if(ui.paused)return
    if(ui.demo){
      ui.demo=false
      sync()
    }
    if(code==='Space')jump=true
    if(code==='KeyE')interact=true
  }
  const movement=['KeyW','KeyA','KeyS','KeyD','AltLeft','AltRight','ShiftLeft','ShiftRight','KeyC','KeyQ','Space','KeyE']
  window.addEventListener('keydown',event=>{
    if(event.ctrlKey||event.metaKey)return
    const code=event.code
    if(code==='Space'&&document.activeElement?.matches('button:focus-visible,input:focus-visible'))return
    if(code==='Escape'&&ui.diagnostics)inspect.click()
    if(!event.repeat){
      if(code==='KeyP')pause.click()
      if(code==='KeyR')element('reset').click()
      if(code==='KeyI')inspect.click()
    }
    if(!movement.includes(code))return
    event.preventDefault()
    if(event.repeat||ui.paused)return
    keys.add(code)
    press(code)
  })
  window.addEventListener('keyup',event=>keys.delete(event.code))
  window.addEventListener('blur',clear)
  // Return keyboard control to the course after pointer clicks.
  document.addEventListener('click',event=>{
    if(event.detail&&event.target instanceof Element)event.target.closest<HTMLElement>('button,input')?.blur()
  })

  function drag(target:HTMLElement,move:(event:PointerEvent,dx:number,dy:number)=>void,end?:()=>void){
    let pointer=-1,x=0,y=0
    target.onpointerdown=event=>{
      if(event.button!==0||pointer!==-1)return
      target.setPointerCapture(pointer=event.pointerId)
      x=event.clientX
      y=event.clientY
      move(event,0,0)
    }
    target.onpointermove=event=>{
      if(pointer!==event.pointerId)return
      move(event,event.clientX-x,event.clientY-y)
      x=event.clientX
      y=event.clientY
    }
    target.onlostpointercapture=event=>{
      if(pointer!==event.pointerId)return
      pointer=-1
      end?.()
    }
  }
  drag(canvas,(_,dx,dy)=>{
    ui.yaw-=dx*0.006
    ui.pitch=Math.min(1.3,Math.max(-0.08,ui.pitch+dy*0.005))
  })
  canvas.onwheel=event=>{
    event.preventDefault()
    ui.distance=Math.min(12,Math.max(1.6,ui.distance*Math.exp(event.deltaY*0.0015)))
  }
  drag(stick,event=>{
    if(ui.paused)return
    press('stick')
    const rect=stick.getBoundingClientRect()
    const x=event.clientX-rect.left-rect.width/2
    const z=rect.top+rect.height/2-event.clientY
    const scale=Math.max(32,Math.hypot(x,z))
    across=x/scale
    forward=z/scale
    thumb.style.transform='translate('+across*32+'px,'+(-forward*32)+'px)'
  },()=>{
    forward=across=0
    thumb.style.transform=''
  })
  element('sprint').onclick=()=>{if(!ui.paused){press('ShiftLeft'); sprint=!sprint; sync()}}
  element('crouch').onclick=()=>{if(!ui.paused){press('KeyC'); crouch=!crouch; sync()}}
  element('jump').onclick=()=>press('Space')
  element('interact').onclick=()=>press('KeyE')
  sync()
  return ui
}
