import {createLabMonitor} from './monitor.ts'
import {daylightAir,createRenderer,defaultPresentation,registerMeshes,type Camera} from '@bungine/renderer'
import {createArena} from './arena.ts'
import {createRunner} from './runner.ts'
import {createControls} from './controls.ts'
import {createOverlay} from './overlay.ts'
import {createMotor,dt,ground,hurdle,stepMotor} from './motor.ts'
import {createPlayback} from './playback.ts'
import {route} from './route.ts'
import {unpack} from './library.ts'

const ui=createControls()
async function bytes(name:string){
  const response=await fetch('/locomotion/'+name)
  if(!response.ok)throw Error('Cannot load '+name)
  return new Uint8Array(await response.arrayBuffer())
}
async function start(){
  const [clips,table]=await Promise.all([bytes('strides.bin'),bytes('strides.bmm')])
  const arena=createArena(),runner=createRunner(),overlays=createOverlay()
  const {geometry}=arena,scene={geometry}
  for(const draw of geometry){
    draw.mobility='static'
    draw.deformation='rigid'
    draw.castShadow??=true
  }
  const renderer=await createRenderer({validatePlacements:true,canvas:ui.canvas,limit:{width:1920,height:1080},
    surfaceShader:arena.surfaceShader,atmosphere:{...daylightAir,skyStyle:{zenith:[.082,.204,.393],horizon:[.41,.52,.69]}},
    meshes:registerMeshes([...arena.sources,...runner.sources]),graphics:{ssao:true,reflectionIntensity:18}})
  const lighting={direction:129,elevation:44,intensity:1,fill:.75}
  const presentation={...defaultPresentation,fitShadows:true,adaptation:false,fog:.28,bloom:.25,clouds:.16,exposure:-.22,saturation:1.12}
  const library=unpack(clips),playback=createPlayback(library,table)
  let monitoring=false
  const monitor=createLabMonitor()
  let m=createMotor(),demo=route(),auto=false,focus=m.y,camYaw=0
  let last=performance.now(),lag=0,fps=0,elapsed=0,frames=0,cpu=0
  function reset(){
    m=createMotor()
    demo=route()
    playback.reset()
    monitoring=false
    focus=lag=camYaw=0
  }
  function tick(){
    const input=auto?demo(m):ui.input()
    if(!input){reset();return}
    const t=performance.now()
    stepMotor(m,input)
    if(ui.diagnostics&&!monitoring)monitor.reset()
    playback.step(m,input,ui.index,ui.diagnostics?monitor.begin():undefined)
    if(ui.diagnostics)monitor.sample(playback,m)
    monitoring=ui.diagnostics
    cpu+=.08*(performance.now()-t-cpu)
    const height=m.runningJump>=0||m.vault!==null?m.y+playback.pose.translations[1]-1:m.y
    focus+=.14*(height-focus)
    if(auto){
      const d=m.yaw-camYaw
      camYaw+=.056*Math.atan2(Math.sin(d),Math.cos(d))
    }
  }
  const clamp=(n:number,max:number)=>Math.min(max,Math.max(-max,n))
  function camera():Camera{
    const angle=auto?camYaw+ui.yaw:ui.yaw
    const range=ui.distance*Math.cos(ui.pitch)
    const x=clamp(m.x-range*Math.sin(angle),16),z=clamp(m.z-range*Math.cos(angle),19)
    const base=1+focus
    let y=Math.max(ground(x,z)+.35,base+ui.distance*Math.sin(ui.pitch))
    const dx=m.x-x,dz=m.z-z
    // Keep the sight line over ramps and stair edges, even when the camera
    // itself is beyond the far side of the platform.
    for(let i=1;i<=32;i++){
      const t=i/32
      const floor=ground(m.x-t*dx,m.z-t*dz)
      const target=floor>m.y+.38?m.y+.06:base
      y=Math.max(y,target+(floor+.28-target)/t)
    }
    return {p:[x,y,z],yaw:Math.atan2(dx,-dz),pitch:Math.atan2(base-y,Math.hypot(dx,dz)),fov:innerWidth<innerHeight?1.06:.81}
  }
  function frame(now:number){
    const delta=Math.min(.1,(now-last)/1000)
    last=now
    if(auto&&!ui.demo)ui.yaw+=camYaw
    if(ui.takeReset()||ui.demo&&!auto)reset()
    auto=ui.demo
    if(!ui.paused){
      lag+=delta
      while(lag>=dt){lag-=dt;tick()}
    }
    const view=camera(),actor=runner.draw(playback.pose,m.x,m.y,m.z,m.yaw)
    const box=playback.crate(m),moving=actor.concat(arena.crate(box.x,box.y,box.z,box.yaw))
    for(const draw of moving){
      draw.mobility='dynamic'
      draw.deformation='rigid'
      draw.castShadow??=true
    }
    presentation.temporal=ui.taa
    renderer.draw({camera:view,objects:geometry.concat(moving),moving,scene,lighting,presentation,adaptive:!ui.paused,profile:ui.diagnostics})
    overlays(view,m,playback.pose,ui.skeleton,ui.path?playback.path:undefined)
    elapsed+=delta
    frames++
    if(elapsed>=.4){fps=Math.round(frames/elapsed);frames=elapsed=0}
    const hint=m.carrying?'E  ·  Set down':Math.hypot(m.x-m.crateX,m.z-m.crateZ)<1.6?'E  ·  Lift case':
      Math.abs(m.z-hurdle.z)<1.4&&Math.abs(m.x)<1.5?'Space  ·  Vault':undefined
    ui.render({speed:Math.hypot(m.vx,m.vz),hint,...playback.status(),
      stats:ui.diagnostics?{FPS:fps,'GPU ms':renderer.gpuMs?.toFixed(2)??'—','GPU samples':renderer.gpuSample??0,'Motion ms':cpu.toFixed(2),...playback.stats(),...monitor.stats()}:undefined})
    requestAnimationFrame(frame)
  }
  window.addEventListener('pagehide',e=>{if(!e.persisted)renderer.dispose()})
  requestAnimationFrame(frame)
}
start().catch(error=>{ui.error(String(error));console.error(error)})
