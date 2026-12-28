import {standDraws,weaponDraws,equipmentSources} from './equipment-models.ts'
import {equipmentHint,racks,wall} from './equipment.ts'
import {canClamber} from './clamber.ts'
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
const touch=matchMedia('(pointer:coarse)')
async function bytes(name:string){
  const response=await fetch('/locomotion/'+name)
  if(!response.ok)throw Error('Cannot load '+name)
  return new Uint8Array(await response.arrayBuffer())
}
async function start(){
  const [clips,table,heels,heelsTable]=await Promise.all(
    ['strides.bin','strides.bmm','heels.bin','heels.bmm'].map(bytes))
  const arena=createArena(),trainers=createRunner(),pumps=createRunner('heels'),overlays=createOverlay()
  const {geometry}=arena,scene={geometry}
  const displays=racks.map(({kind,x,z,dock})=>{
    geometry.push(...standDraws(kind,x,z))
    return weaponDraws(kind,dock)
  })
  for(const draw of geometry){
    draw.mobility='static'
    draw.deformation='rigid'
    draw.castShadow??=true
  }
  const renderer=await createRenderer({validatePlacements:true,canvas:ui.canvas,limit:{width:1920,height:1080},
    surfaceShader:arena.surfaceShader,atmosphere:{...daylightAir,skyStyle:{zenith:[.082,.204,.393],horizon:[.41,.52,.69]}},
    meshes:registerMeshes([...arena.sources,...trainers.sources,...pumps.sources,...equipmentSources]),graphics:{ssao:true,reflectionIntensity:18}})
  const lighting={direction:129,elevation:44,intensity:1,fill:.75}
  const presentation={...defaultPresentation,fitShadows:true,adaptation:false,fog:.28,bloom:.25,clouds:.16,exposure:-.22,saturation:1.12}
  const performances={
    athletic:{runner:trainers,library:unpack(clips),table},
    heels:{runner:pumps,library:unpack(heels),table:heelsTable}
  }
  const initial=performances[ui.style]
  const playback=createPlayback(initial.library,initial.table)
  let monitor=createLabMonitor(undefined,ui.style)
  let monitoring=false
  let m=createMotor(ui.style),demo=route(),auto=false,focus=m.y,camYaw=0
  let last=performance.now(),lag=0,fps=0,elapsed=0,frames=0,cpu=0
  function reset(){
    m=createMotor(ui.style)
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
    const height=m.clamber||m.runningJump>=0||m.vault!==null?m.y+playback.pose.translations[1]-1:m.y
    focus+=.14*(height-focus)
    if(auto){
      const d=m.yaw-camYaw
      camYaw+=.056*Math.atan2(Math.sin(d),Math.cos(d))
    }
  }
  const clamp=(n:number,max:number)=>Math.min(max,Math.max(-max,n))
  function camera():Camera{
    const angle=auto?camYaw+ui.yaw:ui.yaw
    const shoulder=m.weapon?m.aim*m.aim*(3-2*m.aim):0
    const distance=ui.distance*(1-.26*shoulder)
    const range=distance*Math.cos(ui.pitch)
    const targetX=m.x-.57*shoulder*Math.cos(angle),targetZ=m.z+.57*shoulder*Math.sin(angle)
    const x=clamp(targetX-range*Math.sin(angle),16),z=clamp(targetZ-range*Math.cos(angle),19)
    const base=1+focus+.26*shoulder
    let y=Math.max(ground(x,z)+.35,base+distance*Math.sin(ui.pitch))
    const dx=targetX-x,dz=targetZ-z
    // Keep the sight line over ramps and stair edges, even when the camera
    // itself is beyond the far side of the platform.
    for(let i=1;i<=32;i++){
      const t=i/32
      const px=targetX-t*dx,pz=targetZ-t*dz
      const floor=Math.abs(px-wall.x)<wall.width/2&&Math.abs(pz-wall.z)<wall.depth/2?wall.height:ground(px,pz)
      const target=m.clamber?m.y+playback.pose.translations[1]:floor>m.y+.38?m.y+.06:base
      y=Math.max(y,target+(floor+.28-target)/t)
    }
    return {p:[x,y,z],yaw:Math.atan2(dx,-dz),pitch:Math.atan2(base-y,Math.hypot(dx,dz)),fov:innerWidth<innerHeight?1.06:.81}
  }
  function frame(now:number){
    const delta=Math.min(.1,(now-last)/1000)
    last=now
    const {runner,library,table}=performances[ui.style]
    if(m.style!==ui.style){
      m.style=ui.style
      playback.switchTo(library,table,m)
      monitor=createLabMonitor(undefined,ui.style)
      monitoring=false
    }
    if(auto&&!ui.demo)ui.yaw+=camYaw
    if(ui.takeReset()||ui.demo&&!auto)reset()
    auto=ui.demo
    if(!ui.paused){
      lag+=delta
      while(lag>=dt){lag-=dt;tick()}
    }
    const view=camera(),actor=runner.draw(playback.pose,m.x,m.y,m.z,m.yaw)
    const box=playback.crate(m),moving=actor.concat(arena.crate(box.x,box.y,box.z,box.yaw))
    const prop=playback.equipped()
    for(const [i,rack] of racks.entries())
      moving.push(...(prop?.kind===rack.kind?weaponDraws(prop.kind,prop):displays[i]))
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
    const jump=touch.matches?'Jump':'Space',use=touch.matches?'Pick / drop':'E'
    const hint=equipmentHint(m,touch.matches)??(canClamber(m)?jump+'  ·  Climb':m.carrying?use+'  ·  Set down':Math.hypot(m.x-m.crateX,m.z-m.crateZ)<1.6?use+'  ·  Lift case':
      Math.abs(m.z-hurdle.z)<1.4&&Math.abs(m.x)<1.5?jump+'  ·  Vault':undefined)
    ui.render({speed:Math.hypot(m.vx,m.vz),hint,...playback.status(),
      stats:ui.diagnostics?{FPS:fps,'GPU ms':renderer.gpuMs?.toFixed(2)??'—','GPU samples':renderer.gpuSample??0,'Motion ms':cpu.toFixed(2),...playback.stats(),...monitor.stats()}:undefined})
    requestAnimationFrame(frame)
  }
  window.addEventListener('pagehide',e=>{if(!e.persisted)renderer.dispose()})
  requestAnimationFrame(frame)
}
start().catch(error=>{ui.error(String(error));console.error(error)})
