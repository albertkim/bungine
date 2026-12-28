import {OrthographicCamera,Vector3,WebGLRenderer} from 'three'
import {createPose,forwardKinematics} from '@bungine/renderer/animation'
import {rig} from '../rig.ts'
import {createStripScene} from './strip-scene.mjs'

const width=320,height=378,footer=52
const el=id=>document.getElementById(id)
const actor=(values,i)=>({x:values[i],y:values[i+1],z:values[i+2],yaw:values[i+3]})

export async function create(encoded,timeline,scenario,select){
  const bytes=Uint8Array.from(atob(encoded),c=>c.charCodeAt(0))
  const stream=new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))
  const values=new Float32Array(await new Response(stream).arrayBuffer())
  const stride=8+7*rig.names.length
  if(values.length!==stride*timeline.length)throw Error('Incomplete pose recording')
  const canvas=el('poses'),ctx=canvas.getContext('2d'),save=el('save')
  canvas.width=5*width
  canvas.height=height+footer
  const surface=document.createElement('canvas'),context=surface.getContext('webgl2',{antialias:true})
  const renderer=context&&new WebGLRenderer({canvas:surface,context})
  renderer?.setSize(width,height,false)
  const view=renderer&&createStripScene()
  if(!renderer){
    el('notice').textContent='WebGL 2 unavailable. Showing joints only.'
    el('bones').disabled=true
  }
  const model=createPose(rig),up=new Vector3(0,1,0)
  function read(frame){
    const i=frame*stride,m=actor(values,i),pose=createPose(rig)
    pose.translations.set(values.subarray(i+8,i+8+pose.translations.length))
    pose.rotations.set(values.subarray(i+8+pose.translations.length,i+stride))
    const t=forwardKinematics(pose,model).translations
    const points=rig.names.map((_,j)=>new Vector3().fromArray(t,3*j).applyAxisAngle(up,m.yaw).add(m))
    return {frame,m,pose,points,crate:actor(values,i+4)}
  }

  // Fit all five poses in the same projection. Never centre each sample independently.
  function cameraFor(samples,yaw){
    const camera=new OrthographicCamera(-1,1,1,-1,.01,24)
    const direction=new Vector3(Math.sin(yaw),.14,Math.cos(yaw)).normalize()
    const right=up.clone().cross(direction).normalize(),vertical=direction.clone().cross(right)
    const points=samples.flatMap(s=>s.points)
    const bounds=axis=>{
      const v=points.map(p=>p.dot(axis)),a=Math.min(...v),b=Math.max(...v)
      return [(a+b)/2,b-a]
    }
    const [x,w]=bounds(right),[y,h]=bounds(vertical),[z]=bounds(direction)
    const target=right.multiplyScalar(x).addScaledVector(vertical,y).addScaledVector(direction,z)
    camera.position.copy(target).addScaledVector(direction,10)
    camera.lookAt(target)
    const scale=Math.max((w+.52)/width,(h+.55)/height)
    camera.right=width*scale/2
    camera.left=-camera.right
    camera.top=height*scale/2
    camera.bottom=-camera.top
    camera.updateProjectionMatrix()
    camera.updateMatrixWorld()
    return camera
  }
  function skeleton(points,camera){
    const screen=points.map(p=>{
      const v=p.clone().project(camera)
      return [(v.x+1)*width/2,(1-v.y)*height/2]
    })
    for(let i=1;i<30;i++){
      if([7,8,9,14,15,20,21].includes(i))continue
      const color=rig.names[i].startsWith('Left')?'#35f2de':rig.names[i].startsWith('Right')?'#ff826c':'#ffe37d'
      ctx.beginPath()
      ctx.moveTo(...screen[rig.parents[i]])
      ctx.lineTo(...screen[i])
      ctx.strokeStyle='#081428ce'
      ctx.lineWidth=6
      ctx.stroke()
      ctx.strokeStyle=color
      ctx.lineWidth=2.6
      ctx.stroke()
      ctx.beginPath()
      ctx.arc(...screen[i],3.6,0,2*Math.PI)
      ctx.fillStyle=color
      ctx.fill()
      ctx.strokeStyle='#081428'
      ctx.lineWidth=1.4
      ctx.stroke()
    }
  }

  let current,tiles=[],pending
  function draw(){
    const step=Number(el('spacing').value)
    const before=Math.floor(current/step),after=Math.floor((timeline.length-1-current)/step)
    const index=Math.min(before,Math.max(2,4-after))
    tiles=Array.from({length:Math.min(5,index+1+after)},(_,i)=>read(current+(i-index)*step))
    const camera=cameraFor(tiles,tiles[index].m.yaw+Number(el('angle').value)*Math.PI/180)
    ctx.fillStyle='#10243c'
    ctx.fillRect(0,0,canvas.width,canvas.height)
    for(const [i,{frame,m,pose,points,crate}] of tiles.entries()){
      ctx.save()
      ctx.translate(i*width,0)
      if(renderer){
        view.setPose(pose,m,crate)
        renderer.render(view.scene,camera)
        ctx.drawImage(surface,0,0)
      }
      if(el('bones').checked)skeleton(points,camera)
      const active=frame===current
      ctx.lineWidth=active?4:2
      ctx.strokeStyle=active?'#ffda71':'#344c64'
      ctx.strokeRect(2,2,width-4,height+footer-4)
      ctx.font='bold 20px system-ui'
      ctx.fillStyle=active?'#ffda71':'#e1ebf9'
      ctx.fillText('#'+frame,14,height+33)
      ctx.textAlign='right'
      ctx.font='17px system-ui'
      ctx.fillText(timeline[frame].clip,width-14,height+33,width-110)
      ctx.restore()
    }
    save.download=scenario+'-'+current+'.png'
    save.hidden=false
    canvas.dataset.frame=String(current)
    if(canvas.scrollWidth>canvas.parentElement.clientWidth)
      canvas.parentElement.scrollLeft=(index+.5)*canvas.clientWidth/5-canvas.parentElement.clientWidth/2
  }
  save.href='#'
  save.onclick=()=>{
    if(+canvas.dataset.frame!==current)draw()
    save.href=canvas.toDataURL()
  }
  canvas.onclick=e=>{
    const tile=tiles[Math.floor(5*e.offsetX/canvas.clientWidth)]
    if(tile)select(tile.frame)
  }
  for(const id of ['angle','spacing','bones'])el(id).onchange=draw
  return frame=>{
    if(current===frame)return
    current=frame
    cancelAnimationFrame(pending)
    pending=requestAnimationFrame(draw)
  }
}
