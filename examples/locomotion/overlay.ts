import {basis,type Camera,type V} from '@bungine/renderer'
import {createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {rig} from './rig.ts'
import {ground,type Motor} from './motor.ts'

export function createOverlay(){
  const sheet=document.createElement('canvas')
  sheet.style.pointerEvents='none'
  document.querySelector('#view')!.after(sheet)
  const g=sheet.getContext('2d')!,model=createPose(rig)
  return (camera:Camera,m:Motor,pose:Pose,showRig:boolean,path?:Motor[])=>{
    sheet.hidden=!showRig&&!path
    if(sheet.hidden)return
    const width=innerWidth,height=innerHeight
    if(sheet.width!==width||sheet.height!==height){sheet.width=width;sheet.height=height}
    g.clearRect(0,0,width,height)
    const {front,right,up}=basis(camera)
    function project([x,y,z]:V){
      const dot=(v:V)=>(x-camera.p[0])*v[0]+(y-camera.p[1])*v[1]+(z-camera.p[2])*v[2]
      const d=dot(front)
      if(d<.05)return
      const f=height/(2*d*Math.tan(camera.fov/2))
      return [width/2+dot(right)*f,height/2-dot(up)*f] as const
    }
    function chain(points:V[],color:string,radius:number){
      const dots=points.map(project)
      g.beginPath()
      for(const dot of dots)if(dot)g.lineTo(...dot)
      g.lineWidth=4
      g.strokeStyle='#0b1a30cc'
      g.stroke()
      g.lineWidth=2
      g.strokeStyle=color
      g.stroke()
      for(const dot of dots)if(dot){
        g.beginPath()
        g.arc(...dot,radius,0,Math.PI*2)
        g.fillStyle=color
        g.fill()
        g.lineWidth=1
        g.strokeStyle='#0b1a30'
        g.stroke()
      }
    }
    if(path)chain([m,...path].map(p=>[p.x,ground(p.x,p.z)+.04,p.z]),'#ffdb42',5)
    if(!showRig)return
    const t=forwardKinematics(pose,model).translations,c=Math.cos(m.yaw),s=Math.sin(m.yaw)
    function point(i:number):V{
      const x=t[i*3],z=t[i*3+2]
      return [m.x+c*x+s*z,m.y+t[i*3+1],m.z+c*z-s*x]
    }
    for(let i=1;i<rig.names.length;i++){
      if([7,8,9,14,15,20,21].includes(i))continue
      chain([point(rig.parents[i]),point(i)],i>=30?'#ffdf76':'#3af5df',i>=30?1.5:3)
    }
  }
}
