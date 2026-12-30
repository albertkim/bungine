import {MathUtils} from 'three'
import type {Draw,V} from '@bungine/renderer'
import type {Vec3} from '@bungine/renderer/animation'
import type {Surface,WorldQuery} from './motor.ts'
type Block={
  left:number,right:number,start:number,end:number,top:number,grade:number,
  normal:Vec3,kind:'slope'|'stairs'|'deck'
}
const up:Vec3=[0,1,0]
const yard:Surface={height:0,normal:up,kind:'flat'}
const blocks:Block[]=[],solids:Block[]=[]
export const geometry:Draw[]=[]
const rise=.18,tread=.28,count=8,entry=10
const concrete='#526983',trim='#233e58'
function box(id:string,p:V,s:V,color:string,grid=false){
  const draw:Draw={id,p,s,color,roughness:.82,tag:grid?1:0,
    mobility:'static',deformation:'rigid',castShadow:true}
  geometry.push(draw)
  return draw
}
function block(x:number,width:number,start:number,end:number,top:number,kind:Block['kind']):Block{
  const grade=kind==='deck'?0:top/(end-start)
  const length=Math.hypot(1,grade)
  const b:Block={left:x-width/2,right:x+width/2,start,end,top,kind,grade,
    normal:grade?[0,1/length,-grade/length]:up}
  blocks.push(b)
  if(kind!=='stairs')solids.push(b)
  return b
}

function deck(id:string,x:number,z:number,width:number,depth:number,h:number,color:string){
  block(x,width,z,z+depth,h,'deck')
  const mid=z+depth/2
  // Subtle architectural insets eliminate coplanar Z-fighting across base, reveal, cap, and adjacent ramps.
  box(id+'-base',[x,(h-.132)/2,mid],[width-.006,h-.132,depth-.006],concrete)
  box(id+'-reveal',[x,h-.11,mid],[width-.014,.038,depth-.014],trim)
  box(id+'-cap',[x,h-.045,mid],[width,.09,depth],color,true)
}

// Sink the lower half of each tilted slab into the floor and its landing.
// The outer strips form flush shoulders, so the whole width is traversable.
function ramp(id:string,x:number,degrees:number,h:number,color:string){
  const angle=degrees*Math.PI/180,s=Math.sin(angle),c=Math.cos(angle)
  const run=h*c/s,width=4,edge=.13,eps=.004
  block(x,width,entry,entry+run,h,'slope')
  function slab(name:string,cx:number,w:number,tint:string){
    const draw=box(id+name,[cx,0,entry+run/2+h*s/(2*c)],[w,h/c-eps,h/s-eps],tint,true)
    draw.rotation=[-Math.sin(angle/2),0,0,Math.cos(angle/2)]
  }
  // Inset ramp slabs slightly inside the deck side faces and from each other so no faces are coplanar.
  slab('-slope',x,width-2*edge-eps,color)
  slab('-left',x-width/2+edge/2+eps*.5,edge-eps,trim)
  slab('-right',x+width/2-edge/2-eps*.5,edge-eps,trim)
  deck(id+'-deck',x,entry+run,width,4,h,color)
}
ramp('gentle',-6,12,1.2,'#73c6c0')
ramp('steep',6,22,1.8,'#edab65')
const stair=block(0,4,entry-tread/2,entry+(count-.5)*tread,count*rise,'stairs')
for(let i=0;i<count;i++){
  const start=entry+i*tread,h=(i+1)*rise,z=start+tread/2
  solids.push({...stair,start,end:start+tread,top:h,grade:0,normal:up})
  box('riser-'+i,[0,(h-.046)/2,z],[4-.008,h-.046,tread-.004],concrete)
  box('nose-'+i,[0,h-.0225,start+.02],[4,.045,.039],trim)
  box('tread-'+i,[0,h-.0225,z+.02],[4-.002,.044,tread-.042],'#bedcf4',true)
}
block(0,4,stair.end,entry+count*tread,stair.top,'deck')
deck('stair-deck',0,entry+count*tread,4,4,stair.top,'#9ec9ed')
deck('vault',0,-11,3,.45,.9,'#ffae50')
deck('waist',-12,-5,4,3,1.1,'#73c6c0')
deck('chest',-12,2,4,3,1.5,'#edab65')
export const pedestal={x:11.5,y:.85,z:-.45,width:1.65,depth:.9}
deck('pedestal',pedestal.x,pedestal.z,pedestal.width,pedestal.depth,pedestal.y,'#c2d8ed')

function sample(x:number,z:number,refY:number):Surface{
  for(const b of blocks){
    if(x<b.left||x>b.right||z<b.start||z>=b.end)continue
    const height=b.grade?(z-b.start)*b.grade:b.top
    if(height<=refY+.45)return {height,normal:b.normal,kind:b.kind}
  }
  return yard
}

export function sampleRootGround(x:number,z:number,refY:number){return sample(x,z,refY)}
export function sampleFootSurface(x:number,z:number,refY:number){return sample(x,z,refY)}

// Horizontal circle vs rectangle. Resolve only the component into the wall.
// Sloping entrances use the height at the nearest point, including at corners.
const bound=(v:number,low:number,high:number)=>Math.max(low,Math.min(high,v))
export function resolveCapsule(x:number,y:number,z:number,radius:number,height:number){
  for(const b of blocks){
    if(y+height<=0||x<b.left-radius||x>b.right+radius||z<b.start-radius||z>b.end+radius)continue
    const px=bound(x,b.left,b.right),pz=bound(z,b.start,b.end)
    if((b.grade?Math.min(b.top,(pz-b.start)*b.grade):b.top)<=y+.22)continue
    const dx=x-px,dz=z-pz,d2=dx*dx+dz*dz
    if(d2>=radius*radius)continue
    if(d2){
      const k=radius/Math.sqrt(d2)
      x=px+dx*k
      z=pz+dz*k
    }else{
      const nearest=Math.min(x-b.left,b.right-x,z-b.start,b.end-z)
      if(nearest===x-b.left)x=b.left-radius
      else if(nearest===b.right-x)x=b.right+radius
      else if(nearest===z-b.start)z=b.start-radius
      else z=b.end+radius
    }
  }
  return {x,z}
}

export const capsuleRadius=.28

export const courseWorld:WorldQuery={
  capsuleRadius,
  sampleGround:sampleRootGround,
  sampleFoot:sampleFootSurface,
  resolveCapsule,
  capsuleRadiusAt(x,y,z,inputX,inputZ){
    const nearTable=Math.abs(x-pedestal.x)<pedestal.width/2+1&&
      Math.abs(z-pedestal.z-pedestal.depth/2)<pedestal.depth/2+1
    if(!nearTable)return capsuleRadius
    const px=x-MathUtils.clamp(x,pedestal.x-pedestal.width/2,pedestal.x+pedestal.width/2)
    const pz=z-MathUtils.clamp(z,pedestal.z,pedestal.z+pedestal.depth)
    const away=px*inputX+pz*inputZ>0
    return away?Math.min(.70,Math.hypot(px,pz)+.027):.40
  }
}

// Clip the boom against each solid's X/Z slabs, floor and inclined top.
// Expand by a small near-plane margin, including along shallow grazing rays.
export function raycastCamera([x,y,z]:Vec3,[dx,dy,dz]:Vec3,maxDist:number){
  const pad=.09
  let hit=dy<0?Math.min(maxDist,(pad-y)/dy):maxDist
  for(const b of solids){
    let near=0,far=hit
    if(dx===0){
      if(x<b.left-pad||x>b.right+pad)continue
    }else{
      const a=(b.left-pad-x)/dx,c=(b.right+pad-x)/dx
      near=Math.max(near,Math.min(a,c))
      far=Math.min(far,Math.max(a,c))
    }
    if(dz===0){
      if(z<b.start-pad||z>b.end+pad)continue
    }else{
      const a=(b.start-pad-z)/dz,c=(b.end+pad-z)/dz
      near=Math.max(near,Math.min(a,c))
      far=Math.min(far,Math.max(a,c))
    }
    const gap=y-pad-(b.grade?b.grade*(z-b.start):b.top),rate=dy-b.grade*dz
    if(rate<0)near=Math.max(near,-gap/rate)
    else if(rate>0)far=Math.min(far,-gap/rate)
    else if(gap>0)continue
    if(near<=far)hit=near
  }
  return Math.max(0,hit)
}
