import type {Draw,V} from '@bungine/renderer'
import type {Vec3} from '@bungine/renderer/animation'

type Surface={height:number,normal:Vec3,kind:'flat'|'slope'|'stairs'|'deck'}
type Block={
  left:number,right:number,start:number,end:number,top:number,grade:number,
  normal:Vec3,kind:'slope'|'stairs'|'deck',action?:'vault'|'clamber'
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
function block(x:number,width:number,start:number,end:number,top:number,kind:Block['kind'],action?:Block['action']):Block{
  const grade=kind==='deck'?0:top/(end-start)
  const length=Math.hypot(1,grade)
  const b:Block={left:x-width/2,right:x+width/2,start,end,top,kind,grade,action,
    normal:grade?[0,1/length,-grade/length]:up}
  blocks.push(b)
  if(kind!=='stairs')solids.push(b)
  return b
}

function deck(id:string,x:number,z:number,width:number,depth:number,h:number,color:string,action?:Block['action']){
  block(x,width,z,z+depth,h,'deck',action)
  const mid=z+depth/2
  box(id+'-base',[x,(h-.13)/2,mid],[width,h-.13,depth],concrete)
  box(id+'-reveal',[x,h-.11,mid],[width,.04,depth],trim)
  box(id+'-cap',[x,h-.045,mid],[width,.09,depth],color,true)
}

// Sink the lower half of each tilted slab into the floor and its landing.
// The outer strips form flush shoulders, so the whole width is traversable.
function ramp(id:string,x:number,degrees:number,h:number,color:string){
  const angle=degrees*Math.PI/180,s=Math.sin(angle),c=Math.cos(angle)
  const run=h*c/s,width=4,edge=.13
  block(x,width,entry,entry+run,h,'slope')
  function slab(name:string,cx:number,w:number,tint:string){
    const draw=box(id+name,[cx,0,entry+run/2+h*s/(2*c)],[w,h/c,h/s],tint,true)
    draw.rotation=[-Math.sin(angle/2),0,0,Math.cos(angle/2)]
  }
  slab('-slope',x,width-2*edge,color)
  slab('-left',x-width/2+edge/2,edge,trim)
  slab('-right',x+width/2-edge/2,edge,trim)
  deck(id+'-deck',x,entry+run,width,4,h,color)
}
ramp('gentle',-6,12,1.2,'#73c6c0')
ramp('steep',6,22,1.8,'#edab65')
const stair=block(0,4,entry,entry+count*tread,count*rise,'stairs')
for(let i=0;i<count;i++){
  const start=entry+i*tread,h=(i+1)*rise,z=start+tread/2
  solids.push({...stair,start,end:start+tread,top:h,grade:0,normal:up})
  box('riser-'+i,[0,(h-.045)/2,z],[4,h-.045,tread],concrete)
  box('nose-'+i,[0,h-.0225,start+.02],[4,.045,.04],trim)
  box('tread-'+i,[0,h-.0225,z+.02],[4,.045,tread-.04],'#bedcf4',true)
}
deck('stair-deck',0,stair.end,4,4,stair.top,'#9ec9ed')
deck('vault',0,-11,3,.45,.9,'#ffae50','vault')
deck('waist',-12,-5,4,3,1.1,'#73c6c0','clamber')
deck('chest',-12,2,4,3,1.5,'#edab65','clamber')
deck('pedestal',11.5,-.45,1.65,.9,.85,'#c2d8ed')

function sample(x:number,z:number,refY:number,foot:boolean):Surface{
  for(const b of blocks){
    if(x<b.left||x>b.right||z<b.start||z>=b.end)continue
    const treadTop=foot&&b.kind==='stairs'
    const height=treadTop?rise*Math.min(count,1+Math.floor((z-b.start)/tread+1e-9)):
      b.grade?(z-b.start)*b.grade:b.top
    if(height<=refY+.45)return {height,normal:treadTop?up:b.normal,kind:b.kind}
  }
  return yard
}

export function sampleRootGround(x:number,z:number,refY:number){return sample(x,z,refY,false)}
export function sampleFootSurface(x:number,z:number,refY:number){return sample(x,z,refY,true)}

// Centre the shoe on a tread, leaving room for the toe roll before
// the next riser. The trailing end may overhang the open edge.
export function treadCentre(x:number,z:number){
  if(x<stair.left||x>stair.right||z<stair.start-tread||z>=stair.end)return z
  if(z<stair.start)return Math.min(z,stair.start-.155)
  return stair.start+(Math.floor((z-stair.start)/tread)+.5)*tread-.04
}

// Lead a swinging shoe over a nosing before the toe crosses its edge.
export function swingHeight(x:number,z:number,refY:number,height:number){
  const ahead=sampleFootSurface(x,z+rise,refY)
  if(ahead.kind!=='stairs'||ahead.height<=height)return height
  const t=Math.min(1,((z+rise-stair.start)%tread)/rise)
  return height+(ahead.height-height)*t*t*(3-2*t)
}

// Horizontal travel still blocked by a riser at this point in the swing.
export function riserOverlap(x:number,y:number,z:number){
  if(x<stair.left||x>stair.right||z<stair.start||z>=stair.end||y>=stair.top)return 0
  const edge=stair.start+Math.max(0,Math.floor(y/rise))*tread
  return Math.max(0,z-edge+.008)
}

// Horizontal circle vs rectangle. Resolve only the component into the wall.
// Sloping entrances use the height at the nearest point, including at corners.
const bound=(v:number,low:number,high:number)=>Math.max(low,Math.min(high,v))
export function resolveCapsule(x:number,y:number,z:number,radius:number,height:number){
  for(const b of blocks){
    if(y+height<=0||x<b.left-radius||x>b.right+radius||z<b.start-radius||z>b.end+radius)continue
    const px=bound(x,b.left,b.right),pz=bound(z,b.start,b.end)
    if((b.grade?(pz-b.start)*b.grade:b.top)<=y+.22)continue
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
export function probeLedge(x:number,y:number,z:number,yaw:number){
  const dx=Math.sin(yaw),dz=Math.cos(yaw),radius=capsuleRadius
  for(const b of blocks){
    const h=b.top-y
    if(!b.action||(b.action==='vault'?Math.abs(h-.9)>.08:h<.95||h>1.65))continue
    const side=Math.abs(dx)>Math.abs(dz)
    if(side&&b.action==='vault')continue // The long axis is not a low hurdle.
    const dist=side?((dx>0?b.left:b.right)-x)/dx:((dz>0?b.start:b.end)-z)/dz
    if(dist<0||dist>1.2)continue
    const ex=x+dx*dist,ez=z+dz*dist
    if(side?ez<b.start+radius||ez>b.end-radius:ex<b.left+radius||ex>b.right-radius)continue
    const nx=side?-Math.sign(dx):0,nz=side?0:-Math.sign(dz)
    const depth=side?b.right-b.left:b.end-b.start
    // Test body clearance over the lip and at the landing on the far side.
    const travel=b.action==='vault'?depth+radius:radius
    const tx=ex-nx*travel,tz=ez-nz*travel
    const clear=blocks.every(other=>other===b||other.top<=b.top||
      tx+radius<=other.left||tx-radius>=other.right||tz+radius<=other.start||tz-radius>=other.end)
    if(clear)return {kind:b.action,depth,edge:[ex,b.top,ez] as Vec3,height:b.top,normal:[nx,0,nz] as Vec3,clear}
  }
  return null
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
