import type {V,Camera,Draw} from './api'

export const add=(a:V,b:V,t=1):V=>[a[0]+b[0]*t,a[1]+b[1]*t,a[2]+b[2]*t]
const dot=(a:V,b:V)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]

export function basis(c:Camera){
  const {yaw:y,pitch:p}=c
  const sy=Math.sin(y),cy=Math.cos(y),sp=Math.sin(p),cp=Math.cos(p)
  const r:V=[cy,0,sy],u:V=[-sy*sp,cp,cy*sp],front:V=[sy*cp,sp,-cy*cp]
  if(!c.roll)return {front,right:r,up:u}
  const cr=Math.cos(c.roll),sr=Math.sin(c.roll)
  return {front,right:r.map((v,i)=>cr*v+sr*u[i]) as V,up:u.map((v,i)=>cr*v-sr*r[i]) as V}
}

export function ray(c:Camera,aspect:number,x:number,y:number){
  const {front,right,up}=basis(c),t=Math.tan(c.fov/2)
  return add(add(front,right,x*t*aspect),up,y*t)
}

function frustumPlanes(c:Camera,aspect:number){
  const {front,right,up}=basis(c),v=Math.tan(c.fov/2),h=v*aspect
  return [front,add(right,front,h),add(right,front,-h).map(x=>-x) as V,add(up,front,v),add(up,front,-v).map(x=>-x) as V]
}

// Keep the entire range-limited cone if any part might enter the view.
export function beamInView(c:Camera,aspect:number,p:V,axis:V,range:number,angle:number){
  const offset=add(p,c.p,-1),cos=Math.cos(angle),sin=Math.sin(angle)
  return frustumPlanes(c,aspect).every(n=>{
    const length=Math.hypot(...n),d=dot(axis,n)/length
    const reach=d>=cos?1:Math.max(0,d*cos+Math.sqrt(Math.max(0,1-d*d))*sin)
    return dot(offset,n)/length+range*reach>=-.001
  })
}

// World-space planes, expanded conservatively for nearby shadow casters.
export function frustum(c:Camera,aspect:number,margin=0){
  const planes=frustumPlanes(c,aspect)
  return (b:Pick<Draw,'p'|'s'>)=>{
    const p=add(b.p,c.p,-1)
    return planes.every(n=>dot(p,n)+.5*(Math.abs(n[0])*b.s[0]+Math.abs(n[1])*b.s[1]+Math.abs(n[2])*b.s[2])+margin>=0)
  }
}
