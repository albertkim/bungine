import {vertexFloats,type Draw,type V} from '../../../runtime/renderer/src/api.ts'
import {lightAxis,validateLights,type LocalLight} from '../../../runtime/renderer/src/lights.ts'
import type {Mesh} from '../../../runtime/renderer/src/mesh.ts'

const sub=(a:V,b:V):V=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]]
const addScaled=(a:V,b:V,t:number):V=>[a[0]+b[0]*t,a[1]+b[1]*t,a[2]+b[2]*t]
const dot=(a:V,b:V)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
const cross=(a:V,b:V):V=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
function unit(a:V):V{
  const d=Math.sqrt(dot(a,a))
  return [a[0]/d,a[1]/d,a[2]/d]
}
type Triangle={p:[V,V,V],n:[V,V,V],indices:V,face:number}

export function triangles(draw:Draw,mesh?:Mesh):Triangle[]{
  const half=-(draw.yaw??0)/2
  const [x,y,z,w]=draw.rotation??[0,Math.sin(half),0,Math.cos(half)]
  const q:V=[x,y,z]
  const rotate=(v:V)=>addScaled(v,cross(q,addScaled(cross(q,v),v,w)),2)
  const [sx,sy,sz]=draw.s
  const position=(x:number,y:number,z:number)=>addScaled(draw.p,rotate([x*sx,y*sy,z*sz]),1)
  const result:Triangle[]=[]
  if(mesh){
    const p:V[]=[],n:V[]=[],v=mesh.vertices
    for(let i=0;i<v.length;i+=vertexFloats){
      p.push(position(v[i],v[i+1],v[i+2]))
      n.push(unit(rotate([v[i+3]/sx,v[i+4]/sy,v[i+5]/sz])))
    }
    const ids=mesh.lods[draw.lod??0].indices
    for(let i=0;i<ids.length;i+=3){
      const a=ids[i],b=ids[i+1],c=ids[i+2]
      result.push({p:[p[a],p[b],p[c]],n:[n[a],n[b],n[c]],indices:[a,b,c],face:i/3})
    }
    return result
  }
  if(draw.mesh)throw Error('Missing mesh '+draw.mesh)
  // Same face order, UV basis and diagonal as cube() in world.wgsl.
  for(let face=0;face<6;face++){
    const axis=face>>1,side=face%2?1:-1
    const normal:V=[0,0,0]
    normal[axis]=side
    const n=rotate(normal)
    const p=[[-1,-1],[1,-1],[1,1],[-1,1]].map(([u,v])=>{
      const corner:V=[0,0,0]
      corner[axis]=side*.5
      corner[(axis+1)%3]=u*side*.5
      corner[(axis+2)%3]=v*.5
      return position(...corner)
    })
    for(const b of [1,2])result.push({p:[p[0],p[b],p[b+1]],n:[n,n,n],indices:[0,b,b+1],face})
  }
  return result
}

type Bounds={lo:V,hi:V}
type Tree<T>=Bounds&({items:T[]}|{left:Tree<T>,right:Tree<T>,axis:number})
function build<T extends Bounds>(items:T[]):Tree<T>{
  const lo:V=[Infinity,Infinity,Infinity],hi:V=[-Infinity,-Infinity,-Infinity]
  for(const item of items)for(let k=0;k<3;k++){
    lo[k]=Math.min(lo[k],item.lo[k])
    hi[k]=Math.max(hi[k],item.hi[k])
  }
  if(items.length<=6)return {lo,hi,items}
  const span=sub(hi,lo),axis=span.indexOf(Math.max(...span)),mid=items.length>>1
  items.sort((a,b)=>a.lo[axis]+a.hi[axis]-b.lo[axis]-b.hi[axis])
  return {lo,hi,axis,left:build(items.slice(0,mid)),right:build(items.slice(mid))}
}

const bias=.0001
type Face=Bounds&{a:V,ab:V,ac:V,n:Triangle['n']}
function shape(mesh?:Mesh,lod=0){
  const unitDraw:Draw={id:'unit',p:[0,0,0],s:[1,1,1],color:'#ffffff',lod}
  return build(triangles(unitDraw,mesh).map(({p:[a,b,c],n}):Face=>({
    a,n,ab:sub(b,a),ac:sub(c,a),
    lo:a.map((x,i)=>Math.min(x,b[i],c[i])) as V,hi:a.map((x,i)=>Math.max(x,b[i],c[i])) as V
  })))
}

function crosses(box:Bounds,o:V,d:V,limit:number){
  let near=-bias*.1
  for(let k=0;k<3;k++){
    const a=box.lo[k]-o[k],b=box.hi[k]-o[k]
    if(!d[k]){
      if(a>0||b<0)return false
      continue
    }
    const x=a/d[k],y=b/d[k]
    near=Math.max(near,Math.min(x,y))
    limit=Math.min(limit,Math.max(x,y))
    if(near>limit)return false
  }
  return true
}

// One object-space tree per mesh LOD. Repeated placements only store their
// transform, albedo and world bounds. Ray parameters stay in world units.
function acceleration(draws:Draw[],meshes:Record<string,Mesh>){
  const shapes=new Map<Mesh|undefined,Map<number,Tree<Face>>>()
  const placements=draws.map(draw=>{
    const mesh=draw.mesh?meshes[draw.mesh]:undefined,lod=draw.lod??0
    let levels=shapes.get(mesh)
    if(!levels)shapes.set(mesh,levels=new Map())
    if(!levels.has(lod))levels.set(lod,shape(mesh,lod))
    const tree=levels.get(lod)!
    const {p,s}=draw,angle=-(draw.yaw??0)/2
    const [x,y,z,w]=draw.rotation??[0,Math.sin(angle),0,Math.cos(angle)]
    const q:V=[x,y,z]
    const spin=(v:V,r:number)=>addScaled(v,cross(q,addScaled(cross(q,v),v,r)),2)
    const divide=(v:V):V=>[v[0]/s[0],v[1]/s[1],v[2]/s[2]]
    const inverse=(v:V)=>divide(spin(v,-w))
    const normal=(v:V)=>unit(spin(divide(v),w))
    const lo:V=[Infinity,Infinity,Infinity],hi:V=[-Infinity,-Infinity,-Infinity]
    for(let i=0;i<8;i++){
      const v=spin(s.map((k,j)=>k*((i>>j)&1?tree.hi[j]:tree.lo[j])) as V,w)
      for(let j=0;j<3;j++){
        lo[j]=Math.min(lo[j],p[j]+v[j])
        hi[j]=Math.max(hi[j],p[j]+v[j])
      }
    }
    const rgb=parseInt(draw.color.slice(1),16)
    const channel=(c:number)=>((c&255)/255)**2*(1-(draw.metallic??0))
    const albedo:V=[channel(rgb>>16),channel(rgb>>8),channel(rgb)]
    return {lo,hi,p,inverse,normal,tree,albedo}
  })
  type Instance=typeof placements[number]
  const root=build(placements)
  return function trace(origin:V,d:V,limit:number,any:boolean,contacts=false){
    let hit:Instance|undefined,face:Face|undefined,u=0,v=0
    function visit(node:Tree<Face>,item:Instance,o:V,dir:V){
      if(!crosses(node,o,dir,limit))return
      if(!('items' in node)){
        const forward=dir[node.axis]>=0
        visit(forward?node.left:node.right,item,o,dir)
        if(!any||!hit)visit(forward?node.right:node.left,item,o,dir)
        return
      }
      for(const tri of node.items){
        const {ab,ac,a}=tri
        const h=cross(dir,ac),det=dot(ab,h)
        if(!det)continue
        const s=sub(o,a),x=dot(s,h)/det
        if(x<0||x>1)continue
        const q=cross(s,ab),y=dot(dir,q)/det
        if(y<0||x+y>1)continue
        const t=dot(ac,q)/det
        if(t>=limit)continue
        if(t<=bias*.1&&(!contacts||t< -bias*.1||dot(dir,tri.n[0])>=0))continue
        hit=item;face=tri;limit=t;u=x;v=y
        if(any)return
      }
    }
    function world(node:Tree<Instance>){
      if(!crosses(node,origin,d,limit))return
      if(!('items' in node)){
        const forward=d[node.axis]>=0
        world(forward?node.left:node.right)
        if(!any||!hit)world(forward?node.right:node.left)
        return
      }
      for(const item of node.items){
        if(!crosses(item,origin,d,limit))continue
        visit(item.tree,item,item.inverse(sub(origin,item.p)),item.inverse(d))
        if(any&&hit)return
      }
    }
    world(root)
    return hit&&{item:hit,face:face!,t:limit,u,v}
  }
}
// Spiral points on a disk, projected onto the cosine-weighted hemisphere.
function hemisphere(samples:number){
  const local=Array.from({length:samples},(_,i):V=>{
    const r2=(i+.5)/samples,r=Math.sqrt(r2),angle=i*Math.PI*(3-Math.sqrt(5))
    return [r*Math.cos(angle),r*Math.sin(angle),Math.sqrt(1-r2)]
  })
  return (n:V,ray:(d:V)=>void)=>{
    const x=lightAxis(n),y=cross(n,x)
    for(const [a,b,c] of local)ray(addScaled(addScaled([n[0]*c,n[1]*c,n[2]*c],x,a),y,b))
  }
}

function emitter(light:LocalLight,count:number){
  const rgb=parseInt(light.color.slice(1),16)
  const channel=(value:number)=>{
    const c=(value&255)/255
    return (c<=.04045?c/12.92:((c+.055)/1.055)**2.4)*light.intensity
  }
  const power:V=[channel(rgb>>16),channel(rgb>>8),channel(rgb)]
  const dir:V=light.direction??[0,-1,0],area=light.kind==='rect'
  const points:V[]=[]
  if(area){
    const x=light.axis??lightAxis(dir),y=cross(dir,x)
    // Equal-area rows, with extra samples spread over the wider rows.
    const rows=Math.max(1,Math.min(count,Math.round(Math.sqrt(count*light.height!/light.width!))))
    for(let j=0;j<rows;j++){
      const start=Math.round(j*count/rows),end=Math.round((j+1)*count/rows)
      const row=addScaled(light.p,y,((start+end)/(2*count)-.5)*light.height!)
      for(let i=0;i<end-start;i++)points.push(addScaled(row,x,((i+.5)/(end-start)-.5)*light.width!))
    }
  }else points.push(light.p)
  const cone=light.kind==='spot'
  const outer=cone?Math.cos(light.outer!*Math.PI/180):-2
  const inner=cone?Math.cos(light.inner!*Math.PI/180):-1
  return {light,power,dir,area,points,outer,inner}
}

export type Sample={color:V,visibility:number}
type Options={direct:boolean,bounceSamples:number,lightSamples:number,occlusion?:{radius:number,samples:number}}

export function createSolver(draws:Draw[],meshes:Record<string,Mesh>,lights:LocalLight[],options:Options){
  const trace=acceleration(draws,meshes)
  const sources=validateLights(lights).filter(l=>l.intensity>0).map(l=>emitter(l,options.lightSamples))
  const sample=hemisphere(options.bounceSamples)
  function direct(p:V,n:V):V{
    const sum:V=[0,0,0],origin=addScaled(p,n,bias)
    for(const {light,power,dir,area,points,outer,inner} of sources){
      const center=sub(light.p,p),d2=dot(center,center),relative=d2/(light.range*light.range)
      if(relative>=1||d2<1e-8)continue
      const facing=-dot(center,dir)/Math.sqrt(d2)
      if(facing<=outer||(area&&facing<=0))continue
      const t=Math.min(1,(facing-outer)/(inner-outer))
      const window=(1-relative*relative)**2*t*t*(3-2*t)
      let total=0
      for(const point of points){
        const delta=sub(point,p),distance2=Math.max(.00001,dot(delta,delta))
        const cosine=dot(delta,n)/Math.sqrt(distance2)
        if(cosine<=0)continue
        if(light.shadow&&trace(origin,sub(point,origin),1,true))continue
        // Match the dense reference rectangle and point/spot kernels in lights.wgsl.
        const emission=area?Math.max(0,-dot(delta,dir)/Math.sqrt(distance2)):1
        total+=cosine*emission/(distance2+(area?0:.018))
      }
      for(let k=0;k<3;k++)sum[k]+=power[k]*window*total/points.length
    }
    return sum
  }
  function irradiance(p:V,n:V):V{
    const sum:V=options.direct?direct(p,n):[0,0,0]
    if(!options.bounceSamples||!sources.length)return sum
    const origin=addScaled(p,n,bias)
    sample(n,d=>{
      const hit=trace(origin,d,Infinity,false)
      if(!hit)return
      const {item,t,u,v,face}=hit,[a,b,c]=face.n.map(item.normal)
      const normal=unit(addScaled(addScaled(a,sub(b,a),u),sub(c,a),v))
      if(dot(normal,d)>=0)return
      const incoming=direct(addScaled(origin,d,t),normal)
      // The cosine PDF cancels the Lambertian 1/pi at the bounce.
      for(let k=0;k<3;k++)sum[k]+=incoming[k]*item.albedo[k]/options.bounceSamples
    })
    return sum
  }
  const ao=options.occlusion
  const rays=hemisphere(ao?.samples??0)
  function surface(p:V,n:V):Sample{
    const color=irradiance(p,n)
    if(!ao)return {color,visibility:1}
    const origin=addScaled(p,n,bias)
    let blocked=0
    rays(n,d=>{
      const hit=trace(origin,d,ao.radius,false,true)
      if(!hit)return
      const t=1-Math.max(0,hit.t)/ao.radius
      blocked+=t*t*(3-2*t)
    })
    return {color,visibility:1-blocked/ao.samples}
  }
  return {surface,irradiance}
}

export function bakeVertexAO(mesh:Mesh,samples=64,distance=Infinity):Mesh{
  if(mesh.skin||mesh.vegetation)throw Error('Vertex AO requires a rigid mesh')
  if(!Number.isSafeInteger(samples)||samples<1||!(distance>0))throw Error('Invalid AO samples or distance')
  const draw:Draw={id:mesh.id,mesh:mesh.id,p:mesh.center,s:mesh.size,color:'#ffffff'}
  const trace=acceleration([draw],{[mesh.id]:mesh}),sample=hemisphere(samples)
  const vertices=mesh.vertices.slice()
  for(let i=0;i<vertices.length;i+=vertexFloats){
    const p:V=[0,0,0],normal:V=[0,0,0]
    for(let k=0;k<3;k++){
      p[k]=mesh.center[k]+mesh.size[k]*vertices[i+k]
      normal[k]=vertices[i+3+k]/mesh.size[k]
    }
    const n=unit(normal),origin=addScaled(p,n,bias)
    let blocked=0
    sample(n,d=>{if(trace(origin,d,distance,true))blocked++})
    vertices[i+11]=Math.sign(vertices[i+11])*(1+blocked/samples)
  }
  return {...mesh,vertices}
}
