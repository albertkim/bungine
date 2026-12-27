import type {Camera,Draw,V} from './api'
import type {MeshLibrary} from './mesh'
import {basis,frustum} from './view'

// LOD changes the index stream, never the packed instance row. Keep
// reflection and shadow inputs independent of the current camera.
const sources=new WeakMap<Draw,Draw>()
export function staticSource(d:Draw){return d.lod?sources.get(d)??d:d}

export function projectedLod(
  levels:readonly {error:number,indices:number|Uint32Array}[]|undefined,
  size:V,
  projection:number,
  previous:number,
  pixelError?:number
){
  if(levels&&pixelError!==undefined){
    const scale=Math.max(...size)*projection
    let lod=0
    while(lod+1<levels.length&&levels[lod+1].error*scale<=pixelError*(lod<previous?76/60:1))lod++
    return lod
  }
  const diameter=Math.hypot(...size)*projection,scale=Math.max(...size)*projection
  const stream=levels?.[0].indices
  const triangles=(typeof stream==='number'?stream:stream?.length??0)/3
  const threshold=Math.max(60,(triangles>=20000?3:2)*Math.sqrt(triangles))
  let lod=0
  for(let i=1;i<(levels?.length??2);i++){
    const margin=i<=previous?76/60:1
    if(diameter>=threshold*margin/2**(i-1)||(levels&&levels[i].error*scale>1.5*margin))break
    lod=i
  }
  return lod
}

type Bounds=Pick<Draw,'p'|'s'>
function worldBounds(d:Draw):Bounds{
  if(!d.yaw&&!d.rotation)return d
  if(d.rotation){
    const r=Math.hypot(...d.s)
    return {p:d.p,s:[r,r,r]}
  }
  const c=Math.abs(Math.cos(d.yaw!)),s=Math.abs(Math.sin(d.yaw!))
  return {p:d.p,s:[d.s[0]*c+d.s[2]*s,d.s[1],d.s[0]*s+d.s[2]*c]}
}

export type SceneIndexOptions={
  /** Spatial cell edge length in metres (default 12). */
  cellSize?:number
  /** Optional mesh library for projected-error LOD selection. */
  meshes?:MeshLibrary
  /** Force full LOD0 detail on every mesh. */
  fullDetail?:boolean
  /** Optional IDs of draws treated as solid axis-aligned occluder walls. */
  occluders?:ReadonlySet<string>
}

type Face={box:Bounds,axis:number,u:number,v:number,area:number}
type Cone=Face & {sign:number,distance:number,score:number}

function extractOccluders(items:readonly {draw:Draw}[],solid:ReadonlySet<string>){
  const result:Face[]=[]
  for(const {draw} of items){
    if(!solid.has(draw.id)||draw.yaw||draw.rotation||draw.mesh)continue
    for(let axis=0;axis<3;axis++){
      const u=(axis+1)%3,v=(axis+2)%3,area=draw.s[u]*draw.s[v]
      if(area>=4&&Math.min(draw.s[u],draw.s[v])>=1)result.push({box:draw,axis,u,v,area})
    }
  }
  return result
}

function activeOccluders(candidates:Face[],eye:V,front:V,nearRadius:number){
  const limit=32,best:Cone[]=[]
  for(const face of candidates){
    const {box:{p,s},axis,u,v,area}=face
    const delta=p[axis]-eye[axis],sign=Math.sign(delta)
    const distance=Math.abs(delta)-s[axis]*.5
    if(distance<=nearRadius)continue
    const x=p[u]-eye[u],y=p[v]-eye[v]
    const depth=front[axis]*sign*distance+front[u]*x+front[v]*y
    if(depth+.5*(Math.abs(front[u])*s[u]+Math.abs(front[v])*s[v])<=0)continue
    const dx=Math.max(0,Math.abs(x)-s[u]*.5),dy=Math.max(0,Math.abs(y)-s[v]*.5)
    const r2=distance*distance+dx*dx+dy*dy
    const score=Math.min(area,4*r2)*distance/(r2*Math.sqrt(r2))
    if(score<.003||(best.length===limit&&score<=best[limit-1].score))continue
    let i=best.length
    while(i&&best[i-1].score<score)i--
    best.splice(i,0,{...face,sign,distance,score})
    if(best.length>limit)best.pop()
  }
  return best
}

function covered(c:Cone,eye:V,i:number,lo:V,hi:V,near:number,far:number){
  const mid=c.box.p[i]-eye[i],extent=c.box.s[i]*.5-.002
  const min=mid-extent,max=mid+extent
  return (lo[i]-eye[i])*c.distance>min*(min>0?far:near)&&
         (hi[i]-eye[i])*c.distance<max*(max>0?near:far)
}

function isOccluded(cones:Cone[],eye:V,lo:V,hi:V){
  for(const c of cones){
    const axis=c.axis
    const near=c.sign>0?lo[axis]-eye[axis]:eye[axis]-hi[axis]
    if(near<=c.distance+.005)continue
    const far=near+hi[axis]-lo[axis]
    if(covered(c,eye,c.u,lo,hi,near,far)&&covered(c,eye,c.v,lo,hi,near,far))return true
  }
  return false
}

// Generic spatial visibility and LOD index over renderer Draw items.
export function createSceneIndex(draws:readonly Draw[],options:SceneIndexOptions={}){
  const span=options.cellSize??12
  const meshes=options.meshes
  const fullDetail=!!options.fullDetail
  const groups=new Map<string,{draw:Draw,box:Bounds}[]>()
  for(const draw of draws){
    const key=Math.floor(draw.p[0]/span)+':'+Math.floor(draw.p[2]/span)
    let list=groups.get(key)
    if(!list){list=[];groups.set(key,list)}
    list.push({draw,box:worldBounds(draw)})
  }
  const cells=Array.from(groups.values(),items=>{
    const lo:V=[Infinity,Infinity,Infinity],hi:V=[-Infinity,-Infinity,-Infinity]
    for(const {box} of items){
      for(let i=0;i<3;i++){
        lo[i]=Math.min(lo[i],box.p[i]-box.s[i]*.5)
        hi[i]=Math.max(hi[i],box.p[i]+box.s[i]*.5)
      }
    }
    return {
      items,lo,hi,
      bounds:{p:lo.map((v,i)=>(hi[i]+v)*.5) as V,s:lo.map((v,i)=>hi[i]-v) as V}
    }
  })
  const candidates=!fullDetail&&options.occluders?.size
    ?extractOccluders(cells.flatMap(c=>c.items),options.occluders)
    :[]
  const lastLod=new Map<string,number>()

  function collect(camera:Camera,aspect:number,height:number,out:Draw[]=[]):Draw[]{
    const tan=Math.tan(camera.fov*.5)
    const padded=2*Math.atan(tan*(1+2/Math.max(1,height*Math.min(1,aspect))))
    const visible=frustum({...camera,fov:padded},aspect,.1)
    const {front}=basis(camera)
    const nearRadius=(camera.near??.025)*Math.hypot(1,Math.tan(padded*.5)*Math.hypot(1,aspect))
    const cones=candidates.length?activeOccluders(candidates,camera.p,front,Math.max(.05,nearRadius+.002)):[]
    const pixels=height/(2*tan)
    for(const cell of cells){
      if(!visible(cell.bounds))continue
      if(cones.length&&isOccluded(cones,camera.p,cell.lo,cell.hi))continue
      for(const {draw,box} of cell.items){
        if(!visible(box))continue
        const mesh=draw.mesh&&!fullDetail?meshes?.[draw.mesh]:undefined
        if(mesh&&mesh.lods.length>1){
          let depth=0
          for(let i=0;i<3;i++)depth+=(box.p[i]-camera.p[i])*front[i]-.5*Math.abs(front[i])*box.s[i]
          const size=mesh.lodPixelError===undefined?box.s:draw.s
          const budget=mesh.lodPixelError===undefined?undefined:mesh.lodPixelError*1.25
          const lod=projectedLod(mesh.lods,size,pixels/Math.max(.01,depth),lastLod.get(draw.id)??0,budget)
          if(lod)lastLod.set(draw.id,lod);else lastLod.delete(draw.id)
          const item=!lod&&!draw.lod?draw:{...draw,lod}
          if(lod)sources.set(item,draw)
          out.push(item)
        }else{
          out.push(draw)
        }
      }
    }
    return out
  }
  return {collect}
}
