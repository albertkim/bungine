import {vertexFloats,type V,type SlotColor,type Placement,type Mobility,type Deformation,type Draw} from './api'

// Immutable rest geometry is shared by skinned actors. Each actor supplies
// its own matrix palette and receives a GPU vertex buffer for all passes.
export type MeshSkin={
  source:{rest:Float32Array<ArrayBuffer>,starts:Uint32Array<ArrayBuffer>,joints:Uint16Array<ArrayBuffer>,weights:Float32Array<ArrayBuffer>,stride:number}
  palette:Float32Array<ArrayBuffer>
  center:V
  span:number
}

export type MeshRange={slot:string,firstIndex:number,indexCount:number}
export type MeshLOD={indices:Uint32Array<ArrayBuffer>,ranges:MeshRange[],error:number}

// In serialized static meshes, sign(tangent.w) is handedness and its
// magnitude is 1 + baked vertex AO. Source tangents remain unit-signed.
export type Mesh=Placement&{
  id:string
  vertices:Float32Array<ArrayBuffer>
  lods:MeshLOD[]
  slots:string[]
  size:V
  center:V
  slotColors?:Readonly<Record<string,SlotColor>>
  skin?:MeshSkin
  /** Calibrated screen-space pixel error threshold for LOD transitions. */
  lodPixelError?:number
  /** Increment when updating dynamic vertex data or skin pose. */
  revision?:number
  /** Optional procedural wind sway and blade metadata. */
  vegetation?:{bend:number,blade?:boolean}
}

export type MeshLibrary=Readonly<Record<string,Mesh>>
export type MeshSource=Placement&{
  id:string
  positions:ArrayLike<number>
  indices:ArrayLike<number>
  normals?:ArrayLike<number>
  uvs?:ArrayLike<number>
  tangents?:ArrayLike<number>
  ranges?:readonly MeshRange[]
  detail?:'full'|'auto'
}

type MeshProperties=Pick<Mesh,'id'|'skin'|'revision'|'vegetation'|keyof Placement>

export function validateMeshPlacement(mesh:MeshProperties){
  if(mesh.skin&&mesh.revision===undefined)throw Error('Mesh '+mesh.id+' / skin requires a revision')
  if(mesh.mobility!==undefined&&!['static','movable','dynamic'].includes(mesh.mobility))
    throw Error('Mesh '+mesh.id+' / invalid mobility')
  if(mesh.castShadow!==undefined&&typeof mesh.castShadow!=='boolean')throw Error('Mesh '+mesh.id+' / invalid castShadow')
  if(mesh.deformation!==undefined&&mesh.deformation!==meshDeformation(mesh))
    throw Error('Mesh '+mesh.id+' / expected '+meshDeformation(mesh)+' deformation')
}

export function meshDeformation(mesh?:MeshProperties):Deformation{
  if(mesh?.skin)return 'skeletal'
  if(mesh?.revision!==undefined)return 'procedural'
  return (mesh?.vegetation?.bend??0)>0?'wind':'rigid'
}

export function resolvePlacement(draw:Draw,meshes?:MeshLibrary,defaultMobility:Mobility='static'):Required<Placement>{
  const mesh=draw.mesh?meshes?.[draw.mesh]:undefined
  return {
    mobility:draw.mobility??mesh?.mobility??defaultMobility,
    deformation:draw.deformation??mesh?.deformation??meshDeformation(mesh),
    castShadow:draw.castShadow??mesh?.castShadow??true
  }
}

export {vertexFloats}
const axes=[0,1,2]
const valid=(id:string)=>typeof id==='string'&&/^[a-z][a-z0-9]*(?:-[a-z0-9]+)*$/.test(id)
const sub=(a:V,b:V):V=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]]
const cross=(a:V,b:V):V=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
const dot=(a:V,b:V)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
const mul=(a:V,f:number):V=>[a[0]*f,a[1]*f,a[2]*f]
function unit(a:V):V{
  const d=Math.hypot(...a)
  if(!d||!Number.isFinite(d))throw Error('Missing or invalid mesh direction')
  return mul(a,1/d)
}
function triples(n:number){return Array.from({length:n},():V=>[0,0,0])}
function accumulate(sum:V,a:V){for(let i=0;i<3;i++)sum[i]+=a[i]}
type Face={v:V,slot:string}
function level(faces:Face[],error:number):MeshLOD{
  const indices=new Uint32Array(3*faces.length),ranges:MeshRange[]=[]
  let i=0
  for(const {v,slot} of faces){
    if(ranges.at(-1)?.slot!==slot)ranges.push({slot,firstIndex:i,indexCount:0})
    indices.set(v,i)
    ranges[ranges.length-1].indexCount+=3
    i+=3
  }
  return {indices,ranges,error}
}

export function cookMesh(source:MeshSource):Omit<Mesh,'skin'|'slotColors'>{
  const {id,positions,indices,normals,tangents,uvs}=source
  const fail=(msg:string):never=>{throw Error('Mesh '+id+' / '+msg)}
  if(source.detail!==undefined&&source.detail!=='full'&&source.detail!=='auto')fail('Invalid detail policy')
  if(!valid(id))fail('Invalid asset ID')
  validateMeshPlacement(source)
  if(!positions?.length||positions.length%3||!indices?.length||indices.length%3)fail('Expected indexed triangles')
  const count=positions.length/3
  function check(data:ArrayLike<number>,width:number,label:string){
    if(data.length!==count*width)fail('Invalid '+label+' count')
    for(let i=0;i<data.length;i++)if(!Number.isFinite(data[i])||!Number.isFinite(Math.fround(data[i])))fail('Invalid '+label)
  }
  check(positions,3,'position')
  if(normals)check(normals,3,'normal')
  if(uvs)check(uvs,2,'UV')
  if(tangents)check(tangents,4,'tangent')
  const lo:V=[Infinity,Infinity,Infinity],hi:V=[-Infinity,-Infinity,-Infinity]
  for(let i=0;i<indices.length;i++){
    const k=indices[i]
    if(!Number.isInteger(k)||k<0||k>=count)fail('Invalid index '+k)
    for(let a=0;a<3;a++){
      const x=positions[3*k+a]
      lo[a]=Math.min(lo[a],x);hi[a]=Math.max(hi[a],x)
    }
  }
  const center=axes.map(i=>(lo[i]+hi[i])*.5) as V
  const size=axes.map(i=>hi[i]-lo[i]||1) as V
  const p=Array.from({length:count},(_,k)=>axes.map(i=>Math.fround((positions[3*k+i]-center[i])/size[i])) as V)
  const sums=triples(count)
  const batches=new Map<string,Face[]>()
  let cursor=0
  for(const {slot,firstIndex,indexCount} of source.ranges??[{slot:'base',firstIndex:0,indexCount:indices.length}]){
    if(!valid(slot)||firstIndex!==cursor||!Number.isInteger(indexCount)||indexCount<=0||indexCount%3||cursor+indexCount>indices.length)
      fail('Invalid material range')
    const batch=batches.get(slot)??[]
    batches.set(slot,batch)
    for(;cursor<firstIndex+indexCount;cursor+=3){
      const v:V=[indices[cursor],indices[cursor+1],indices[cursor+2]]
      const [a,b,c]=v
      const normal=cross(sub(p[b],p[a]),sub(p[c],p[a]))
      if(!dot(normal,normal))fail('Degenerate triangle at '+cursor)
      if(!normals)for(const i of v)accumulate(sums[i],normal)
      batch.push({v,slot})
    }
  }
  if(cursor!==indices.length)fail('Incomplete material ranges')

  const weld=new Map<string,number>(),packed:number[]=[],points:V[]=[],directions:V[]=[],along:V[]=[],across:V[]=[]
  const faces=[...batches.values()].flat()
  for(const f of faces){
    const [a,b,c]=f.v
    const e1=sub(p[b],p[a]),e2=sub(p[c],p[a])
    const triangle=cross(e1,e2)
    let axis=0
    for(const i of axes)if(Math.abs(triangle[i])>Math.abs(triangle[axis]))axis=i
    const uv=f.v.map(i=>uvs?[uvs[2*i],uvs[2*i+1]]:[p[i][(axis+1)%3]*Math.sign(triangle[axis]),p[i][(axis+2)%3]])
    const du=uv[1][0]-uv[0][0],dv=uv[1][1]-uv[0][1],su=uv[2][0]-uv[0][0],sv=uv[2][1]-uv[0][1]
    const det=du*sv-dv*su
    const factor=Math.abs(det)>1e-15?Math.hypot(...triangle)/det:0
    const t=mul(sub(mul(e1,sv),mul(e2,dv)),factor)
    const bit=mul(sub(mul(e2,du),mul(e1,su)),factor)
    for(let j=0;j<3;j++){
      const k=f.v[j]
      const n=unit(normals?axes.map(i=>normals[k*3+i]*size[i]) as V:sums[k])
      const tangent=tangents?axes.map(i=>tangents[4*k+i]/size[i]) as V:undefined
      const sign=tangents?tangents[4*k+3]:Math.sign(det)
      if(tangents&&Math.abs(sign)!==1)fail('Invalid tangent handedness')
      const record=[...p[k],...n,...uv[j]].map(Math.fround)
      const key=[...record,...(tangent??[]),sign].join(',')
      let index=weld.get(key)
      if(index===undefined){
        index=points.length;weld.set(key,index)
        points.push(p[k]);directions.push(n);along.push(tangent??[0,0,0]);across.push([0,0,0])
        packed.push(...record,0,0,0,sign)
      }
      if(!tangent){accumulate(along[index],t);accumulate(across[index],bit)}
      f.v[j]=index
    }
  }
  for(let i=0;i<points.length;i++){
    const n=directions[i]
    let t=sub(along[i],mul(n,dot(n,along[i])))
    if(dot(t,t)<1e-24){
      if(tangents)fail('Invalid tangent')
      t=cross(Math.abs(n[0])<.8?[1,0,0]:[0,1,0],n)
    }
    const v=unit(t),offset=i*vertexFloats+8
    packed[offset]=v[0];packed[offset+1]=v[1];packed[offset+2]=v[2]
    if(!tangents)packed[offset+3]=dot(cross(n,v),across[i])<0?-1:1
  }
  const vertices=new Float32Array(packed)
  const {mobility,deformation,castShadow}=source
  return {id,center,size,vertices,slots:[...batches.keys()],mobility,deformation,castShadow,
    lods:source.detail==='full'?[level(faces,0)]:levels(faces,points,directions,vertices)}
}

export function registerMeshes(sources:readonly MeshSource[]):MeshLibrary{
  const registry:Record<string,Mesh>=Object.create(null)
  for(const source of sources){
    if(Object.hasOwn(registry,source.id))throw Error('Duplicate mesh '+source.id)
    registry[source.id]=cookMesh(source)
  }
  return Object.freeze(registry)
}

function levels(faces:Face[],points:V[],directions:V[],vertices:Float32Array){
  const lods=[level(faces,0)]
  let error=0
  const area=([a,b,c]:V)=>cross(sub(points[b],points[a]),sub(points[c],points[a]))
  function uvArea([a,b,c]:V){
    a=a*vertexFloats+6;b=b*vertexFloats+6;c=c*vertexFloats+6
    return (vertices[b]-vertices[a])*(vertices[c+1]-vertices[a+1])-
           (vertices[c]-vertices[a])*(vertices[b+1]-vertices[a+1])
  }
  for(let pass=0;pass<12&&faces.length>32&&lods.length<4;pass++){
    const incident=new Map<number,Face[]>(),links=new Map<number,Set<number>>()
    for(const f of faces)for(let k=0;k<3;k++){
      const a=f.v[k]
      if(!incident.has(a)){incident.set(a,[]);links.set(a,new Set())}
      incident.get(a)!.push(f)
      const ring=links.get(a)!
      ring.add(f.v[(k+1)%3]);ring.add(f.v[(k+2)%3])
    }
    const slots=new Map<number,Set<string>>(),pinned=new Set<number>()
    for(const [a,tris] of incident){
      slots.set(a,new Set(tris.map(f=>f.slot)))
      const ring=links.get(a)!
      if(tris.length!==ring.size||ring.size>32||ring.size<4){pinned.add(a);continue}
      for(const b of ring){
        if(tris.filter(f=>f.v.includes(b)).length!==2){pinned.add(a);break}
      }
    }
    const choices:{a:number,b:number,cost:number,deviation:number}[]=[]
    for(const [a,tris] of incident){
      if(pinned.has(a))continue
      const ring=links.get(a)!,materials=slots.get(a)!
      if(materials.size>2)continue
      const planes=tris.map(f=>unit(area(f.v)))
      let best:typeof choices[number]|undefined
      for(const b of ring){
        if(pinned.has(b)||dot(directions[a],directions[b])<.92)continue
        const target=slots.get(b)!
        if(target.size!==materials.size||!target.has(tris[0].slot))continue
        if(materials.size===2&&new Set(tris.filter(f=>f.v.includes(b)).map(f=>f.slot)).size!==2)continue
        let shared=0
        for(const c of ring)if(links.get(b)!.has(c))shared++
        if(shared!==2)continue
        const delta=sub(points[b],points[a])
        let deviation=0
        for(const plane of planes)deviation=Math.max(deviation,Math.abs(dot(plane,delta)))
        const cost=deviation+.04*Math.hypot(...delta)
        if(cost>.055||cost>=(best?.cost??Infinity))continue
        let ok=true
        for(let i=0;i<tris.length;i++){
          const v=tris[i].v
          if(v.includes(b))continue
          const next=v.map(k=>k===a?b:k) as V,n=area(next)
          if(dot(planes[i],n)<=.82*Math.hypot(...n)||uvArea(v)!==0&&uvArea(v)*uvArea(next)<=0){
            ok=false;break
          }
        }
        if(ok)best={a,b,cost,deviation}
      }
      if(best)choices.push(best)
    }
    if(!choices.length)break
    choices.sort((a,b)=>a.cost-b.cost)
    const remap=new Map<number,number>(),blocked=new Set<number>()
    let worst=0
    for(const {a,b,deviation} of choices){
      if(blocked.has(a)||blocked.has(b))continue
      remap.set(a,b)
      for(const i of [a,b])for(const k of links.get(i)!)blocked.add(k)
      worst=Math.max(worst,deviation)
    }
    error+=worst
    const next:Face[]=[]
    for(const f of faces){
      const v=f.v.map(k=>remap.get(k)??k) as V
      if(v[0]!==v[1]&&v[0]!==v[2]&&v[1]!==v[2])next.push({v,slot:f.slot})
    }
    faces=next
    if(faces.length*3<=lods.at(-1)!.indices.length*.63)lods.push(level(faces,error))
  }
  if(faces.length*3<=lods.at(-1)!.indices.length*.84)lods.push(level(faces,error))
  return lods
}
