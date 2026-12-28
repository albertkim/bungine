import {vertexFloats,type V,type Draw} from '../../../runtime/renderer/src/api.ts'
import {validateLights,type LocalLight} from '../../../runtime/renderer/src/lights.ts'
import type {Mesh} from '../../../runtime/renderer/src/mesh.ts'
import {drawHash,lightHash,meshHash,type BakedLighting,type Chart} from '../../../runtime/renderer/src/bakedLighting.ts'
import {atlas} from './atlas.ts'
import {createSolver,triangles} from './solver.ts'
import {meshPainter} from './raster.ts'

export {bakeVertexAO} from './solver.ts'
export {encodeBakedLighting,decodeBakedLighting,meshHash,drawHash,lightHash,type BakedLighting} from '../../../runtime/renderer/src/bakedLighting.ts'

export type Placement=Draw & {
  mobility?:'static'|'movable'
  contributeBaked?:boolean
  receiveBaked?:'none'|'lightmap'|'probe'
  texelsPerMeter?:number
}
export type Snapshot={
  instances:Placement[]
  lights:LocalLight[]
  meshes?:Record<string,Mesh>
  uv2?:Record<string,ArrayLike<number>>
  probes?:{origin:V,step:V,counts:V}
  options?:{
    sourceRevision?:string
    direct?:boolean,bounceSamples?:number,lightSamples?:number,texelsPerMeter?:number,
    maxAtlasSize?:number,receivers?:string[],occlusion?:{radius?:number,samples?:number}
  }
}
const vector=(v:V)=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite)
const positive=(x:number)=>Number.isFinite(x)&&x>0
function integer(key:string,x:number,min:number,max:number){
  if(!Number.isInteger(x)||x<min||x>max)throw Error(key+' must be an integer from '+min+' to '+max)
  return x
}
function checkMesh(m:Mesh,id:string){
  if(!m||m.id!==id||!m.vertices.length||m.vertices.length%vertexFloats||!m.vertices.every(Number.isFinite)||
    !m.lods.length||m.lods.some(l=>!l.indices.length||l.indices.length%3||
      !l.indices.every(i=>Number.isInteger(i)&&i>=0&&i<m.vertices.length/vertexFloats)))
    throw Error('Invalid or missing mesh '+id)
  if(m.skin||m.vegetation?.bend)throw Error('Export rigid geometry for '+id+' or mark it movable')
}

/** A selection limits receivers only. All fixed contributors remain in the BVH. */
export function bake(scene:Snapshot):BakedLighting{
  const {meshes={},instances,probes,options={}}=scene
  const {direct=false,bounceSamples=8,lightSamples=4,texelsPerMeter=8,maxAtlasSize=2048,receivers}=options
  if(options.sourceRevision!==undefined&&!options.sourceRevision.trim())throw Error('Empty bake source revision')
  const lights=validateLights(scene.lights)
  const {occlusion}=options
  if(occlusion!==undefined&&(!occlusion||typeof occlusion!=='object'||Array.isArray(occlusion)))
    throw Error('Expected occlusion settings')
  const {radius=1,samples=64}=occlusion??{}
  if(!positive(radius))throw Error('Expected positive finite occlusion radius')
  integer('occlusion.samples',samples,1,4096)
  if(typeof direct!=='boolean'||(lights.length?!direct&&!bounceSamples:!occlusion))
    throw Error('No light contribution to bake')
  if(!lights.length&&direct)throw Error('Direct lighting requires lights')
  integer('bounceSamples',bounceSamples,0,4096)
  integer('lightSamples',lightSamples,1,1024)
  const pack=atlas(integer('maxAtlasSize',maxAtlasSize,8,4096))
  if(direct&&receivers)throw Error('Receiver selection requires indirect-only lighting. Direct bakes replace lights scene-wide.')
  const selected=receivers&&new Set(receivers)
  if(selected&&(!selected.size||selected.size!==receivers!.length))throw Error('Empty or duplicate receiver selection')
  if(probes&&(!vector(probes.origin)||!vector(probes.counts)||!vector(probes.step)||
    !probes.step.every(positive)||!probes.counts.every(n=>Number.isInteger(n)&&n>=2&&n<=maxAtlasSize)))
    throw Error('Expected finite probe origin, positive spacing and at least two samples per axis')
  const ids=new Set<string>(),contributors:Draw[]=[]
  const assets:BakedLighting['meshes']=Object.create(null)
  const bindings:BakedLighting['instances']=[]
  const pending:{draw:Placement,charts:Chart[],density:number}[]=[]
  for(const d of instances){
    if(!d.id?.trim()||ids.has(d.id))throw Error('Missing or duplicate instance ID '+d.id)
    ids.add(d.id)
    const fixed=(d.mobility??'static')==='static'
    const contribute=d.contributeBaked??(fixed&&d.castShadow!==false)
    const receive=d.receiveBaked??(fixed?'lightmap':probes?'probe':'none')
    const density=d.texelsPerMeter??texelsPerMeter
    if(!vector(d.p)||!vector(d.s)||!d.s.every(positive)||!positive(density)||!Number.isFinite(d.yaw??0)||
      d.rotation&&(d.rotation.length!==4||!d.rotation.every(Number.isFinite)||Math.abs(Math.hypot(...d.rotation)-1)>.001)||
      !/^#[0-9a-f]{6}$/i.test(d.color)||!Number.isFinite(d.metallic??0)||
      !fixed&&d.mobility!=='movable'||typeof contribute!=='boolean'||!['lightmap','probe','none'].includes(receive))
      throw Error('Invalid placement '+d.id)
    if(!fixed&&(contribute||receive==='lightmap'))throw Error('Movable placement cannot be baked into geometry '+d.id)
    if(direct&&!fixed&&!probes&&!d.receiveBaked)throw Error('Direct bakes require probes or an explicit opt-out for '+d.id)
    if(receive==='probe'&&!probes)throw Error('Missing probe grid for '+d.id)
    if(selected?.has(d.id)&&receive!=='lightmap')throw Error('Selected receiver needs a lightmap '+d.id)
    const mode=selected&&!selected.has(d.id)&&receive==='lightmap'?'none':receive
    if(contribute||mode==='lightmap'){
      if(d.hiddenSlots?.length||d.surface?.alphaCutoff||d.slotSurfaces)
        throw Error('Resolve cutouts and hidden or overridden slots before baking '+d.id)
      if(d.mesh){
        const m=meshes[d.mesh]
        if(!assets[d.mesh]){
          checkMesh(m,d.mesh)
          assets[d.mesh]={hash:meshHash(m),uv2:[]}
        }
        if(d.lod&&(!m.lods[d.lod]||mode==='lightmap'))throw Error('Invalid contributor LOD for '+d.id)
        if(mode==='lightmap'&&!assets[d.mesh].uv2.length){
          const uv=scene.uv2?.[d.mesh]
          if(!uv||uv.length!==m.vertices.length/vertexFloats*2)throw Error('Missing UV2 for '+d.mesh)
          assets[d.mesh].uv2=Array.from(uv)
        }
      }
    }
    if(contribute)contributors.push(d)
    const charts:Chart[]=[]
    bindings.push({id:d.id,mesh:d.mesh,hash:fixed&&(contribute||mode==='lightmap')?drawHash(d):'',receive:mode,charts})
    if(mode==='lightmap')pending.push({draw:d,charts,density})
  }
  for(const id of selected??[])if(!ids.has(id))throw Error('Unknown receiver '+id)
  if(!pending.length&&!probes)throw Error('No lightmap or probe receivers')
  const {surface,irradiance}=createSolver(contributors,meshes,lights,{
    direct,bounceSamples,lightSamples,occlusion:occlusion&&{radius,samples}
  })
  for(const {draw,charts,density} of pending){
    const size=(length:number)=>Math.ceil(length*density)+1
    if(draw.mesh){
      const n=size(Math.max(...draw.s))
      if(n+4>maxAtlasSize)throw Error('Mesh exceeds atlas budget '+draw.id)
      charts.push(pack.add(n,n,meshPainter(draw,meshes[draw.mesh],assets[draw.mesh].uv2,n,surface)))
      continue
    }
    const box=triangles(draw)
    for(let face=0;face<6;face++){
      const axis=face>>1,w=size(draw.s[(axis+1)%3]),h=size(draw.s[(axis+2)%3])
      const {p:[a,b],n:[normal]}=box[2*face],c=box[2*face+1].p[2]
      charts.push(pack.add(w,h,put=>{
        for(let y=0;y<h;y++)for(let x=0;x<w;x++){
          const u=x/(w-1),v=y/(h-1)
          const p=a.map((f,i)=>f+u*(b[i]-f)+v*(c[i]-f)) as V
          put(x,y,surface(p,normal))
        }
      }))
    }
  }
  const grid=probes&&{...probes,charts:[] as Chart[]}
  if(grid){
    const {origin,step,counts:[nx,ny,nz]}=grid
    for(let face=0;face<6;face++){
      const n:V=[0,0,0]
      n[face>>1]=face%2?1:-1
      grid.charts.push(pack.add(nx,ny*nz,put=>{
        for(let z=0;z<nz;z++)for(let y=0;y<ny;y++)for(let x=0;x<nx;x++){
          const p:V=[origin[0]+step[0]*x,origin[1]+step[1]*y,origin[2]+step[2]*z]
          put(x,y+z*ny,lights.length?{color:irradiance(p,n),visibility:1}:surface(p,n))
        }
      }))
    }
  }
  const {width,height,pixels}=pack.render(!lights.length)
  const manifest={sourceRevision:options.sourceRevision,direct,instances:bindings,meshes:assets,probes:grid,
    lights:Object.fromEntries(lights.map(l=>[l.id,lightHash(l)])),width,height}
  if(pixels instanceof Uint8Array)return {version:2,occlusion:'r8',...manifest,pixels}
  if(occlusion)return {version:2,occlusion:'alpha',...manifest,pixels}
  return {version:1,...manifest,pixels}
}
