import {createSkinGpu} from './skinGpu'
import {vertexFloats,type Draw} from './api'
import {meshDeformation,type Mesh,type MeshLibrary} from './mesh'

type Extents={x:number,y:number,z:number,rx:number,ry:number,rz:number}
type PassOptions={
  foliage?:boolean
  inside?:(bounds:Extents)=>boolean
  cacheable?:boolean
  /** Vegetation sway amplitude at or below this threshold (metres) is treated as static for coarse shadow cascades. */
  staticBendMax?:number
  depthOnly?:boolean
  standard?:{pipeline:GPURenderPipeline,group:GPUBindGroup}
}
type Batch<D extends Draw=Draw>={standard?:boolean,bounds?:Extents,items:D[],mesh?:Mesh,lod:number,firstIndex:number,indexCount:number,slot?:string,foliage?:boolean,shadowMotion?:number}
export type Plan<D extends Draw=Draw>={batches:Batch<D>[],instances:number,triangles:number,hasFoliage?:boolean,hasRevisedMeshes?:boolean}

// Partition expensive repeated geometry before uploading static instances.
export function boundCasters(plan:Plan){
  plan.batches=plan.batches.flatMap(b=>{
    if(!b.mesh||b.mesh.revision!==undefined||b.items.length<2||b.items.length*b.indexCount<300000)return [b]
    const cells=new Map<string,Draw[]>()
    for(const d of b.items){
      const key=Math.floor(d.p[0]/64)+','+Math.floor(d.p[2]/64)
      let cell=cells.get(key)
      if(!cell)cells.set(key,cell=[])
      cell.push(d)
    }
    return Array.from(cells.values(),items=>({...b,items}))
  })
  for(const b of plan.batches){
    if(!b.mesh||b.mesh.revision!==undefined)continue
    boundBatch(b)
  }
}

function boundBatch(b:Batch){
  const pad=2*(b.mesh?.vegetation?.bend??0)+.01
  let x=Infinity,y=Infinity,z=Infinity,X=-Infinity,Y=-Infinity,Z=-Infinity
  for(const {p,s,rotation,yaw} of b.items){
    const r=rotation||yaw||b.mesh?.revision!==undefined?Math.hypot(...s)*.5:0
    const dx=(r||s[0]*.5)+pad,dy=(r||s[1]*.5)+pad,dz=(r||s[2]*.5)+pad
    x=Math.min(x,p[0]-dx);X=Math.max(X,p[0]+dx)
    y=Math.min(y,p[1]-dy);Y=Math.max(Y,p[1]+dy)
    z=Math.min(z,p[2]-dz);Z=Math.max(Z,p[2]+dz)
  }
  b.bounds={x:(x+X)/2,y:(y+Y)/2,z:(z+Z)/2,rx:(X-x)/2,ry:(Y-y)/2,rz:(Z-z)/2}
}

export function localCasters<D extends Draw>(plan:Plan<D>){
  const batches:Batch<D>[]=[]
  for(const b of plan.batches){
    const step=b.mesh?128:256
    if(b.items.length<=step&&b.bounds){batches.push(b);continue}
    for(let i=0;i<b.items.length;i+=step){
      const part={...b,items:b.items.length<=step?b.items:b.items.slice(i,i+step)}
      boundBatch(part)
      batches.push(part)
    }
  }
  return {...plan,batches}
}

export function sunVolume(frame:Float32Array){
  return ({x,y,z,rx,ry,rz}:Extents)=>{
    for(let i=0;i<3;i++){
      const j=i===2?24:28+4*i,a=frame[j],b=frame[j+1],c=frame[j+2]
      const half=i===0?frame[23]:frame[71+i]
      if(Math.abs(x*a+y*b+z*c-frame[20+i])>half+Math.abs(a)*rx+Math.abs(b)*ry+Math.abs(c)*rz)return false
    }
    return true
  }
}

export function localVolume([a,b,c]:number[],range:number,face?:number){
  if(face===undefined)return ({x,y,z,rx,ry,rz}:Extents)=>
    Math.abs(x-a)<=range+rx&&Math.abs(y-b)<=range+ry&&Math.abs(z-c)<=range+rz
  const axis=face%3,sign=face<3?1:-1
  return ({x,y,z,rx,ry,rz}:Extents)=>{
    const dx=x-a,dy=y-b,dz=z-c
    const far=axis===0?sign*dx+rx:axis===1?sign*dy+ry:sign*dz+rz
    const limit=Math.min(far,range)
    return limit>=0&&Math.abs(dx)<=limit+rx&&Math.abs(dy)<=limit+ry&&Math.abs(dz)<=limit+rz
  }
}

export function classifyCasters<D extends Draw>(plan:Plan<D>,transmits:(draw:D,slot?:string)=>boolean){
  const count=plan.batches.length
  for(let i=0;i<count;i++){
    const batch=plan.batches[i]
    if(!batch.mesh)continue
    const leaves=batch.items.filter(d=>transmits(d,batch.slot))
    if(!leaves.length)continue
    plan.hasFoliage=true
    if(leaves.length===batch.items.length)batch.foliage=true
    else{
      plan.batches.push({...batch,items:leaves,foliage:true})
      batch.items=batch.items.filter(d=>!transmits(d,batch.slot))
    }
  }
}

// Check if a plan has any uncached (moving/swaying) batches matching the pass criteria.
export function hasDynamicBatches(plan:Plan,options:{foliage?:boolean,inside?:(bounds:Extents)=>boolean,staticBendMax?:number,trackRevisions?:boolean}={}){
  const bendMax=options.staticBendMax??0
  for(const b of plan.batches){
    if((b.shadowMotion??0)<=bendMax)continue
    // The moving draw diff already sees a mirrored pose revision. A shader
    // wind displacement or an unmirrored mesh update still requires a pass.
    if(options.trackRevisions&&b.shadowMotion===Infinity&&b.mesh?.revision!==undefined&&!b.mesh.vegetation?.bend&&
      b.items.every(d=>d.revision===b.mesh!.revision))continue
    if(options.foliage!==undefined&&!!b.foliage!==options.foliage)continue
    if(b.bounds&&options.inside&&!options.inside(b.bounds))continue
    return true
  }
  return false
}

export function batch<D extends Draw>(draws:D[],library:MeshLibrary,shadow=false,fullDetail=false,maskedSurface?:(s:NonNullable<Draw['surface']>)=>boolean):Plan<D>{
  const batches:Batch<D>[]=[],boxes:D[]=[]
  const groups=new Map<Mesh,Map<number,D[]>>()
  for(const d of draws){
    if(!d.mesh){boxes.push(d);continue}
    const mesh=library[d.mesh]
    if(!Object.hasOwn(library,d.mesh))throw Error('Unknown mesh '+d.mesh)
    let levels=groups.get(mesh)
    if(!levels){levels=new Map();groups.set(mesh,levels)}
    const shadowLod=shadow&&Math.max(...d.s)<.48?mesh.lods.length-1:mesh.skin?Math.max(1,d.lod??0):1
    const lod=fullDetail?0:Math.min(shadow?shadowLod:d.lod??0,mesh.lods.length-1)
    let items=levels.get(lod)
    if(!items){items=[];levels.set(lod,items)}
    items.push(d)
  }
  if(boxes.length)batches.push({items:boxes,lod:0,firstIndex:0,indexCount:36})
  for(const [mesh,levels] of groups)for(const [lod,items] of levels){
    const level=mesh.lods[lod]
    const split=shadow&&items.some(d=>d.slotSurfaces&&Object.values(d.slotSurfaces).some(s=>s&&(maskedSurface?maskedSurface(s):s.alphaCutoff)))
    const masked=items.some(d=>d.hiddenSlots?.length)
    if(shadow&&!split&&!masked)batches.push({items,mesh,lod,firstIndex:0,indexCount:level.indices.length})
    else for(const r of level.ranges){
      const visible=masked?items.filter(d=>!d.hiddenSlots?.includes(r.slot)):items
      if(visible.length)batches.push({items:visible,mesh,lod,...r})
    }
  }
  let instances=0,triangles=0,hasRevisedMeshes=false
  for(const b of batches){
    instances+=b.items.length
    triangles+=b.items.length*b.indexCount/3
    if(shadow&&b.mesh){
      // Only coarse sun cascades tolerate sub-texel wind motion.
      if(b.mesh.revision!==undefined)hasRevisedMeshes=true
      const deformation=meshDeformation(b.mesh)
      b.shadowMotion=deformation==='rigid'?0:deformation==='wind'?b.mesh.vegetation!.bend:Infinity
    }
  }
  return {batches,instances,triangles,hasRevisedMeshes}
}

export const meshLayout:GPUVertexBufferLayout={
  arrayStride:vertexFloats*Float32Array.BYTES_PER_ELEMENT,
  attributes:[
    {shaderLocation:0,offset:0,format:'float32x3'},
    {shaderLocation:1,offset:12,format:'float32x3'},
    {shaderLocation:2,offset:24,format:'float32x2'},
    {shaderLocation:3,offset:32,format:'float32x4'}
  ]
}

export function geometryCache(device:GPUDevice,budgetBytes=256*1048576){
  const skins=createSkinGpu(device)
  type Index={data:Uint32Array,buffer:GPUBuffer,format:GPUIndexFormat,bytes:number,refs:number}
  const topology=new Map<Uint32Array,Index>()
  let vertexBytes=0,indexBytes=0,frameTick=0

  function upload(data:Float32Array|Uint32Array|Uint16Array,usage:number){
    const size=Math.ceil(data.byteLength/4)*4
    const buffer=device.createBuffer({size,usage,mappedAtCreation:true})
    new Uint8Array(buffer.getMappedRange()).set(new Uint8Array(data.buffer,data.byteOffset,data.byteLength))
    buffer.unmap()
    return {buffer,size}
  }
  function acquire(data:Uint32Array){
    let entry=topology.get(data)
    if(!entry){
      const compact=data.every(index=>index<=0xffff)
      const stream=compact?new Uint16Array(data):data
      const uploaded=upload(stream,GPUBufferUsage.INDEX)
      entry={data,buffer:uploaded.buffer,format:compact?'uint16':'uint32',bytes:uploaded.size,refs:0}
      topology.set(data,entry)
      indexBytes+=uploaded.size
    }
    entry.refs++
    return entry
  }
  type Entry={vertices:GPUBuffer,vertexBytes:number,indices:Index[],revision?:number,lastUsed:number}
  const resident=new Map<Mesh,Entry>()
  function release(set:Entry){
    skins.release(set.vertices)
    set.vertices.destroy()
    vertexBytes-=set.vertexBytes
    for(const index of set.indices)if(!--index.refs){
      index.buffer.destroy()
      indexBytes-=index.bytes
      topology.delete(index.data)
    }
  }
  // Rebuild only affected streams when an alternate UV layout is installed or removed.
  let layouts:ReadonlyMap<string,(mesh:Mesh)=>Mesh>=new Map()
  function setVertexLayouts(next:typeof layouts){
    for(const [mesh,set] of resident)if(layouts.get(mesh.id)!==next.get(mesh.id)){
      release(set)
      resident.delete(mesh)
    }
    layouts=new Map(next)
  }
  function allocate(mesh:Mesh):Entry{
    const layout=layouts.get(mesh.id)
    if(layout&&(mesh.skin||mesh.revision!==undefined))throw Error('Vertex layouts require static geometry: '+mesh.id)
    const source=layout?layout(mesh):mesh
    let vertices:GPUBuffer,vBytes:number
    if(source.skin){
      vBytes=(source.skin.source.starts.length-1)*vertexFloats*4
      vertices=device.createBuffer({label:source.id,size:vBytes,usage:GPUBufferUsage.STORAGE|GPUBufferUsage.VERTEX})
    }else{
      const uploaded=upload(source.vertices,GPUBufferUsage.VERTEX|(source.revision===undefined?0:GPUBufferUsage.COPY_DST))
      vertices=uploaded.buffer;vBytes=uploaded.size
    }
    vertexBytes+=vBytes
    const set:Entry={vertices,vertexBytes:vBytes,indices:source.lods.map(l=>acquire(l.indices)),revision:source.skin?undefined:source.revision,lastUsed:frameTick}
    resident.set(mesh,set)
    return set
  }
  function deform(encoder:GPUCommandEncoder,plans:Plan[],start?:GPURenderPassTimestampWrites){
    frameTick++
    for(const plan of plans)for(const {mesh} of plan.batches){
      if(!mesh?.skin)continue
      const set=resident.get(mesh)??allocate(mesh)
      set.lastUsed=frameTick
      if(set.revision===mesh.revision)continue
      skins.dispatch(encoder,mesh.skin,set.vertices,start)
      set.revision=mesh.revision
      start=undefined
    }
    return start
  }
  let submittedTriangles=0
  function submit(pass:GPURenderPassEncoder,plan:Plan,first:number,box:GPURenderPipeline,boxGroup:GPUBindGroup,indexed:GPURenderPipeline,meshGroup:GPUBindGroup,options:PassOptions={}){
    const {foliage,inside,cacheable,staticBendMax=0}=options
    let calls=0
    let active:GPURenderPipeline|undefined
    for(const b of plan.batches){
      const reusable=(b.shadowMotion??0)<=staticBendMax
      if((cacheable!==undefined&&cacheable!==reusable)||(foliage!==undefined&&!!b.foliage!==foliage)||(b.bounds&&inside&&!inside(b.bounds))){first+=b.items.length;continue}
      if(options.depthOnly&&!b.standard){first+=b.items.length;continue}
      const standard=b.standard?options.standard:undefined
      const pipeline=standard?.pipeline??(b.mesh?indexed:box)
      if(active!==pipeline){
        pass.setPipeline(pipeline);pass.setBindGroup(0,standard?.group??(b.mesh?meshGroup:boxGroup));active=pipeline
      }
      if(b.mesh){
        const set=resident.get(b.mesh)??allocate(b.mesh)
        set.lastUsed=frameTick
        if(set.revision!==b.mesh.revision){
          if(b.mesh.skin||layouts.has(b.mesh.id))throw Error('Unexpected geometry revision '+b.mesh.id)
          device.queue.writeBuffer(set.vertices,0,b.mesh.vertices)
          set.revision=b.mesh.revision
        }
        const index=set.indices[b.lod]
        pass.setVertexBuffer(0,set.vertices);pass.setIndexBuffer(index.buffer,index.format)
        pass.drawIndexed(b.indexCount,b.items.length,b.firstIndex,0,first)
      }else pass.draw(36,b.items.length,0,first)
      submittedTriangles+=b.items.length*b.indexCount/3
      first+=b.items.length;calls++
    }
    return calls
  }
  function retain(plans:Plan[]){
    const live=new Set(plans.flatMap(p=>p.batches.map(b=>b.mesh)))
    for(const [m,set] of resident)if(!live.has(m)){release(set);resident.delete(m)}
  }
  // Evict least-recently-used inactive meshes when streaming large worlds exceed budget.
  function enforceBudget(activePlans:Plan[]){
    const used=()=>vertexBytes+indexBytes+skins.bytes
    if(used()<=budgetBytes)return
    const live=new Set(activePlans.flatMap(p=>p.batches.map(b=>b.mesh)))
    const candidates=[...resident.entries()].filter(([m])=>!live.has(m)).sort((a,b)=>a[1].lastUsed-b[1].lastUsed)
    for(const [m,set] of candidates){
      if(used()<=budgetBytes)break
      release(set)
      resident.delete(m)
    }
  }
  return {
    setVertexLayouts,
    submit,
    deform,
    retain,
    enforceBudget,
    get submittedTriangles(){return submittedTriangles},
    get size(){return resident.size},
    get bytes(){return vertexBytes+indexBytes+skins.bytes},
    dispose(){for(const set of resident.values())release(set);resident.clear();skins.dispose()}
  }
}

export function shadowBatches<D extends Draw>(meshes:MeshLibrary,casts:(item:D)=>boolean,foliage:(item:D,slot?:string)=>string|undefined,maskedSurface?:(s:NonNullable<Draw['surface']>)=>boolean){
  function casters(items:D[],scenery?:D[]){
    if(!scenery?.length)return items.every(casts)?items:items.filter(casts)
    const result=items.filter(casts)
    for(const item of scenery){
      if(!casts(item))continue
      // Crossed crown cards otherwise close every gap in the canopy.
      const [x,y,z]=item.s
      result.push(foliage(item)==='crown'?{...item,s:[x*.64,y,z*.64]}:item)
    }
    return result
  }
  function plan(items:D[],fullDetail=false){
    const result=batch(items,meshes,true,fullDetail,maskedSurface)
    classifyCasters(result,(item,slot)=>!!foliage(item,slot))
    return result
  }
  // A fitted sun covers playable geometry. Distant scenery may still be
  // needed for reflections, without stretching the fitted shadow texels.
  function scene(geometry:D[],scenery:D[]|undefined,fit:boolean,reflectScenery:boolean,fullDetail=false){
    const backdrop=!fit&&scenery?.length?scenery:undefined
    const fixed=plan(casters(geometry,backdrop),fullDetail)
    const capturePlan=batch(scenery?.length&&(backdrop||reflectScenery)?geometry.concat(scenery):geometry,meshes)
    boundCasters(fixed)
    boundCasters(capturePlan)
    return {fixed,capturePlan}
  }
  return {casters,plan,scene}
}
