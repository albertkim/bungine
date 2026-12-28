import type {Draw,V} from './api'

// Intensity is the on-axis irradiance at one metre for a point source.
// A rectangle distributes that power over its area. Angles are half-angles.
export type LocalLight={
  id:string
  kind:'point'|'spot'|'rect'
  p:V
  color:string
  intensity:number
  /** Fixed intensity for reflection captures. Defaults to the live intensity. */
  reflectionIntensity?:number
  /** Movable by default. Stationary lights can vary their output at a fixed position. */
  mobility?:'static'|'stationary'|'movable'
  range:number
  direction?:V
  axis?:V
  inner?:number
  outer?:number
  width?:number
  height?:number
  shadow?:boolean
  scattering?:number // Fraction of spotlight scattering visible in the air. Omit for direct light only.
  lens?:V // Width, height and surface depth behind a spotlight in metres.
}

/** Submitted for one frame only. Shadows are opt-in, and IDs are unnecessary. */
export type TransientLight=Omit<LocalLight,'id'|'mobility'|'reflectionIntensity'> & {id?:string}
export type LightOptions={transientLights?:readonly TransientLight[]}

const maxLights=256,bins=256,stride=24

function number(value:unknown,lo:number,hi:number,key:string){
  if(typeof value!=='number'||!Number.isFinite(value)||value<lo||value>hi)throw Error('Invalid light '+key)
  return value
}
function vector(value:unknown,key:string):V{
  if(!Array.isArray(value)||value.length!==3)throw Error('Invalid light '+key)
  return [0,1,2].map(i=>number(value[i],-10000,10000,key)) as V
}
function unit(v:V):V{
  const d=Math.hypot(...v)
  if(d<.00001)throw Error('Invalid light direction')
  return [v[0]/d,v[1]/d,v[2]/d]
}
export function lightAxis(dir:V):V{
  return unit(Math.abs(dir[1])>.999?[1,-dir[0]/dir[1],0]:[-dir[2],0,dir[0]])
}
export function validateLights(input:unknown):LocalLight[]{
  if(input===undefined)return []
  if(!Array.isArray(input)||input.length>maxLights)throw Error('Expected up to 256 local lights')
  const ids=new Set<string>()
  return input.map(a=>{
    if(!a||typeof a.id!=='string'||!a.id.trim()||a.id.trim()!==a.id||a.id.length>100||
       /[<>\x00-\x1f]/.test(a.id)||ids.has(a.id))throw Error('Invalid or duplicate light ID')
    ids.add(a.id)
    if(!['point','spot','rect'].includes(a.kind))throw Error('Invalid light kind')
    if(typeof a.color!=='string'||!/^#[\da-f]{6}$/i.test(a.color))throw Error('Invalid light color')
    if(a.shadow!==undefined&&typeof a.shadow!=='boolean')throw Error('Invalid light shadow flag')
    const light:LocalLight={
      id:a.id,kind:a.kind,p:vector(a.p,'position'),color:a.color,shadow:a.shadow!==false,
      intensity:number(a.intensity,0,1000,'intensity'),range:number(a.range,.05,512,'range')
    }
    if(a.mobility!==undefined){
      if(!['static','stationary','movable'].includes(a.mobility))throw Error('Invalid light mobility')
      light.mobility=a.mobility
    }
    if(a.reflectionIntensity!==undefined)light.reflectionIntensity=number(a.reflectionIntensity,0,1000,'reflection intensity')
    if(a.kind!=='point')light.direction=unit(vector(a.direction===undefined?[0,-1,0]:a.direction,'direction'))
    if(a.kind==='spot'){
      if(a.scattering!==undefined)light.scattering=number(a.scattering,0,1,'spotlight scattering')
      if(a.lens!==undefined){
        light.lens=vector(a.lens,'lens')
        if(light.lens.some(n=>n<=0))throw Error('Expected positive lens dimensions')
      }
      light.outer=number(a.outer===undefined?35:a.outer,1,89,'outer angle')
      light.inner=number(a.inner===undefined?light.outer*.7:a.inner,0,light.outer-.1,'inner angle')
    }
    if(a.kind==='rect'){
      if(a.axis!==undefined){
        light.axis=unit(vector(a.axis,'axis'))
        if(Math.abs(light.axis.reduce((dot,v,i)=>dot+v*light.direction![i],0))>.00001)
          throw Error('Rectangle axis must be perpendicular to its direction')
      }
      light.width=number(a.width===undefined?1:a.width,.01,64,'width')
      light.height=number(a.height===undefined?1:a.height,.01,64,'height')
    }
    return light
  })
}
function linear(n:number){
  const x=n/255
  return x<=.04045?x/12.92:((x+.055)/1.055)**2.4
}

export function clusterLights(input:readonly LocalLight[]){
  return packLights(validateLights(input).filter(l=>l.intensity>0||(l.reflectionIntensity??0)>0))
}

function packLights(lights:LocalLight[],fixed?:Float32Array){
  const origin:V=[Infinity,Infinity,Infinity],hi:V=[-Infinity,-Infinity,-Infinity]
  const words=Math.ceil(lights.length/32)
  const masks=new Uint32Array(3*bins*words)
  const records=new Float32Array(lights.length*stride)
  for(const l of lights)for(let k=0;k<3;k++){
    origin[k]=Math.min(origin[k],l.p[k]-l.range)
    hi[k]=Math.max(hi[k],l.p[k]+l.range)
  }
  if(!lights.length)origin.fill(0)
  const scale=hi.map((v,k)=>words?bins/(v-origin[k]):0) as V
  const sources:LocalLight[]=[]
  lights.forEach((l,i)=>{
    if(fixed&&i*stride<fixed.length){
      if(l.shadow)sources.push(l)
    }else writeEmitter(l,i)
    for(let k=0;k<3;k++){
      const first=Math.max(0,Math.floor((l.p[k]-l.range-origin[k])*scale[k])-1)
      const last=Math.min(bins-1,Math.floor((l.p[k]+l.range-origin[k])*scale[k])+1)
      for(let j=first;j<=last;j++)masks[(k*bins+j)*words+(i>>5)]|=1<<(i&31)
    }
  })
  function writeEmitter(l:LocalLight,i:number){
    const rgb=parseInt(l.color.slice(1),16)
    const r=linear(rgb>>16),g=linear((rgb>>8)&255),b=linear(rgb&255)
    const reflection=l.reflectionIntensity??l.intensity
    const dir:V=l.direction??[0,-1,0]
    const axis=l.axis??lightAxis(dir)
    const cone=l.kind==='spot',area=l.kind==='rect'
    records.set([
      ...l.p,1/(l.range*l.range),
      r*l.intensity,g*l.intensity,b*l.intensity,l.shadow?1:0,
      ...dir,cone?Math.cos(l.outer!*Math.PI/180):-2,
      ...(cone?l.lens??[0,0,0]:axis),cone?Math.cos(l.inner!*Math.PI/180):-1,
      area?l.width!*.5:0,area?l.height!*.5:0,l.shadow?sources.push(l)-1:0,cone?(l.scattering??1):0,
      r*reflection,g*reflection,b*reflection,0
    ],stride*i)
  }
  if(fixed)records.set(fixed)
  return {records,masks,origin,scale,words,sources,lights,faceMasks:sources.map(shadowFaces)}
}

// A face fits inside the cone through its corners. Include the maximum
// receiver bias at localNear so a biased lookup cannot cross into a skipped tile.
const faceAngle=Math.acos(1/Math.sqrt(3))+Math.asin(.004/.025)
function shadowFaces(light:LocalLight){
  if(light.kind!=='spot')return 63
  const limit=Math.cos(faceAngle+light.outer!*Math.PI/180)-1e-5
  let mask=0
  for(let axis=0;axis<3;axis++){
    const d=light.direction![axis]
    if(d>=limit)mask|=1<<axis
    if(-d>=limit)mask|=1<<(axis+3)
  }
  return mask
}

export function faceSize(count:number){
  return count?Math.min(512,Math.floor(Math.sqrt(2097152/count))):1
}
export function snapshotCaster(d:Draw):Draw{
  const slots=d.slotSurfaces
  return {...d,p:[...d.p],s:[...d.s],rotation:d.rotation&&[...d.rotation],hiddenSlots:d.hiddenSlots?.slice(),
    surface:d.surface&&{...d.surface},
    slotSurfaces:slots&&Object.fromEntries(Object.entries(slots).map(([id,s])=>[id,s&&{...s}]))}
}
function sameMask(a:Draw['surface'],b:Draw['surface']){
  return a===b||a?.material===b?.material&&a?.alphaCutoff===b?.alphaCutoff
}
function sameSlots(a:Draw['slotSurfaces'],b:Draw['slotSurfaces']){
  if(a===b)return true
  if(!a||!b)return false
  for(const slot in a)if(!sameMask(a[slot],b[slot]))return false
  for(const slot in b)if(!(slot in a))return false
  return true
}
export function sameCaster(a:Draw,b:Draw,checkRevision=true){
  const left=a.hiddenSlots,right=b.hiddenSlots
  return (!checkRevision||a.revision===b.revision)&&a.mesh===b.mesh&&a.yaw===b.yaw&&
    (left===right||left&&right&&left.length===right.length&&left.every((v,k)=>v===right[k]))&&
    sameMask(a.surface,b.surface)&&sameSlots(a.slotSurfaces,b.slotSurfaces)&&
    a.p.every((v,k)=>v===b.p[k]&&a.s[k]===b.s[k])&&
    (!a.rotation?!b.rotation:a.rotation.every((v,k)=>v===b.rotation?.[k]))
}
export function changedShadows(lights:readonly LocalLight[],before:readonly Draw[],after:readonly Draw[]){
  const dirty=new Set<number>()
  function touch(b:Draw){
    const radius=Math.hypot(...b.s)*.5
    lights.forEach((l,i)=>{
      if(Math.hypot(l.p[0]-b.p[0],l.p[1]-b.p[1],l.p[2]-b.p[2])<=l.range+radius)dirty.add(i)
    })
  }
  if(!lights.length)return dirty
  let i=0
  for(;i<before.length&&i<after.length&&before[i].id===after[i].id;i++){
    if((before[i].lod??0)===(after[i].lod??0)&&sameCaster(before[i],after[i]))continue
    touch(before[i])
    touch(after[i])
  }
  if(i===before.length&&i===after.length)return dirty
  const previous=new Map<string,Draw>()
  for(let j=i;j<before.length;j++){
    // Programmable hosts can share selection IDs across prefab parts.
    // Invalidate any displaced part before it drops out of the diff.
    const d=before[j],part=previous.get(d.id)
    if(part)touch(part)
    previous.set(d.id,d)
  }
  for(;i<after.length;i++){
    const b=after[i]
    const a=previous.get(b.id)
    previous.delete(b.id)
    if(a&&(a.lod??0)===(b.lod??0)&&sameCaster(a,b))continue
    if(a)touch(a)
    touch(b)
  }
  for(const a of previous.values())touch(a)
  return dirty
}
const none:LocalLight[]=[]
type Emitter=Omit<LocalLight,'id'> & {id?:string}
function sameLight(a:Emitter,b:Emitter,reflection=false){
  if(reflection){
    if((a.reflectionIntensity??a.intensity)!==(b.reflectionIntensity??b.intensity))return false
  }else if(a.intensity!==b.intensity||a.reflectionIntensity!==b.reflectionIntensity||a.mobility!==b.mobility)return false
  return a.id===b.id&&a.kind===b.kind&&a.color===b.color&&a.range===b.range&&
    a.p[0]===b.p[0]&&a.p[1]===b.p[1]&&a.p[2]===b.p[2]&&a.shadow===b.shadow&&
    a.scattering===b.scattering&&a.inner===b.inner&&a.outer===b.outer&&a.width===b.width&&a.height===b.height&&
    a.axis?.[0]===b.axis?.[0]&&a.axis?.[1]===b.axis?.[1]&&a.axis?.[2]===b.axis?.[2]&&
    a.lens?.[0]===b.lens?.[0]&&a.lens?.[1]===b.lens?.[1]&&a.lens?.[2]===b.lens?.[2]&&
    a.direction?.[0]===b.direction?.[0]&&a.direction?.[1]===b.direction?.[1]&&a.direction?.[2]===b.direction?.[2]
}
function checkMobility(lights:readonly LocalLight[],previous:readonly LocalLight[]){
  const byId=new Map(previous.map(l=>[l.id,l]))
  for(const l of lights){
    const old=byId.get(l.id)
    if(!old||old.mobility!==l.mobility)continue
    if(l.mobility==='static'&&!sameLight(l,old))throw Error('Static light changed: '+l.id)
    if(l.mobility==='stationary'&&l.p.some((v,k)=>v!==old.p[k]))throw Error('Stationary light moved: '+l.id)
  }
}
async function loadAreaTables(){
  const {RectAreaLightTexturesLib}=await import('three/addons/lights/RectAreaLightTexturesLib.js')
  const {LTC_HALF_1,LTC_HALF_2}=RectAreaLightTexturesLib.init()
  return [LTC_HALF_1,LTC_HALF_2].map(t=>new Uint16Array(t.image.data as Uint16Array))
}
let tables:ReturnType<typeof loadAreaTables>|undefined

export async function createLights(device:GPUDevice,ltc:boolean,liveLights?:(lights:readonly LocalLight[])=>LocalLight[]){
  const size=ltc?64:1
  const lookup=device.createTexture({label:'Rectangular light fit',size:[size,size,2],
    format:'rgba16float',usage:GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.COPY_DST})
  if(ltc){
    const data=await (tables??=loadAreaTables())
    data.forEach((layer,z)=>device.queue.writeTexture({texture:lookup,origin:[0,0,z]},layer,{bytesPerRow:size*8},[size,size]))
  }
  const make=(label:string,sizeBytes:number,usage=GPUBufferUsage.STORAGE)=>device.createBuffer({
    label,size:sizeBytes,usage:usage|GPUBufferUsage.COPY_DST
  })
  const config=make('Local clusters',32,GPUBufferUsage.UNIFORM)
  const records=make('Local emitters',maxLights*stride*4)
  const masks=make('Local masks',3*bins*(maxLights/32)*4)
  const buffers=[config,records,masks]
  const bufferBytes=32+maxLights*stride*4+3*bins*(maxLights/32)*4+size*size*2*8
  const entries:GPUBindGroupEntry[]=buffers.map((buffer,i)=>({binding:21+i,resource:{buffer}}))
  let prevLights:readonly LocalLight[]|undefined,prevGeometry:object|undefined
  let dynamic:readonly Draw[]=[]
  let clusters=clusterLights([])
  let atlas:GPUTexture|undefined
  let atlasBytes=0
  let layers:GPUTextureView[]=[]
  let prevTransient:readonly TransientLight[]|undefined=none
  let persistent=clusters
  function update(lights:readonly LocalLight[]=none,geometry:object,moving:readonly Draw[],options?:LightOptions){
    const flashes=options?.transientLights??none
    const persistentChanged=!prevLights||prevLights.length!==lights.length||lights.some((l,i)=>!sameLight(l,prevLights![i]))
    const probeChanged=persistentChanged&&(!prevLights||prevLights.length!==lights.length||lights.some((l,i)=>!sameLight(l,prevLights![i],true)))
    const edited=persistentChanged||!prevTransient||flashes.length!==prevTransient.length||flashes.some((l,i)=>!sameLight(l,prevTransient![i]))
    const old=clusters.sources,oldMasks=clusters.faceMasks
    if(edited){
      // Only persistent lights participate in baked-light validation and captures.
      const fixed=persistentChanged?clusterLights(liveLights?liveLights(lights):lights):persistent
      if(persistentChanged&&prevLights&&geometry===prevGeometry)checkMobility(lights,prevLights)
      const count=fixed.lights.length
      const active:LocalLight[]=[]
      for(const l of flashes){
        if(count+active.length>=maxLights)break
        if(l.intensity===0)continue
        active.push({...l,id:'transient/'+active.length,shadow:l.shadow??false,mobility:'movable'})
      }
      // The spatial grid depends on all bounds, but the persistent record prefix never moves.
      const transient=validateLights(active)
      // Angle brackets are forbidden in persistent IDs, so shadow caches cannot collide.
      for(const l of transient)l.id='<'+l.id+'>'
      const next=transient.length?packLights(fixed.lights.concat(transient),fixed.records):fixed
      const {origin,words,scale}=next
      device.queue.writeBuffer(config,0,new Float32Array([...origin,words,...scale,count]))
      if(words){
        const start=persistentChanged?0:fixed.records.length
        if(next.records.length>start)device.queue.writeBuffer(records,start*4,next.records,start)
        device.queue.writeBuffer(masks,0,next.masks)
      }
      if(persistentChanged)prevLights=structuredClone(lights)
      // An overflow list is never cached in full. Re-evaluate its priority order next frame.
      prevTransient=flashes.length>maxLights?undefined:flashes.length?structuredClone(flashes):none
      persistent=fixed
      clusters=next
    }
    const sources=clusters.sources,fSize=faceSize(sources.length)
    // Keep spare transient layers while the face resolution stays the same.
    const resized=!atlas||atlas.width!==fSize*3||layers.length<sources.length
    if(resized){
      atlas?.destroy()
      const layerCount=Math.max(1,sources.length)
      atlas=device.createTexture({label:'Local depth atlas',format:'depth32float',
        size:[fSize*3,fSize*2,layerCount],usage:GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.TEXTURE_BINDING|
          GPUTextureUsage.COPY_SRC|GPUTextureUsage.COPY_DST})
      atlasBytes=fSize*3*fSize*2*layerCount*4
      entries[3]={binding:24,resource:atlas.createView({dimension:'2d-array'})}
      layers=sources.map((_,i)=>atlas!.createView({dimension:'2d',baseArrayLayer:i,arrayLayerCount:1}))
    }
    const dirty=changedShadows(sources,dynamic,moving)
    if(sources.length&&(dirty.size||resized||dynamic.length!==moving.length)){
      dynamic=moving.map(snapshotCaster)
    }else if(!sources.length&&dynamic.length)dynamic=[]
    const baseDirty=new Set<number>()
    sources.forEach((l,i)=>{
      const previous=old[i]
      if(resized||prevGeometry!==geometry||!previous||l.id!==previous.id||oldMasks[i]!==clusters.faceMasks[i]||
        l.mobility!==previous.mobility||l.range!==previous.range||l.p.some((v,k)=>v!==previous.p[k])){
        baseDirty.add(i)
        dirty.add(i)
      }
    })
    prevGeometry=geometry
    return {dirty,baseDirty,sources,faceMasks:clusters.faceMasks,size:fSize,layers,texture:atlas!,resized,probeChanged,emitters:clusters.lights}
  }
  return {
    entries,
    volume:{emitters:entries[1].resource,get depth(){return entries[3].resource}},
    areaTable:{binding:46,resource:lookup.createView({dimension:'2d-array'})},
    get bufferBytes(){return bufferBytes},
    get shadowBytes(){return atlasBytes},
    invalidateShadows(){prevGeometry=undefined},
    update,
    dispose(){lookup.destroy();atlas?.destroy();for(const b of buffers)b.destroy()}
  }
}
