import waterCode from './water.wgsl?raw'
import localCode from './lights.wgsl?raw'
import temporalCode from './temporal.wgsl?raw'
import commonCode from './common.wgsl?raw'
import ssaoCode from './ssao.wgsl?raw'
import surfaceCode from './surface.wgsl?raw'
import lightCode from './irradiance.wgsl?raw'
import terrainCode from './terrain.wgsl?raw'
import {lightBasis,type fitSun} from './light'
import type {Camera,Lighting} from './api'
import {createIrradiance} from './irradiance'
import type {MeshLibrary} from './mesh'
import {createLights,type LocalLight} from './lights'
import type {RenderStats} from './api'
import {geometryCache,meshLayout,localCasters,localVolume,sunVolume,hasDynamicBatches,type Plan} from './batch'
import {createQuality} from './quality'
import {defaults,renderSize,type GraphicsSettings,type RenderLimit} from './graphics'
import {createTimer} from './timing'
import {colorAttachment,reflectionProbe} from './reflections'
import {presentationShader,historyState,postPipeline,screenOcclusion} from './post'

type WorldOptions={
  canvas:HTMLCanvasElement
  limit:RenderLimit
  graphics:Partial<GraphicsSettings>
  shader:string
  frameBytes:number
  /** Reserve the upper half of reverse Z for a camera-local pass, even when empty. */
  foreground?:boolean
  customPresentation?:boolean
  postSpotlights?:boolean
  terrainEffects?:boolean
  motionVectors:boolean
  constants:Record<string,Record<string,number>>
}
type WorldPass={
  visible:Plan
  first:number
  geometryGroup:GPUBindGroup
  meshGroup:GPUBindGroup
  standard:{pipeline:GPURenderPipeline,group:GPUBindGroup}
  primeGroup?:GPUBindGroup
  background:{pipeline:GPURenderPipeline,group:GPUBindGroup}
  overlay?:Plan
  translucent?:(pass:GPURenderPassEncoder)=>void
  timestampWrites?:GPURenderPassTimestampWrites
}

// Custom shaders share the default renderer's entry points, frame lifetime,
// reverse-Z world, shadow pipelines and HDR output. Only the payload changes.
export async function createWorldRenderer<T>(options:WorldOptions,setup:(world:Awaited<ReturnType<typeof initialize>>)=>Promise<T>):Promise<T>{
  const {canvas}=options
  const graphics={...defaults,...options.graphics}
  const gpu=navigator.gpu
  if(!gpu)throw Error('WebGPU requires a supported browser on localhost or HTTPS.')
  const adapter=await gpu.requestAdapter({powerPreference:'high-performance'})
  const context=canvas.getContext('webgpu')
  if(!adapter||!context)throw Error('No WebGPU adapter found. Enable hardware acceleration in your browser.')
  const requiredFeatures:GPUFeatureName[]=[]
  if(adapter.features.has('timestamp-query'))requiredFeatures.push('timestamp-query')
  if(graphics.textureCompression==='auto'&&adapter.features.has('texture-compression-bc'))
    requiredFeatures.push('texture-compression-bc')
  const device=await adapter.requestDevice({requiredFeatures})
  const world=await initialize(options,graphics,adapter.info,device,context,gpu.getPreferredCanvasFormat())
    .catch(error=>{
      context.unconfigure()
      device.destroy()
      throw error
    })
  try{return await setup(world)}
  catch(error){world.dispose();throw error}
}

async function initialize(options:WorldOptions,graphics:GraphicsSettings,adapterInfo:GPUAdapterInfo,
  device:GPUDevice,context:GPUCanvasContext,format:GPUTextureFormat){
  const {canvas,limit:renderLimit,frameBytes,motionVectors,constants:passConstants}=options
  const timer=createTimer(device)
  const samples=graphics.msaa
  const supportsDynamicResolution=!!timer&&graphics.resolution!=='native'
  let adaptiveOverride:boolean|undefined
  function setDynamicResolution(enabled?:boolean){adaptiveOverride=enabled}
  const quality=createQuality(graphics.targetFps)
  const cache=geometryCache(device,graphics.geometryBudgetMiB*1048576)
  const stats:RenderStats={
    probeCaptures:0,worldCalls:0,shadowCalls:0,shadowTriangles:0,
    sunShadowTriangles:0,localShadowUpdates:0,localShadowRestores:0,localShadowRebuilds:0,
    localShadowTriangles:[],triangles:0,scale:1,meshes:0
  }
  let disposed=false
  let failure:string|undefined
  device.lost.then(info=>{if(!disposed)failure='WebGPU device lost. Reload to reconnect. '+info.message})
  device.addEventListener('uncapturederror',event=>{failure??=event.error.message})
  context.configure({device,format,alphaMode:'opaque'})

  const depthType=samples===1?'texture_depth_2d':'texture_depth_multisampled_2d'
  const sampling=`const msaaSamples=${samples}; @group(0) @binding(5) var depth: ${depthType};`
  const terrain=options.terrainEffects?terrainCode.replaceAll('// @effects ',''):terrainCode
  const formats=`const worldDepthLimit=${options.foreground?'0.5':'1.0'};`
  const surface=graphics.fineMapSlots?surfaceCode.replaceAll('// @stream ',''):surfaceCode
  const source=[options.shader,sampling,formats,motionVectors?temporalCode:'',commonCode,localCode,waterCode,ssaoCode,surface,lightCode,terrain,presentationShader(options.foreground,options.customPresentation,motionVectors)].join('\n')
  const module=device.createShaderModule({label:'Bungine World',code:source})
  const errors=(await module.getCompilationInfo()).messages.filter(m=>m.type==='error')
  if(errors.length){
    throw Error(errors.map(m=>'shader '+m.lineNum+': '+m.message).join('\n'))
  }

  const descriptor=(entryPoint:string,fragment?:string):GPURenderPipelineDescriptor=>{
    const post=entryPoint==='screen'
    const sky=entryPoint==='background'
    const local=entryPoint==='localCaster'||entryPoint==='meshLocalCaster'
    const masked=entryPoint==='meshCaster'||entryPoint==='meshLocalCaster'
    const colorFormat=fragment==='finish'?format:'rgba16float'
    const prime=fragment==='primeDepth'
    const mrt=sky||fragment==='surface'
    const targets:GPUColorTargetState[]=!motionVectors
      ?[{format:colorFormat,writeMask:prime?0:GPUColorWrite.ALL}]
      :mrt
      ?[{format:'rgba16float'},{format:'rg16float'}]
      :prime
        ?[{format:'rgba16float',writeMask:0},{format:'rg16float',writeMask:0}]
        :[{format:colorFormat}]
    const color=fragment?{module,entryPoint:fragment,constants:passConstants[fragment],targets}:undefined
    return {
      label:entryPoint,layout:'auto',
      vertex:{module,entryPoint,buffers:entryPoint.startsWith('mesh')?[meshLayout]:[]},
      fragment:masked?{module,entryPoint:'maskDepth',targets:[]}:color,
      primitive:{cullMode:post||sky||local?'none':'back'},
      multisample:{count:post||!fragment?1:samples},
      depthStencil:post?undefined:{
        format:'depth32float',
        depthWriteEnabled:!sky,
        depthCompare:sky?'equal':fragment?'greater':'less',
        depthBias:prime?-2:fragment?0:2,
        depthBiasSlopeScale:fragment?0:1.5
      }
    }
  }
  const pass=(entry:string,fragment?:string)=>device.createRenderPipelineAsync(descriptor(entry,fragment))
  const mapped=descriptor('meshGeometry','surface')
  mapped.fragment!.constants={...passConstants.surface,standardMesh:1}
  const [caster,sky,world,meshCaster,meshWorld,localBox,localMesh,prime,standard]=await Promise.all([
    pass('caster'),pass('background','atmosphere'),pass('geometry','surface'),
    pass('meshCaster'),pass('meshGeometry','surface'),pass('localCaster'),pass('meshLocalCaster'),
    samples===1?pass('meshGeometry','primeDepth'):undefined,
    device.createRenderPipelineAsync(mapped)
  ])

  const frame=device.createBuffer({size:frameBytes,usage:GPUBufferUsage.UNIFORM|GPUBufferUsage.COPY_DST})
  function group(pipeline:GPURenderPipeline,entries:GPUBindGroupEntry[],uniform=frame){
    return device.createBindGroup({layout:pipeline.getBindGroupLayout(0),entries:[{binding:0,resource:{buffer:uniform}},...entries]})
  }

  let depth:GPUTexture|undefined,color:GPUTexture|undefined,image:GPUTexture|undefined
  let velocity:GPUTexture|undefined,velocityMsaa:GPUTexture|undefined
  let colorView:GPUTextureView|undefined,depthView:GPUTextureView,imageView:GPUTextureView
  let velocityView:GPUTextureView|undefined,velocityMsaaView:GPUTextureView|undefined
  let renderTargetBytes=0

  function resize(){
    const {width:w,height:h}=renderSize(canvas.clientWidth,canvas.clientHeight,window.devicePixelRatio||1,
      device.limits.maxTextureDimension2D,graphics.resolution,stats.scale,renderLimit)
    const targetFormat='rgba16float'
    if(depth&&canvas.width===w&&canvas.height===h)return false
    canvas.width=w
    canvas.height=h
    depth?.destroy();color?.destroy();image?.destroy();velocity?.destroy();velocityMsaa?.destroy()
    const usage=GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.TEXTURE_BINDING
    depth=device.createTexture({size:[w,h],format:'depth32float',sampleCount:samples,usage})
    color=samples===1?undefined:device.createTexture({size:[w,h],format:targetFormat,sampleCount:samples,usage:GPUTextureUsage.RENDER_ATTACHMENT})
    image=device.createTexture({size:[w,h],format:targetFormat,usage})
    velocity=!motionVectors?undefined:device.createTexture({label:'Motion vectors',size:[w,h],format:'rg16float',usage})
    velocityMsaa=!motionVectors||samples===1?undefined:device.createTexture({label:'MSAA motion vectors',size:[w,h],format:'rg16float',sampleCount:samples,usage:GPUTextureUsage.RENDER_ATTACHMENT})
    depthView=depth.createView()
    colorView=color?.createView()
    imageView=image.createView()
    velocityView=velocity?.createView()
    velocityMsaaView=velocityMsaa?.createView()
    renderTargetBytes=w*h*(4*samples+8+(samples>1?8*samples:0)+(motionVectors?4+(samples>1?4*samples:0):0))
    return true
  }

  const shadowSize=2048,minRadius=42,maxFocus=110,radiusScale=.82

  const canopyPass=!!options.constants.surface?.useCanopy
  const sunMap=device.createTexture({size:[shadowSize,shadowSize],format:'depth32float',
    usage:GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.COPY_SRC|GPUTextureUsage.COPY_DST})
  const shadow=sunMap.createView(),sunLayers=sunMap.createView({dimension:'2d-array'})
  const distantFrame=device.createBuffer({size:frameBytes,usage:GPUBufferUsage.UNIFORM|GPUBufferUsage.COPY_DST})
  let distantMap:GPUTexture|undefined
  const midFrame=device.createBuffer({size:frameBytes,usage:GPUBufferUsage.UNIFORM|GPUBufferUsage.COPY_DST})
  let midBox:GPUBindGroup,midMesh:GPUBindGroup

  const noTransmission=device.createTexture({size:[1,1],format:'depth32float',usage:GPUTextureUsage.TEXTURE_BINDING})
  const sampler=device.createSampler({compare:'less-equal',minFilter:'linear',magFilter:'linear'})
  const canopyTex=canopyPass?device.createTexture({size:[512,512],format:'depth32float',
    usage:GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.TEXTURE_BINDING}):undefined
  const canopyDepth=canopyTex?canopyTex.createView():shadow
  const canopy=canopyPass?await Promise.all([pass('canopyCaster'),pass('meshCanopyCaster')]):undefined
  let canopyGroups:GPUBindGroup[]=[],canopyTile=''
  let shadowGroup:GPUBindGroup,meshShadow:GPUBindGroup
  function bindShadows(objects:GPUBuffer,maskMaps:GPUBindGroupEntry[]){
    const instances={binding:1,resource:{buffer:objects}}
    shadowGroup=group(caster,[instances])
    meshShadow=group(meshCaster,[instances,...maskMaps])
    clearFaces()
    if(canopy)canopyGroups=canopy.map(pipeline=>group(pipeline,[instances]))
    midBox=group(caster,[instances],midFrame)
    midMesh=group(meshCaster,[instances,...maskMaps],midFrame)
  }

  function projectSun(camera:Camera,light:Lighting,fitted:ReturnType<typeof fitSun>,distantFit:ReturnType<typeof fitSun>,solid:boolean){
    const {p,yaw,pitch}=camera
    const bridge=!!distantFit&&Math.max(distantFit.width,distantFit.height)>maxFocus
    const layers=bridge?2:distantFit?1:0
    const shadowLayers=layers+Number(solid)
    const resizeDistant=shadowLayers!==(distantMap?.depthOrArrayLayers??0)
    if(resizeDistant){
      distantMap?.destroy()
      distantMap=shadowLayers?device.createTexture({label:'Landscape and solid shadows',size:[shadowSize,shadowSize,shadowLayers],format:'depth32float',
        usage:GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.COPY_SRC|GPUTextureUsage.COPY_DST}):undefined
    }

    const a=Math.cos(yaw),b=Math.sin(yaw),c=Math.cos(pitch),d=Math.sin(pitch)
    const focus=Math.min(maxFocus,Math.max(14,p[1]/Math.max(.4,-d)))
    const radius=Math.max(minRadius,focus*radiusScale)
    const snap=(t:number)=>Math.round(t*shadowSize/(2*radius))*(2*radius)/shadowSize
    const x=p[0]+b*c*focus,y=p[1]+d*focus,z=p[2]-a*c*focus
    const {sun:direction,across,up}=fitted??lightBasis(light)
    const [cx,cy,cz]=fitted?.center??[x,y,z]
    const center=(v:number[])=>v[0]*cx+v[1]*cy+v[2]*cz
    const sunDepth=fitted?center(direction):p[0]*direction[0]+p[1]*direction[1]+p[2]*direction[2]
    return {p,sunDepth,direction,across,up,center,radius,snap,bridge,distantFit,layers,solid,resizeDistant}
  }

  function shadowBindings(){
    return [{binding:44,resource:{buffer:midFrame}},
      {binding:34,resource:(distantMap??noTransmission).createView({dimension:'2d-array'})},
      {binding:35,resource:{buffer:distantFrame}}]
  }

  function staticDepth(){
    let texture:GPUTexture|undefined
    let projection:number[]=[]
    let validOutput=false
    function prepare(u:Float32Array,enabled:boolean,invalidate:boolean){
      if(!enabled){
        texture?.destroy();texture=undefined;projection=[];validOutput=false
        return
      }
      const r=u[23]
      const refresh=invalidate||!texture||projection[3]!==r||
        Math.abs(u[20]-projection[0])>r/24||Math.abs(u[21]-projection[1])>r/24||
        Math.abs(u[22]-projection[2])>r/12
      if(refresh){projection=Array.from(u.subarray(20,24));validOutput=false}
      else u.set(projection,20)
      texture??=device.createTexture({label:'Static sun depth',size:[shadowSize,shadowSize],format:'depth32float',
        usage:GPUTextureUsage.COPY_SRC|GPUTextureUsage.COPY_DST})
      return {
        texture,refresh,
        get validOutput(){return validOutput},
        set validOutput(v:boolean){validOutput=v}
      }
    }
    return {
      prepare,
      get bytes(){return texture?shadowSize*shadowSize*4:0},
      dispose(){texture?.destroy();texture=undefined}
    }
  }
  const nearDepth=staticDepth(),middleDepth=staticDepth()

  const faces=new Map<number,{uniform:GPUBuffer,box:GPUBindGroup,mesh:GPUBindGroup}>()
  function clearFaces(){
    for(const f of faces.values())f.uniform.destroy()
    faces.clear()
  }
  let lastFixed:Plan|undefined,localFixed:Plan|undefined
  const faceData=new Float32Array(80)
  let localLayers:{source:LocalLight,size:number,faceMask:number,animated:boolean,movingDeformer:boolean,stableFrames:number,stationary:boolean,refresh:boolean,texture?:GPUTexture}[]=[]
  type Inputs={encoder:GPUCommandEncoder,dynamic:Plan,offset:number,movingOffset:number}
  type Atlas=ReturnType<Awaited<ReturnType<typeof createLights>>['update']>
  function renderShadows(inputs:Inputs & {
    fixed:Plan,takeStart:()=>GPURenderPassTimestampWrites|undefined,
    projection:ReturnType<typeof projectSun>,nearLayer:ReturnType<typeof nearDepth.prepare>,
    uniforms:Float32Array,changed:boolean,sunActive:boolean,reuseDepth:boolean,canopyShafts:boolean,
    objects:GPUBuffer,maskMaps:GPUBindGroupEntry[],atlas:Atlas,time:number,
    afterSun?:(moving:Plan)=>number
  }){
    const {fixed,takeStart,projection,nearLayer,uniforms,changed,sunActive,reuseDepth,canopyShafts,objects,maskMaps,atlas,time}=inputs
    const start=cache.submittedTriangles
    let shadowCalls=0
    function cascade(
      {encoder,dynamic,offset,movingOffset}:Inputs,
      map:GPUTexture,view:GPUTextureView,layer:ReturnType<typeof nearDepth.prepare>,
      volume:ReturnType<typeof sunVolume>|undefined,
      box:GPUBindGroup,mesh:GPUBindGroup,foliage?:boolean,
      staticBendMax=0
    ){
      const hasDyn=dynamic.instances>0||hasDynamicBatches(fixed,{foliage,inside:volume,staticBendMax})
      if(layer){
        if(layer.refresh){
          const basePass=encoder.beginRenderPass({timestampWrites:takeStart(),colorAttachments:[],depthStencilAttachment:{
            view,depthClearValue:1,depthLoadOp:'clear',depthStoreOp:'store'
          }})
          shadowCalls+=cache.submit(basePass,fixed,offset,caster,box,meshCaster,mesh,{foliage,inside:volume,cacheable:true,staticBendMax})
          basePass.end()
          encoder.copyTextureToTexture({texture:map},{texture:layer.texture},[shadowSize,shadowSize])
          if(!hasDyn){layer.validOutput=true;return true}
        }else if(!hasDyn&&layer.validOutput){
          return false
        }else{
          encoder.copyTextureToTexture({texture:layer.texture},{texture:map},[shadowSize,shadowSize])
        }
        if(!hasDyn){layer.validOutput=true;return true}
        layer.validOutput=false
      }
      const pass=encoder.beginRenderPass({timestampWrites:takeStart(),colorAttachments:[],depthStencilAttachment:{
        view,depthClearValue:1,depthLoadOp:layer?'load':'clear',depthStoreOp:'store'
      }})
      shadowCalls+=cache.submit(pass,fixed,offset,caster,box,meshCaster,mesh,{foliage,inside:volume,cacheable:layer?false:undefined,staticBendMax})
      shadowCalls+=cache.submit(pass,dynamic,movingOffset,caster,box,meshCaster,mesh,{foliage})
      pass.end()
      return true
    }

    function nearShadows(projection:ReturnType<typeof projectSun>,layer:ReturnType<typeof nearDepth.prepare>,uniforms:Float32Array,changed:boolean){
      const {layers,solid,resizeDistant}=projection
      const volume=sunVolume(uniforms)
      const updated=cascade(inputs,sunMap,shadow,layer,volume,shadowGroup,meshShadow,false,0)
      if(!solid||!distantMap)return
      const {encoder,dynamic,offset,movingOffset}=inputs
      if(updated||resizeDistant||changed)encoder.copyTextureToTexture({texture:sunMap},{texture:distantMap,origin:[0,0,layers]},[shadowSize,shadowSize])
      if(layer)layer.validOutput=false
      const leaves=encoder.beginRenderPass({timestampWrites:takeStart(),colorAttachments:[],depthStencilAttachment:{
        view:shadow,depthLoadOp:'load',depthStoreOp:'store'
      }})
      shadowCalls+=cache.submit(leaves,fixed,offset,caster,shadowGroup,meshCaster,meshShadow,{foliage:true,inside:volume})
      shadowCalls+=cache.submit(leaves,dynamic,movingOffset,caster,shadowGroup,meshCaster,meshShadow,{foliage:true})
      leaves.end()
    }

    function landscape(projection:ReturnType<typeof projectSun>,uniforms:Float32Array,reuseDepth:boolean,
      changed:boolean,canopyShafts:boolean,objects:GPUBuffer,maskMaps:GPUBindGroupEntry[]){
      const {encoder}=inputs
      const {p,bridge,sunDepth,center,up,across,resizeDistant,layers,distantFit}=projection
      function canopyShadows(encoder:GPUCommandEncoder,offset:number,enabled:boolean,changed:boolean){
        if(changed)canopyTile=''
        if(!canopy||!enabled)return
        const tile=p.map(t=>Math.round(Math.fround(t)/32)).join(',')
        if(tile===canopyTile)return
        const volume=encoder.beginRenderPass({colorAttachments:[],depthStencilAttachment:{
          view:canopyDepth,depthClearValue:1,depthLoadOp:'clear',depthStoreOp:'store'
        }})
        shadowCalls+=cache.submit(volume,fixed,offset,canopy[0],canopyGroups[0],canopy[1],canopyGroups[1])
        volume.end()
        canopyTile=tile
      }
      if(bridge&&distantMap){
        const mid=uniforms.slice(),midRadius=160,texel=2*midRadius/shadowSize
        const align=(v:number[])=>Math.round(center(v)/texel)*texel
        mid.set([align(across),align(up),sunDepth,midRadius],20)
        mid.set([midRadius,2*midRadius],72)
        const midLayer=middleDepth.prepare(mid,reuseDepth,changed||resizeDistant)
        device.queue.writeBuffer(midFrame,0,mid)
        // Sub-texel wind sway (<= 1.1 shadow texels) is baked into the mid cascade static cache.
        cascade(inputs,distantMap,distantMap.createView({dimension:'2d',arrayLayerCount:1}),midLayer,sunVolume(mid),midBox,midMesh,undefined,texel*1.1)
      }else middleDepth.prepare(uniforms,false,false)

      if((changed||resizeDistant||fixed.hasRevisedMeshes)&&distantMap&&distantFit){
        const {across:fa,up:fu,sun:fs,center:at,width:fw,height:fh,depth:fd}=distantFit
        const project=(v:number[])=>v.reduce((sum,val,i)=>sum+val*at[i],0)
        const far=uniforms.slice()
        far.set([project(fa),project(fu),project(fs),fw],20)
        far.set(fa,28);far.set(fu,32);far.set([fh,fd],72)
        far[79]=0
        device.queue.writeBuffer(distantFrame,0,far)
        const sceneDepth=encoder.beginRenderPass({colorAttachments:[],depthStencilAttachment:{
          view:distantMap.createView({dimension:'2d',baseArrayLayer:layers-1,arrayLayerCount:1}),depthClearValue:1,depthLoadOp:'clear',depthStoreOp:'store'
        }})
        const instance={binding:1,resource:{buffer:objects}}
        shadowCalls+=cache.submit(sceneDepth,fixed,inputs.offset,caster,group(caster,[instance],distantFrame),
          meshCaster,group(meshCaster,[instance,...maskMaps],distantFrame))
        sceneDepth.end()
      }

      canopyShadows(encoder,inputs.offset,canopyShafts,changed)

    }
    function local(atlas:Atlas,objects:GPUBuffer,maskMaps:GPUBindGroupEntry[],currTime:number,localMoving?:Plan){
      const {encoder,dynamic,movingOffset}=inputs
      const {sources,dirty,baseDirty,size}=atlas
      const changed=lastFixed!==fixed
      if(changed){
        lastFixed=fixed
        localFixed=sources.length?localCasters(fixed):undefined
      }
      stats.localShadowRebuilds=stats.localShadowRestores=0
      stats.localShadowTriangles.length=sources.length
      stats.localShadowTriangles.fill(0)
      if(changed||baseDirty.size||localLayers.length!==sources.length){
        const previous=new Map(localLayers.map(layer=>[layer.source.id,layer]))
        localLayers=sources.map((source,i)=>{
          const old=previous.get(source.id),faceMask=atlas.faceMasks[i]
          const reuse=old&&!changed&&old.faceMask===faceMask&&source.mobility===old.source.mobility&&old.size===size&&
            source.range===old.source.range&&source.p.every((v,k)=>v===old.source.p[k])
          if(reuse&&(!baseDirty.has(i)||old.texture)){
            previous.delete(source.id)
            return old
          }
          dirty.add(i)
          localFixed??=localCasters(fixed)
          const inside=localVolume(source.p,source.range)
          const animated=hasDynamicBatches(localFixed,{inside})
          const stationary=(source.mobility==='stationary'||source.mobility==='static')&&localFixed.batches.some(b=>!b.shadowMotion&&(!b.bounds||inside(b.bounds)))
          const texture=stationary&&old?.size===size?old.texture:undefined
          if(texture)previous.delete(source.id)
          return {source,size,faceMask,animated,movingDeformer:false,stableFrames:0,stationary,refresh:true,texture}
        })
        for(const layer of previous.values())layer.texture?.destroy()
      }
      let moving=localMoving
      if(sources.length&&hasDynamicBatches(dynamic,{trackRevisions:true}))moving??=localCasters(dynamic)
      for(let i=0;i<localLayers.length;i++){
        const layer=localLayers[i]
        const {p,range}=layer.source
        // Wind can reach a light even when the rest pose lies outside its range.
        const deformed=!!moving&&hasDynamicBatches(moving,{inside:localVolume(p,range),trackRevisions:true})
        if(layer.animated||layer.movingDeformer||deformed)dirty.add(i)
        layer.movingDeformer=deformed
        // Wait through a repeated simulation tick before allocating depth
        // for a stopped moving light. A new projection resets this layer.
        if(layer.source.mobility!=='static'&&layer.source.mobility!=='stationary'&&layer.stableFrames<3){
          layer.stableFrames++
          if(layer.stableFrames===3){
            const inside=localVolume(p,range)
            layer.stationary=localFixed!.batches.some(b=>!b.shadowMotion&&(!b.bounds||inside(b.bounds)))
          }
        }
      }
      stats.localShadowUpdates=dirty.size
      if(!dirty.size)return
      moving??=localCasters(dynamic)
      for(const layer of dirty){
        const startTriangles=cache.submittedTriangles
        const state=localLayers[layer],source=sources[layer]
        const inRange=localVolume(source.p,source.range)
        const overlay=state.stationary&&(state.animated||moving.batches.some(b=>!b.bounds||inRange(b.bounds)))
        const target={texture:atlas.texture,origin:[0,0,layer] as const}
        const extent=[size*3,size*2] as const
        function render(cacheable?:boolean){
          const pass=encoder.beginRenderPass({timestampWrites:takeStart(),colorAttachments:[],depthStencilAttachment:{
            view:atlas.layers[layer],depthClearValue:1,depthLoadOp:cacheable===false?'load':'clear',depthStoreOp:'store'
          }})
          for(let f=0;f<6;f++){
            if(!(state.faceMask&(1<<f)))continue
            const inside=localVolume(source.p,source.range,f)
            const index=layer*6+f
            let face=faces.get(index)
            if(!face){
              const uniform=device.createBuffer({size:frameBytes,usage:GPUBufferUsage.UNIFORM|GPUBufferUsage.COPY_DST})
              const instance={binding:1,resource:{buffer:objects}}
              face={uniform,box:group(localBox,[instance],uniform),mesh:group(localMesh,[instance,...maskMaps],uniform)}
              faces.set(index,face)
            }
            if(cacheable!==false||!state.refresh){
              faceData.set(source.p);faceData[3]=f;faceData[79]=currTime
              device.queue.writeBuffer(face.uniform,0,faceData)
            }
            pass.setViewport(f%3*size,Math.floor(f/3)*size,size,size,0,1)
            shadowCalls+=cache.submit(pass,localFixed!,inputs.offset,localBox,face.box,localMesh,face.mesh,{inside,cacheable})
            if(cacheable!==true)shadowCalls+=cache.submit(pass,moving!,movingOffset,localBox,face.box,localMesh,face.mesh,{inside})
          }
          pass.end()
        }
        if(!state.stationary)render()
        else{
          // Until a changing caster appears, the atlas itself holds the clean base.
          if(state.refresh){
            render(true)
            stats.localShadowRebuilds++
          }
          if(state.texture||overlay){
            const timestampWrites=takeStart()
            if(timestampWrites)encoder.beginComputePass({timestampWrites}).end()
          }
          if(state.texture&&!state.refresh){
            encoder.copyTextureToTexture({texture:state.texture},target,extent)
            stats.localShadowRestores++
          }else if(overlay||state.texture){
            state.texture??=device.createTexture({label:'Static local depth',size:extent,format:'depth32float',
              usage:GPUTextureUsage.COPY_SRC|GPUTextureUsage.COPY_DST})
            encoder.copyTextureToTexture(target,{texture:state.texture},extent)
          }
          if(overlay)render(false)
          state.refresh=false
        }
        stats.localShadowTriangles[layer]=cache.submittedTriangles-startTriangles
      }
    }
    if(sunActive){
      nearShadows(projection,nearLayer,uniforms,changed)
      landscape(projection,uniforms,reuseDepth,changed,canopyShafts,objects,maskMaps)
    }else middleDepth.prepare(uniforms,false,false)
    stats.sunShadowTriangles=cache.submittedTriangles-start
    const moving=inputs.afterSun?localCasters(inputs.dynamic):undefined
    if(moving&&inputs.afterSun)shadowCalls+=inputs.afterSun(moving)
    local(atlas,objects,maskMaps,time,moving)
    stats.shadowCalls=shadowCalls
    stats.shadowTriangles=cache.submittedTriangles-start
  }

  const occlusion=screenOcclusion(device,module,frame,'rgba16float')
  function begin(playing:boolean){
    if(disposed)return
    if(failure)throw Error(failure)
    const adaptive=supportsDynamicResolution&&(adaptiveOverride??(playing&&graphics.dynamicResolution))
    stats.scale=quality.update(timer?.milliseconds,timer?.serial,adaptive)
    const resized=resize()
    return {resized,adaptive,imageView,colorView,depthView,velocityView,velocityMsaaView}
  }

  function draw(encoder:GPUCommandEncoder,scene:WorldPass){
    const {visible,first,geometryGroup,meshGroup,standard,primeGroup,background,overlay}=scene
    const {width:w,height:h}=canvas
    if(overlay&&!options.foreground)throw Error('Overlay requires foreground depth')
    const attachments=[colorAttachment(colorView,imageView)]
    if(velocityView)attachments.push(colorAttachment(velocityMsaaView,velocityView))
    const main=encoder.beginRenderPass({
      timestampWrites:scene.timestampWrites,colorAttachments:attachments,
      depthStencilAttachment:{view:depthView,depthClearValue:0,depthLoadOp:'clear',depthStoreOp:'store'}
    })
    main.setViewport(0,0,w,h,0,options.foreground ? .5 : 1)
    const before=cache.submittedTriangles
    const primeCalls=prime&&primeGroup?cache.submit(main,visible,first,prime,primeGroup,prime,primeGroup,{depthOnly:true}):0
    const primeTriangles=cache.submittedTriangles-before
    cache.submit(main,visible,first,world,geometryGroup,meshWorld,meshGroup,{standard})
    main.setPipeline(background.pipeline)
    main.setBindGroup(0,background.group)
    main.draw(3)
    scene.translucent?.(main)
    if(overlay?.instances){
      main.setViewport(0,0,w,h,.5,1)
      cache.submit(main,overlay,first+visible.instances,world,geometryGroup,meshWorld,meshGroup)
    }
    main.end()
    stats.meshes=cache.size
    stats.worldCalls=primeCalls+visible.batches.length+(overlay?.batches.length??0)
    stats.triangles=primeTriangles+visible.triangles+(overlay?.triangles??0)
  }

  async function lighting(meshes:MeshLibrary,ground:GPUBindGroupEntry,liveLights?:Parameters<typeof createLights>[2]){
    const locals=await createLights(device,graphics.areaLights==='ltc',liveLights)
    const probes=createIrradiance(device,meshes)
    const probe=reflectionProbe(device,samples,motionVectors,frameBytes)
    const skyBindings=[{binding:2,resource:sunLayers},{binding:3,resource:sampler}]
    const skyGroup=group(sky,skyBindings)
    const makePost=await postPipeline(device,module,frame,fragment=>pass('screen',fragment),
      ()=>[...skyBindings,...probe.entries,ground],canopyPass||options.postSpotlights?canopyDepth:undefined,!!options.foreground,
      options.postSpotlights?locals.volume:undefined)

    // Rebuild all consumers together when instance storage, maps or an atlas changes.
    function bindSurfaces(objects:GPUBuffer,maps:GPUBindGroupEntry[],extra:GPUBindGroupEntry[],depth:GPUBindGroupEntry[]){
      const instances={binding:1,resource:{buffer:objects}}
      const masks=maps.filter(e=>e.binding===19||e.binding===20)
      bindShadows(objects,masks)
      const resources=[instances,...skyBindings,...shadowBindings(),...probes.entries,...maps,...locals.entries,
        locals.areaTable,ground,...extra]
      const bindings=[...resources,...probe.entries,probe.diffuse]
      return {resources,bindings,masks,geometryGroup:group(world,bindings),meshGroup:group(meshWorld,bindings),
        standard:{pipeline:standard,group:group(standard,bindings)},
        primeGroup:prime?group(prime,[instances,...masks,...depth]):undefined}
    }
    function capture(encoder:GPUCommandEncoder,uniforms:Float32Array,origin:number[],plan:Plan,first:number,
      resources:GPUBindGroupEntry[],background?:{pipeline:GPURenderPipeline,bind:(buffer:GPUBuffer)=>GPUBindGroup}){
      stats.probeCaptures+=probe.count||1
      const bindings=[...resources,...probe.empty]
      probe.capture(encoder,uniforms,origin,(rp,buffer,position,face)=>{
        rp.setPipeline(background?.pipeline??sky)
        rp.setBindGroup(0,background?.bind(buffer)??group(sky,skyBindings,buffer))
        rp.draw(3)
        cache.submit(rp,plan,first,world,group(world,bindings,buffer),meshWorld,group(meshWorld,bindings,buffer),{inside:localVolume(position,Infinity,face)})
      })
    }
    function dispose(){
      makePost.dispose()
      probe.dispose()
      probes.dispose()
      locals.dispose()
    }
    return {locals,probes,probe,skyGroup,makePost,history:historyState(),bindSurfaces,capture,dispose}
  }

  function present(encoder:GPUCommandEncoder,post:ReturnType<Awaited<ReturnType<typeof postPipeline>>['prepare']>,shafts:boolean,bloom:number,adaptation:boolean){
    post(encoder,context.getCurrentTexture().createView(),shafts,bloom,adaptation,timer?.end())
    timer?.encode(encoder)
    device.queue.submit([encoder.finish()])
    timer?.submit()
  }

  return {
    device,adapterInfo,samples,module,frame,cache,stats,timer,group,descriptor,occlusion,
    caster,sky,world,meshCaster,meshWorld,prime,standard,
    nearDepth,renderShadows,projectSun,minRadius,noTransmission,
    get shadowBytes(){
      return shadowSize*shadowSize*4*(1+(distantMap?.depthOrArrayLayers??0))
        +nearDepth.bytes+middleDepth.bytes+(canopyTex?512*512*4:0)
        +localLayers.reduce((sum,l)=>sum+(l.texture?l.size*l.size*6*4:0),0)
    },
    get faceCount(){return faces.size},
    lighting,begin,draw,present,setDynamicResolution,supportsDynamicResolution,
    get renderTargetBytes(){return renderTargetBytes},
    get disposed(){return disposed},
    dispose(){
      disposed=true
      clearFaces();nearDepth.dispose();middleDepth.dispose()
      for(const layer of localLayers)layer.texture?.destroy()
      sunMap.destroy();distantMap?.destroy();noTransmission.destroy();canopyTex?.destroy()
      midFrame.destroy();distantFrame.destroy()
      frame.destroy()
      depth?.destroy();color?.destroy();image?.destroy();velocity?.destroy();velocityMsaa?.destroy()
      cache.dispose()
      timer?.dispose()
      context.unconfigure()
      device.destroy()
    }
  }
}
