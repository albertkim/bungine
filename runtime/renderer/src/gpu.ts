import {basis,beamInView} from './view'
import {staticSource} from './visibility'
import {frameBytes,type ReflectionLayout} from './reflections'
import {batch,boundCasters,shadowBatches,type Plan} from './batch'
import {defaults,type GraphicsSettings,type RenderLimit} from './graphics'
import type {MeshLibrary} from './mesh'
import type {LocalLight,TransientLight} from './lights'
import {createBakedGpu} from './bakedGpu'
import type {BakedLighting} from './bakedLighting'
import bakedCode from './baked.wgsl?raw'
import localCode from './lights.wgsl?raw'
import {inspectMaterials,materialMaps} from './maps'
import {effectLibrary,uploadEffects,type SurfaceEffectDefinition} from './surfaceEffects'
import {MaterialRegistry,type MaterialEntry} from './materialRegistry'
import {createWorldRenderer} from './world'
import {daylight,daylightAir,fitSun,type Atmosphere} from './light'
import type {Camera,Draw,Lighting,MemoryStats,Presentation,Quat,SceneGeometry,V} from './api'
import {defaultPresentation} from './api'
import {groundBinding,type TerrainSurface,type Blend} from './terrainSurface'
import worldCode from './world.wgsl?raw'
import airCode from './air.wgsl?raw'
import waterCode from './water.wgsl?raw'
import finalCode from './presentation.wgsl?raw'

const defaultSurface=`fn bungineSurface(m:SurfaceInput, ctx:SurfaceContext)->SurfaceInput {return m;}`
const code=[worldCode,airCode,localCode,waterCode,finalCode].join('\n')

const stride=48
const surfaceFor=(draw:Draw,slot?:string)=>slot&&draw.slotSurfaces?draw.slotSurfaces[slot]:draw.surface

function quatOf(d:{yaw?:number,rotation?:Quat}):Quat{
  return d.rotation??[0,-Math.sin((d.yaw??0)/2),0,Math.cos((d.yaw??0)/2)]
}

function packSky(air:Atmosphere){
  const s=air.skyStyle
  const zenith=s?.zenith??[.158,.416,.664]
  const horizon=s?.horizon??[.914,.866,.792]
  const sunHalo=s?.sunHalo??[1,.84,.65]
  const cloudLit=s?.cloudLit??[.63,.67,.73]
  const cloudShade=s?.cloudShade??[.4,.51,.65]
  const cloudScale=s?.cloudScale??[2.12,2.74]
  const cloudWind=s?.cloudWind??[0,0]
  const sunDisc=s?.sunDisc??0
  const horizonHeight=s?.horizonHeight??.185
  const g=s?.ground
  const groundMode=g?(g.grid?1:2):1
  const groundNear=g?.nearColor??[.065,.088,.112]
  const groundFar=g?.farColor??(g?g.nearColor:[.17,.21,.255])
  return [
    ...zenith,sunDisc,
    ...horizon,horizonHeight,
    ...sunHalo,groundMode,
    ...cloudLit,cloudScale[0],
    ...groundNear,cloudScale[1],
    ...groundFar,cloudWind[0],
    ...cloudShade,cloudWind[1],
  ]
}

export async function createRenderer(
  renderLimit:RenderLimit,
  canvas:HTMLCanvasElement,
  materialsInput:readonly MaterialEntry[]=[],
  meshes:MeshLibrary={},
  terrainSurface?:TerrainSurface,
  atmosphere:Atmosphere=daylightAir,
  graphics:GraphicsSettings=defaults,
  surfaceShader?:string,
  bakedLighting?:BakedLighting,
  surfaceEffects:readonly SurfaceEffectDefinition[]=[]
){
  let registry=new MaterialRegistry(materialsInput)
  let parents=registry.materials
  const effects=effectLibrary(surfaceEffects,terrainSurface?.layers.map(m=>m.id))
  let effectPlan=effects.plan(registry)
  // Keep unbaked pipelines free of additional bindings and interpolators.
  const source=bakedLighting?code.replaceAll('// @baked ','')+'\n'+bakedCode:code
  const worldSource=effects.shader?source.replaceAll('// @effects ','')+'\n'+effects.shader:source
  const useLtc=graphics.areaLights==='ltc'
  const canopyPass=!!terrainSurface||parents.some(m=>m.foliage==='crown')
  const areaLighting={useLtc:Number(useLtc),referenceArea:Number(graphics.areaLights==='reference')}
  const surfaceLighting={...areaLighting,useTerrain:Number(!!terrainSurface),useCanopy:Number(canopyPass)}
  const passConstants:Record<string,Record<string,number>>={
    surface:surfaceLighting,
    accumulate:{useWater:Number(!!terrainSurface?.water),useCanopy:surfaceLighting.useCanopy}
  }

  return createWorldRenderer({
    canvas,limit:renderLimit,graphics,frameBytes,postSpotlights:true,motionVectors:true,terrainEffects:!!effects.shader,constants:passConstants,
    shader:[worldSource,surfaceShader??defaultSurface].join('\n')
  },async renderer=>{
    const {device,samples,frame,cache,stats,timer,group,occlusion,
      sky,world,meshWorld,nearDepth,minRadius,sunLayers,sampler,prime,standard,
      setDynamicResolution,supportsDynamicResolution}=renderer
    const lightmaps=bakedLighting?createBakedGpu(device,bakedLighting,meshes):undefined
    let fixed=batch<Draw>([],meshes,true)
    let waterY=terrainSurface?.water?.level??0
    const mapOptions={
      compression:graphics.textureCompression,
      fineMapSlots:graphics.fineMapSlots,
      maxMaterialSize:graphics.maxMaterialSize,
      budgetBytes:graphics.materialBudgetMiB*1048576
    }
    let maps=await materialMaps(device,registry.textures,mapOptions)
    let effectBuffer=uploadEffects(device,effectPlan.data)
    const ground=groundBinding(device,registry,terrainSurface)
    const lighting=await renderer.lighting(meshes,ground.entry,lightmaps?.liveLights)
    const {locals,probes,probe,skyGroup,makePost,history}=lighting
    let capturePlan=batch<Draw>([],meshes),needsProbe=false,resources:GPUBindGroupEntry[]
    let fitted:ReturnType<typeof fitSun>
    let lastGeometry:Draw[]|undefined,lastScenery:Draw[]|undefined,lastSun='',lastEnvironment=''

    let lastDetail=false,lastFit=false
    let distantFit:ReturnType<typeof fitSun>
    const casts=(d:Draw)=>d.castShadow??(d.mesh?meshes[d.mesh]?.castShadow:undefined)??true
    const shadowsFor=shadowBatches(meshes,casts,(draw,slot)=>{
      const surface=surfaceFor(draw,slot)
      return surface?parents[registry.resolve(surface.material)]?.foliage:undefined
    },surface=>!!(surface.alphaCutoff??parents[registry.resolve(surface.material)]?.alphaCutoff))

    const captureRows=new Map<string|undefined,Map<Draw,number>>()
    // Track previous-frame rigid transforms per draw ID for automatic object motion vectors.
    type Transform={p:V,s:V,q:Quat}
    let prevTransforms=new Map<string,Transform>()
    let currTransforms=new Map<string,Transform>()

    let objects:GPUBuffer|undefined,geometryGroup:GPUBindGroup
    let standardPass:{pipeline:GPURenderPipeline,group:GPUBindGroup}
    let primeGroup:GPUBindGroup
    let meshGroup:GPUBindGroup
    let data=new Float32Array(0)
    function reserve(count:number){
      if(data.length>=count*stride&&objects)return
      data=new Float32Array(stride*Math.max(256,2**Math.ceil(Math.log2(count))))
      objects?.destroy()
      objects=device.createBuffer({size:data.byteLength,usage:GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_DST})
      bindObjects()
    }

    // Publish complete snapshots. Never let a slower upload replace a newer palette.
    let preparing=false
    async function prepareMaterials(nextInput:readonly MaterialEntry[]){
      if(renderer.disposed)throw Error('Renderer disposed')
      if(preparing)throw Error('Await the pending material update first')
      const next=registry.next(nextInput)
      if(next.parameterKey===registry.parameterKey&&next.textureKey===registry.textureKey)return
      if(!canopyPass&&next.materials.some(m=>m.foliage==='crown'))
        throw Error('Initialize the renderer with crown foliage to enable canopy shadows')
      const nextPlan=effects.plan(next)
      preparing=true
      let pendingEffects:typeof effectBuffer
      let replacement:typeof maps|undefined
      try{
        if(next.textureKey!==registry.textureKey)
          replacement=await materialMaps(device,next.textures,mapOptions)
        if(renderer.disposed)throw Error('Renderer disposed')
        const resize=effectBuffer?.bytes!==nextPlan.data?.byteLength
        const rebind=!!replacement||resize
        if(resize)pendingEffects=uploadEffects(device,nextPlan.data)
        ground.rebind(next)
        if(resize){
          effectBuffer?.dispose()
          effectBuffer=pendingEffects
          pendingEffects=undefined
        }else if(nextPlan.data)effectBuffer?.update(nextPlan.data)
        effectPlan=nextPlan
        registry=next
        parents=next.materials
        lastGeometry=undefined
        locals.invalidateShadows()
        if(replacement){
          maps.dispose()
          maps=replacement
          replacement=undefined
        }
        if(rebind&&objects)bindObjects()
      }finally{
        pendingEffects?.dispose()
        replacement?.dispose()
        preparing=false
      }
    }

    const maskMaps=()=>maps.entries.filter(e=>e.binding===19||e.binding===20)
    function setReflectionLayout(layout?:ReflectionLayout){
      const {changed,resized}=probe.configure(layout)
      if(changed)lastGeometry=undefined
      if(resized){
        if(objects)bindObjects()
        resetPost=true
      }
    }

    function surfaceBindings(){
      return [
        {binding:1,resource:{buffer:objects!}},
        {binding:2,resource:sunLayers},{binding:3,resource:sampler},
        ...renderer.shadowBindings(),
        ...probes.entries,...maps.entries,...locals.entries,locals.areaTable,ground.entry,...(effectBuffer?[effectBuffer.entry]:[]),...(lightmaps?.entries??[])
      ]
    }
    function bindObjects(){
      const instances={binding:1,resource:{buffer:objects!}}
      renderer.bindShadows(objects!,maskMaps)
      if(prime)primeGroup=group(prime,[instances,...maskMaps(),...(lightmaps?[lightmaps.coords]:[])])
      resources=surfaceBindings()
      const bindings=[...resources,...probe.entries,probe.diffuse]
      geometryGroup=group(world,bindings)
      meshGroup=group(meshWorld,bindings)
      standardPass={pipeline:standard,group:group(standard,bindings)}
    }

    let post:ReturnType<typeof makePost.prepare>
    let resetPost=false
    let currentAtmosphere=atmosphere
    let packedSky=packSky(currentAtmosphere)
    function setAtmosphere(next:Atmosphere){
      currentAtmosphere=next
      packedSky=packSky(next)
      lastEnvironment=''
    }

    function draw(
      camera:Camera,
      boxes:Draw[],
      light:Lighting=daylight,
      profile:boolean,
      {geometry,blockers=[],scenery,fullDetail}:SceneGeometry,
      moving:Draw[]=[],
      settings:Presentation=defaultPresentation,
      playing=false,
      edgeTint:readonly [number,number,number,number]=[0,0,0,0],
      lights?:LocalLight[],
      origin?:V,
      transientLights?:readonly TransientLight[]
    ){
      const targets=renderer.begin(playing)
      if(!targets)return
      const {adaptive,resized,imageView,depthView,velocityView}=targets
      if(resized||resetPost){
        post=makePost.prepare(canvas.width,canvas.height,imageView,depthView,velocityView)
        resetPost=false
      }
      const gloss=graphics.reflectionIntensity
      const sunActive=light.intensity>0
      const canopyShafts=sunActive&&canopyPass&&(settings.canopyFill??0)>0&&(settings.shafts??0)>0
      const airShadows=settings.fog>0&&graphics.airShadows

      // Sort visible meshes front-to-back to maximize early-Z rejection.
      const axes=basis(camera)
      const [fx,fy,fz]=axes.front,[cx0,cy0,cz0]=camera.p
      const worldItems=boxes.slice()
      const depths=new Map<Draw,number>()
      for(const d of worldItems){
        depths.set(d,d.mesh?Math.abs((d.p[0]-cx0)*fx+(d.p[1]-cy0)*fy+(d.p[2]-cz0)*fz):-1)
      }
      worldItems.sort((a,b)=>depths.get(a)!-depths.get(b)!)
      const visible=batch(worldItems,meshes)

      const {width:w,height:h}=canvas
      const {p}=camera
      const captureOrigin=probe.count?undefined:origin
      const surroundings=probe.count&&scenery?.length?scenery:undefined
      const lens=Math.tan(camera.fov*.5)
      const farClip=camera.far??16000
      const cameraData=[
        ...p,2*lens/h,
        ...axes.right,Math.max(0,Math.min(1,settings.canopyFill??0)),
        ...axes.up,Number(!!settings.lowMist),
        ...axes.front,0,
        lens*w/h,lens,camera.near??.025,farClip,
      ]

      let scatter=canopyShafts
      function lightingEffects(uniforms:Float32Array,emitters:readonly LocalLight[]){
        let count=0
        for(let i=0;i<emitters.length&&count<4;i++){
          const l=emitters[i]
          if(l.kind!=='spot')continue
          const beam=graphics.volumetrics&&(l.scattering??0)>0&&beamInView(camera,w/h,l.p,l.direction!,l.range,l.outer!*Math.PI/180)
          if(beam)scatter=true
          if(beam||l.lens)uniforms[80+count++]=beam?i+1:-(i+1)
        }
        const contact=graphics.contact&&sunActive
        if(!contact&&!graphics.ssao)return
        if(contact)uniforms.set(uniforms.subarray(24,27),84)
        uniforms[87]=Number(graphics.ssao)
        return occlusion
      }

      const sunKey=[light.direction,light.elevation,light.intensity,light.fill].join(',')
      const environmentKey=[
        settings.skyExposure??0,settings.clouds,settings.fog,settings.distanceFog,airShadows,
        settings.shafts,settings.canopyFill??0,!!settings.lowMist,waterY,captureOrigin?.join(',')
      ].join(',')
      if(lightmaps&&(lastGeometry!==geometry||lastScenery!==scenery))lightmaps.checkScene(geometry,scenery)
      const geometryChanged=lastGeometry!==geometry||lastScenery!==scenery||lastDetail!==!!fullDetail||lastFit!==!!settings.fitShadows
      const changed=geometryChanged||lastSun!==sunKey
      const previousBuffer=objects
      if(changed){
        const backdrop=!settings.fitShadows&&scenery?.length?scenery:undefined
        const casters=backdrop?[...geometry,...backdrop]:geometry
        const bounds=sunActive?fitSun(light,casters):undefined
        const extent=bounds?Math.max(bounds.width,bounds.height,bounds.depth*.5):0
        fitted=settings.fitShadows?bounds:undefined
        if(geometryChanged){
          fixed=shadowsFor.plan(shadowsFor.casters(geometry,backdrop),fullDetail)
          boundCasters(fixed)
          needsProbe=geometry.length>0||!!terrainSurface?.water||!!surroundings
          capturePlan=batch(surroundings&&!backdrop?geometry.concat(surroundings):casters,meshes)
          boundCasters(capturePlan)
        }
        distantFit=!fitted&&extent>minRadius&&fixed.instances?bounds:undefined
      }

      const useProbe=needsProbe&&(light.fill>0||gloss>0)
      const movingCasters=shadowsFor.casters(moving)
      const atlas=locals.update(lights,fixed,movingCasters,transientLights?{transientLights}:undefined)
      const dynamic=shadowsFor.plan(sunActive||atlas.sources.length?movingCasters:[],fullDetail)
      const solid=sunActive&&!!(fixed.hasFoliage||dynamic.hasFoliage)
      const projection=renderer.projectSun(camera,light,fitted,distantFit,solid)
      const {layers,resizeDistant,radius,snap,direction,across,up,center,sunDepth}=projection
      const plans=[fixed,capturePlan,dynamic,visible]
      if(changed)cache.retain(plans)
      else cache.enforceBudget(plans)

      const persistent=fixed.instances+capturePlan.instances
      const base=persistent+dynamic.instances
      reserve(base+visible.instances)
      if((atlas.resized||resizeDistant)&&objects===previousBuffer)bindObjects()

      const currTime=performance.now()/1000
      const skyOcclusion=Number(graphics.skyOcclusion??!!terrainSurface)
      const air=currentAtmosphere

      const uniforms=new Float32Array([
        ...cameraData,
        fitted?center(across):snap(center(across)),fitted?center(up):snap(center(up)),sunDepth,fitted?.width??radius,
        ...direction,light.intensity,
        ...across,light.fill,
        ...up,+useProbe,
        ...history(camera,w,h,settings,!!resized||changed,currTime,gloss/100),
        ...edgeTint,
        Number(!!terrainSurface),waterY,air.fogStart??0,air.fogDensity??0,
        fitted?.height??radius,fitted?.depth??radius*2,settings.distanceFog??0,settings.shafts??0,
        settings.contrast??1,settings.saturation??1,2**(settings.skyExposure??0),currTime,
        0,0,0,0, // beams [80..83]
        0,0,0,0, // contact + ssao [84..87]
        air.falloff,air.extinction,air.fogQuadratic??0,skyOcclusion,
        ...air.sky,air.nearScatter,
        air.cloudEdge,air.cloudOpacity,air.beam,air.crossing,
        +canopyShafts,+graphics.groundFog,graphics.microshadowsScale/100,graphics.floor/100,
        +sunActive,layers,+solid,+airShadows,
        ...packedSky,
      ])

      const ao=lightingEffects(uniforms,atlas.emitters)
      const reuseDepth=sunActive&&fixed.triangles>500000
      const nearLayer=nearDepth.prepare(uniforms,reuseDepth,changed)
      device.queue.writeBuffer(frame,0,uniforms)

      const movingIds=new Set(moving.map(m=>m.id))
      currTransforms.clear()

      function pack(obj:Draw,index:number,slot:string|undefined,trackMotion:boolean){
        const i=index*stride
        const [px,py,pz]=obj.p,[sx,sy,sz]=obj.s
        const q=quatOf(obj)
        const mesh=obj.mesh?meshes[obj.mesh]:undefined
        const surface=surfaceFor(obj,slot)
        const stock=slot&&surface?mesh?.slotColors?.[slot]:undefined
        const coating=slot?obj.slotColors?.[slot]??stock:undefined
        const color=parseInt((coating?.color??obj.color).slice(1),16)

        data[i]=px;data[i+1]=py;data[i+2]=pz;data[i+3]=obj.layer??0
        data[i+4]=sx;data[i+5]=sy;data[i+6]=sz;data[i+7]=obj.tag??0
        data[i+8]=((color>>16)&255)/255;data[i+9]=((color>>8)&255)/255;data[i+10]=(color&255)/255
        data[i+11]=coating?.glow??obj.glow??0

        const logical=surface?registry.resolve(surface.material):-1
        const parent=surface?parents[logical]:undefined
        const variant=surface?registry.instances[logical]:undefined
        const layer=surface?registry.layers[logical]:-1
        const cutoff=surface?.alphaCutoff??parent?.alphaCutoff
        data[i+12]=cutoff?-cutoff:parent?.stochastic?1:0
        data[i+13]=surface?(surface.metricUV?parent?.macro:parent?.detailNormal)??0:0
        const calibration=parent?.calibration
        data[i+14]=calibration?.normal??1
        const repeat=surface?.repeat??parent?.metres??1
        data[i+15]=surface?.metricUV?-repeat:repeat

        if(surface){
          const scale=surface.colorScale??[1,1,1]
          for(let k=0;k<3;k++)data[i+8+k]=scale[k]*(variant?.colorScale?.[k]??1)*(calibration?.gain[k]??1)
        }
        // Textured surfaces add offsets to the map. Solid colours use absolute roughness.
        data[i+16]=surface?(surface.roughnessOffset??0)+(variant?.roughnessOffset??0)
          :coating?.roughness??obj.roughness??.62
        data[i+17]=surface?calibration?.roughness??1:coating?.metallic??obj.metallic??0
        if(obj.terrain&&!terrainSurface)throw Error('Terrain draw requires a terrain surface')
        data[i+18]=obj.terrain?-1:layer+1
        data[i+19]=coating?.vertexColor?-1:parent?.foliage==='crown'?1:parent?.foliage==='frond'?2:0

        data[i+20]=q[0];data[i+21]=q[1];data[i+22]=q[2];data[i+23]=q[3]

        const vegetation=mesh?.vegetation
        const blade=!!vegetation?.blade
        data[i+24]=vegetation?.bend??0
        data[i+25]=Number(blade)
        lightmaps?.pack(staticSource(obj),data,i+26)

        const cut=parent&&maps.coverage.get(layer)
        if(cut)data.set(cut,i+28)
        else{data[i+28]=0;data[i+29]=0;data[i+30]=0;data[i+31]=0}

        const response=(blade&&parent?.bladeResponse)||parent?.response
        data[i+32]=response?.transmission??0
        data[i+33]=Number(response?.twoSided??false)
        data[i+34]=response?.reflectivity??1
        data[i+35]=response?.minRoughness??0

        // Pack previous-frame transform for exact per-object motion vectors.
        let pp:V=obj.p,ps:V=obj.s,pq:Quat=q
        if(trackMotion){
          if(obj.prev){
            pp=obj.prev.p
            ps=obj.prev.s??obj.s
            pq=obj.prev.rotation??(obj.prev.yaw!==undefined?quatOf({yaw:obj.prev.yaw}):q)
          }else{
            const prev=prevTransforms.get(obj.id)
            if(prev){pp=prev.p;ps=prev.s;pq=prev.q}
          }
          currTransforms.set(obj.id,{p:[px,py,pz],s:[sx,sy,sz],q:[q[0],q[1],q[2],q[3]]})
        }
        data[i+36]=pp[0];data[i+37]=pp[1];data[i+38]=pp[2];data[i+39]=surface?effectPlan.offsets[logical]:0
        data[i+40]=pq[0];data[i+41]=pq[1];data[i+42]=pq[2];data[i+43]=pq[3]
        data[i+44]=ps[0];data[i+45]=ps[1];data[i+46]=ps[2];data[i+47]=0
      }

      const first=geometryChanged||objects!==previousBuffer?0:persistent
      const stream=maps.stream
      upload(first,first?[dynamic,visible]:plans)
      stream?.update()
      function upload(startIndex:number,list:Plan[]){
        let cursor=startIndex
        if(!startIndex)captureRows.clear()
        for(const plan of list)for(const b of plan.batches){
          b.standard=plan===visible&&!!b.mesh
          const capture=plan===capturePlan&&b.mesh?.revision===undefined
          if(capture&&!captureRows.has(b.slot))captureRows.set(b.slot,new Map())
          const rows=capture||plan===visible?captureRows.get(b.slot):undefined
          for(const d of b.items){
            const isVis=plan===visible
            const isMoving=movingIds.has(d.id)||!!d.prev
            const reusable=rows&&!isMoving
            const source=isVis&&reusable?rows.get(staticSource(d)):undefined
            let copied=false
            if(source!==undefined){
              // Verify transform hasn't been mutated in place since capture.
              const q=quatOf(d)
              if(data[source]===d.p[0]&&data[source+1]===d.p[1]&&data[source+2]===d.p[2]&&
                 data[source+4]===d.s[0]&&data[source+5]===d.s[1]&&data[source+6]===d.s[2]&&
                 data[source+20]===q[0]&&data[source+21]===q[1]&&data[source+22]===q[2]&&data[source+23]===q[3]){
                data.copyWithin(cursor*stride,source,source+stride)
                copied=true
              }
            }
            if(!copied){
              pack(d,cursor,b.slot,isVis)
              if(capture&&reusable)rows.set(d,cursor*stride)
            }
            if(b.standard&&data[cursor*stride+18]<=0)b.standard=false
            if(stream&&isVis){
              const layer=data[cursor*stride+18]-1
              if(layer>=0&&registry.textures[layer].fineMaps){
                const index=registry.resolve(surfaceFor(d,b.slot)!.material)
                stream.score(layer,d,camera.p,parents[index].fineMapPriority)
              }else if(d.terrain==='ground'&&terrainSurface){
                for(const {id} of terrainSurface.layers){
                  const index=registry.resolve(registry.handle(id))
                  if(parents[index].fineMaps)stream.score(registry.layers[index],d,camera.p,parents[index].fineMapPriority)
                }
              }
            }
            cursor++
          }
        }
        if(cursor>startIndex)device.queue.writeBuffer(objects!,startIndex*stride*4,data,startIndex*stride,(cursor-startIndex)*stride)
      }
      // Swap previous/current transform maps for next frame.
      const tmp=prevTransforms;prevTransforms=currTransforms;currTransforms=tmp

      const encoder=device.createCommandEncoder()
      const start=cache.deform(encoder,plans,timer?.begin(profile||playing||adaptive))
      const baked=probes.update(encoder,geometry,blockers,light,changed,start,p,fullDetail)
      const shadowStart=cache.submittedTriangles
      const cascadeInputs={encoder,dynamic,offset:0,movingOffset:persistent}

      let pendingStart=baked?undefined:start
      const takeStart=()=>{const s=pendingStart;pendingStart=undefined;return s}

      const shadows=renderer.shadows(cascadeInputs,fixed,takeStart)
      if(sunActive){
        shadows.nearShadows(projection,nearLayer,uniforms,changed)
        shadows.landscape(projection,uniforms,reuseDepth,changed,canopyShafts,objects!,maskMaps)
      }else renderer.middleDepth.prepare(uniforms,false,false)
      stats.sunShadowTriangles=cache.submittedTriangles-shadowStart
      shadows.local(atlas,objects!,maskMaps,currTime)
      stats.shadowCalls=shadows.calls
      stats.shadowTriangles=cache.submittedTriangles-shadowStart

      const recapture=changed||atlas.probeChanged||lastEnvironment!==environmentKey
      lastEnvironment=environmentKey
      if(recapture&&useProbe)lighting.capture(encoder,uniforms,origin??p,capturePlan,fixed.instances,resources)
      renderer.draw(encoder,{visible,first:base,geometryGroup,meshGroup,standard:standardPass,primeGroup,
        background:{pipeline:sky,group:skyGroup},timestampWrites:takeStart()})
      ao?.(encoder,imageView,depthView)
      renderer.present(encoder,post,scatter,settings.bloom,settings.adaptation)
      lastGeometry=geometry;lastScenery=scenery;lastDetail=!!fullDetail;lastFit=!!settings.fitShadows
      lastSun=sunKey
    }

    function updateTerrain(field:TerrainSurface['field'],blend:Blend){
      ground.update(field,blend)
      lastEnvironment=''
    }

    function getMemory():MemoryStats{
      const materials=maps.textureBytes+(effectBuffer?.bytes??0)
      const geometry=cache.bytes+(objects?.size??0)
      const renderTargets=renderer.renderTargetBytes+makePost.bytes
      const shadowMem=renderer.shadowBytes+locals.shadowBytes
      const lighting=(lightmaps?.bytes??0)+probes.bytes+probe.bytes+locals.bufferBytes+ground.bytes+frameBytes*3+renderer.faceCount*frameBytes
      return Object.freeze({
        materials,
        geometry,
        renderTargets,
        shadows:shadowMem,
        lighting,
        total:materials+geometry+renderTargets+shadowMem+lighting
      })
    }

    return {
      adapterInfo:renderer.adapterInfo,
      samples,
      get compressedMaterials(){return maps.compressed},
      inspectMaterials:()=>inspectMaterials(registry,maps,mapOptions),
      get materialBaseSize(){return maps.baseSize},
      get materialFineSize(){return maps.fineSize},
      get fineMapStats(){return maps.stream?.stats(layer=>registry.textures[layer].id)},
      get materialTextureBytes(){return maps.textureBytes},
      get memory(){return getMemory()},
      draw,
      stats,
      setDynamicResolution,
      supportsDynamicResolution,
      setReflectionLayout,
      setAtmosphere,
      material:(id:string)=>registry.handle(id),
      get materialTextureSets(){return registry.textures.length},
      prepareMaterials,
      updateTerrain,
      waterLevel(level:number){waterY=level},
      get gpuSample(){return timer?.serial},
      get gpuMs(){return timer?.milliseconds},
      dispose(){
        objects?.destroy()
        lighting.dispose()
        effectBuffer?.dispose()
        lightmaps?.dispose()
        ground.dispose();maps.dispose()
        renderer.dispose()
      }
    }
  })
}
