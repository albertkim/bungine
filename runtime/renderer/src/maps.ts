import {fineMapStream} from './fineMaps'
import type {MaterialRegistry} from './materialRegistry'
import type {Material} from './materials'
import type {MaterialResolution} from './graphics'
import {compressMipChain,compressedTextureBytes} from './compress'
import {buildMips,sampledMap} from './mips'
import {prepareRelief} from './relief'

export type TextureLayer=Pick<Material,'maps'|'textureRevision'|'alphaCutoff'|'fineMaps'|'detailMetres'> & {
  /** Preserve authored alpha instead of generating relief. */
  preserveAlpha?:boolean
  /** Supply linear ORM data instead of fetching a set of scans. */
  linearOrm?:()=>Uint8Array<ArrayBuffer>
}

export type MaterialMapOptions={
  compression:'auto'|'none'
  maxMaterialSize:MaterialResolution
  budgetBytes:number
  fineMapSlots?:number
}

// Match the full-resolution cutout area at four points in the mip chain.
function cutoutLevels(bitmap:ImageBitmap,cut:number){
  const n=bitmap.width,ctx=new OffscreenCanvas(n,n).getContext('2d',{willReadFrequently:true})!
  ctx.drawImage(bitmap,0,0)
  const pixels=ctx.getImageData(0,0,n,n).data,alpha=new Uint8Array(n*n)
  let covered=0
  for(let i=0;i<alpha.length;i++){
    alpha[i]=pixels[4*i+2]
    if(alpha[i]>=255*cut)covered++
  }
  const result=new Float32Array(4)
  for(let level=1;level<=6;level++){
    const w=n>>level,hist=new Uint32Array(256)
    for(let y=0;y<w;y++)for(let x=0;x<w;x++){
      const i=y*4*w+2*x
      const value=(alpha[i]+alpha[i+1]+alpha[i+2*w]+alpha[i+2*w+1]+2)>>2
      alpha[y*w+x]=value;hist[value]++
    }
    if(level===1||level===3)continue
    const goal=covered*w*w/(n*n)
    let total=0,j=255
    while(j>0&&total+hist[j]<goal)total+=hist[j--]
    result[level===2?0:level-3]=Math.max(.04,(j+(goal-total<hist[j]*.5?1:0))/255)
  }
  return result
}

function estimateBytes(baseLayers:number,baseSize:number,fineSlices:number,fineSize:number,compressed:boolean){
  const bpp=compressed?1:4
  const mipFactor=(mips:number)=>{let f=0;for(let i=0;i<mips;i++)f+=1/(4**i);return f}
  const baseMips=baseSize>1?1+Math.log2(baseSize):1
  const fineMips=fineSize===4096?3:fineSize===2048?2:0
  const baseMem=3*baseLayers*baseSize*baseSize*bpp*mipFactor(baseMips)
  const fineMem=fineSlices&&fineMips?2*fineSlices*fineSize*fineSize*bpp*mipFactor(fineMips):0
  return baseMem+fineMem
}

// Plan base & fine texture array dimensions so material VRAM respects budgetBytes & maxMaterialSize.
function planBudget(parents:readonly TextureLayer[],tiledCount:number,compressed:boolean,options:MaterialMapOptions){
  const slots=options.fineMapSlots??0
  if(!Number.isSafeInteger(slots)||slots<0)throw Error('Invalid fine map slot limit')
  const baseLayers=parents.length+tiledCount
  if(!baseLayers)return {baseSize:1,fineSize:0,useFine:false}
  const maxSize=options.maxMaterialSize
  const details=parents.filter(m=>m.fineMaps)
  let baseSize=Math.min(1024,maxSize)
  let fineSize=details.length&&maxSize>=2048?(details.some(m=>m.fineMaps===true)&&maxSize>=4096?4096:2048):0

  const mixedTier=slots>0&&fineSize===4096&&details.some(m=>m.fineMaps===2048)
  const wantedSlots=Math.min(slots,details.length)
  if(slots){
    // Each streamed pair owns a whole slice. Mixed palettes share the smaller tier.
    if(mixedTier)fineSize=2048
    const free=options.budgetBytes-estimateBytes(baseLayers,baseSize,0,0,compressed)
    while(fineSize){
      const bytes=estimateBytes(0,1,1,fineSize,compressed)
      const staging=estimateBytes(0,1,1,fineSize,false)*stripeHeight(fineSize)/fineSize
      const capacity=Math.min(wantedSlots,Math.floor((free-staging)/bytes))
      if(capacity>0)return {baseSize,fineSize,useFine:true,capacity,mixedTier,wantedSlots}
      fineSize=fineSize===4096?2048:0
    }
  }

  const fineSliceCount=(fSize:number)=>{
    if(!fSize||!details.length)return 0
    const full=details.filter(m=>fSize===2048||m.fineMaps===true)
    const packed=details.length-full.length
    return full.length+Math.ceil(packed/4)
  }

  while(fineSize>0&&estimateBytes(baseLayers,baseSize,fineSliceCount(fineSize),fineSize,compressed)>options.budgetBytes){
    fineSize=fineSize===4096?2048:0
  }
  if(baseSize>512&&estimateBytes(baseLayers,baseSize,0,0,compressed)>options.budgetBytes){
    baseSize=512
  }
  return {baseSize,fineSize,useFine:fineSize>0,mixedTier,wantedSlots}
}

// Filter procedural linear channels just like the first mip level, preserving
// the original seed and phase even when the budget drops to the 512 tier.
function linearPixels(source:Uint8Array<ArrayBuffer>,size:number){
  if(source.byteLength===size*size*4)return source
  if(source.byteLength!==size*size*16)throw Error('Incorrect linear texture size')
  const pixels=new Uint8Array(size*size*4)
  const stride=8*size
  for(let y=0;y<size;y++)for(let x=0;x<size;x++){
    const dest=4*(y*size+x)
    for(let c=0;c<4;c++){
      const i=y*2*stride+x*8+c
      pixels[dest+c]=(source[i]+source[i+4]+source[i+stride]+source[i+stride+4]+2)>>2
    }
  }
  return pixels
}

async function fetchBitmap(url:string,targetWidth:number,revision?:number,signal?:AbortSignal){
  const response=await fetch(url,{signal,cache:revision===undefined?'default':'reload'})
  if(!response.ok)throw Error('Missing texture '+url)
  const blob=await response.blob()
  const bitmap=await createImageBitmap(blob,{colorSpaceConversion:'none',premultiplyAlpha:'none'})
  if(bitmap.width===targetWidth&&bitmap.height===targetWidth)return bitmap
  // Downscale cleanly when memory budget or maxMaterialSize requests a smaller tier.
  if(bitmap.width>targetWidth&&bitmap.width===bitmap.height){
    bitmap.close()
    return createImageBitmap(blob,{
      colorSpaceConversion:'none',
      premultiplyAlpha:'none',
      resizeWidth:targetWidth,
      resizeHeight:targetWidth,
      resizeQuality:'high'
    })
  }
  bitmap.close()
  throw Error(`Expected ${targetWidth}x${targetWidth} texture at ${url}`)
}

// An upload must finish using staging textures before failure cleanup destroys them.
async function drain<T>(jobs:Promise<T>[],release?:(value:T)=>void){
  const results=await Promise.allSettled(jobs)
  const failure=results.find(r=>r.status==='rejected')
  if(failure){
    if(release)for(const r of results)if(r.status==='fulfilled')release(r.value)
    throw failure.reason
  }
  return results.map(r=>(r as PromiseFulfilledResult<T>).value)
}
const decodeSet=(jobs:Promise<ImageBitmap>[])=>drain(jobs,b=>b.close())

async function mapPool<T>(items:readonly T[],concurrency:number,fn:(item:T,index:number)=>Promise<void>){
  let next=0
  async function worker(){
    try{
      while(next<items.length){
        const i=next++
        await fn(items[i],i)
      }
    }catch(error){
      next=items.length
      throw error
    }
  }
  await drain(Array.from({length:Math.min(concurrency,items.length)},worker))
}

// Keep each frame's upload and compression to at most 256K texels per channel.
const stripeHeight=(size:number)=>262144/size

export type MaterialMapsResult={
  plan:ReturnType<typeof planBudget>
  stream?:ReturnType<typeof fineMapStream>
  entries:GPUBindGroupEntry[]
  coverage:Map<number,Float32Array>
  textureBytes:number
  compressed:boolean
  baseSize:number
  fineSize:number
  dispose:()=>void
}

// Allocate one texture array layer per unique material. Uses GPU BC7/BC5 block
// compression when available (4x lower VRAM and bandwidth), with single-layer
// staging so peak memory stays bounded even for large palettes.
export async function materialMaps(
  device:GPUDevice,
  parents:readonly TextureLayer[],
  options:MaterialMapOptions={compression:'auto',maxMaterialSize:4096,budgetBytes:256*1048576}
):Promise<MaterialMapsResult>{
  const useBC=options.compression==='auto'&&device.features.has('texture-compression-bc')&&parents.length>0
  const tiled=parents.flatMap((m,i)=>m.detailMetres?[i]:[])
  const plan=planBudget(parents,tiled.length,useBC,options)
  const {baseSize,fineSize,useFine,capacity=0}=plan
  const totalBaseLayers=Math.max(1,parents.length+tiled.length)
  const levels=baseSize>1?1+Math.log2(baseSize):1
  const coverage=new Map<number,Float32Array>()
  const channels=['albedo','normal','orm'] as const

  const details=useFine&&!capacity?parents.filter(m=>m.fineMaps):[]
  const full=details.filter(m=>fineSize===2048||m.fineMaps===true)
  const packed=details.filter(m=>!full.includes(m))
  const fineSlices=capacity||full.length+Math.ceil(packed.length/4)
  const fineMips=fineSize===4096?3:fineSize===2048?2:1

  // When compressed, normal maps use BC5 (RG) unless packed 4-channel detail tiles are present.
  const normalFormat:GPUTextureFormat=useBC?(tiled.length?'bc7-rgba-unorm':'bc5-rg-unorm'):'rgba8unorm'
  const albedoFormat:GPUTextureFormat=useBC?'bc7-rgba-unorm-srgb':'rgba8unorm'
  const ormFormat:GPUTextureFormat=useBC?'bc7-rgba-unorm':'rgba8unorm'

  const baseUsage=useBC
    ?GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.COPY_DST
    :GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.COPY_DST|GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.STORAGE_BINDING

  const maps:GPUTexture[]=[
    device.createTexture({
      label:'albedo',size:[baseSize,baseSize,totalBaseLayers],mipLevelCount:levels,
      format:albedoFormat,viewFormats:useBC?[]:['rgba8unorm-srgb'],usage:baseUsage
    }),
    device.createTexture({
      label:'normal',size:[baseSize,baseSize,totalBaseLayers],mipLevelCount:levels,
      format:normalFormat,usage:baseUsage
    }),
    device.createTexture({
      label:'orm',size:[baseSize,baseSize,totalBaseLayers],mipLevelCount:levels,
      format:ormFormat,usage:baseUsage
    }),
  ]

  const fine:GPUTexture[]=fineSlices?[
    device.createTexture({
      label:'albedo-detail',size:[fineSize,fineSize,fineSlices],mipLevelCount:fineMips,
      format:useBC?'bc7-rgba-unorm-srgb':'rgba8unorm',viewFormats:useBC?[]:['rgba8unorm-srgb'],usage:baseUsage
    }),
    device.createTexture({
      label:'normal-detail',size:[fineSize,fineSize,fineSlices],mipLevelCount:fineMips,
      format:useBC?'bc5-rg-unorm':'rgba8unorm',usage:baseUsage
    }),
  ]:[]

  const lookup=new Int32Array(3*Math.max(1,parents.length)).fill(-1)
  const scales=new Float32Array(lookup.buffer)
  const table=device.createBuffer({label:'Surface layer indices',size:lookup.byteLength,usage:GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_DST})

  let stream:MaterialMapsResult['stream']
  let stripes:GPUTexture[]=[]
  const dispose=()=>{
    stream?.dispose()
    for(const map of [...maps,...fine,...stripes])map.destroy()
    table.destroy()
  }

  const stagingUsage=GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.COPY_DST|GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.STORAGE_BINDING
  const stageAtlas=(size:number,count:number,mips:number,height=size)=>Array.from({length:count},(_,i)=>device.createTexture({
    label:'material-stage-'+i,size:[size,height,1],mipLevelCount:mips,
    format:'rgba8unorm',viewFormats:i===0?['rgba8unorm-srgb']:[],usage:height===size?stagingUsage:stagingUsage|GPUTextureUsage.COPY_SRC
  }))

  let baseStage:GPUTexture[]=[]
  let fineStage:GPUTexture[]=[]
  try{
    if(parents.length){
      if(useBC)baseStage=stageAtlas(baseSize,3,levels)

      // Fetch & decode bitmaps with bounded concurrency; serialize shared staging-texture GPU work.
      let stageLock=Promise.resolve()
      await mapPool(parents,4,async(parent,layer)=>{
        if(parent.linearOrm){
          const pixels=linearPixels(parent.linearOrm(),baseSize)
          const upload=()=>device.queue.writeTexture({texture:useBC?baseStage[2]:maps[2],origin:[0,0,useBC?0:layer]},pixels,{bytesPerRow:baseSize*4},[baseSize,baseSize])
          if(!useBC)upload()
          else{
            const task=stageLock.then(async()=>{
              upload()
              await buildMips(device,baseStage,[false],[true])
              await compressMipChain(device,baseStage[2],maps[2],layer,'bc7','orm')
            })
            stageLock=task.catch(()=>{})
            await task
          }
          return
        }
        if(!parent.maps)return
        const bitmaps=await decodeSet(channels.map(ch=>fetchBitmap(`${parent.maps}/${ch}.webp`,baseSize,parent.textureRevision)))
        try{
          if(parent.alphaCutoff)coverage.set(layer,cutoutLevels(bitmaps[2],parent.alphaCutoff))
          if(useBC){
            const task=stageLock.then(async()=>{
              for(let k=0;k<3;k++){
                device.queue.copyExternalImageToTexture({source:bitmaps[k]},{texture:baseStage[k],origin:[0,0,0]},[baseSize,baseSize])
              }
              if(!parent.alphaCutoff&&!parent.preserveAlpha){
                await prepareRelief(device,baseStage[1],baseStage[2],[false])
              }
              await buildMips(device,baseStage,[!!parent.alphaCutoff],[false])
              await drain([
                compressMipChain(device,baseStage[0],maps[0],layer,'bc7','color'),
                compressMipChain(device,baseStage[1],maps[1],layer,tiled.length?'bc7':'bc5','orm'),
                compressMipChain(device,baseStage[2],maps[2],layer,'bc7',parent.alphaCutoff?'cutout':'orm')
              ])
            })
            stageLock=task.catch(()=>{})
            await task
          }else{
            for(let k=0;k<3;k++){
              device.queue.copyExternalImageToTexture({source:bitmaps[k]},{texture:maps[k],origin:[0,0,layer]},[baseSize,baseSize])
            }
          }
        }finally{
          for(const b of bitmaps)b.close()
        }
      })

      // Upload optional packed detail tiles.
      for(const [i,source] of tiled.entries()){
        const layer=parents.length+i
        lookup[3*source+1]=layer
        scales[3*source+2]=1/parents[source].detailMetres!
        const bitmaps=await decodeSet(['detail-mask','detail-normals','detail-finish'].map(name=>fetchBitmap(`${parents[source].maps}/${name}.webp`,baseSize,parents[source].textureRevision)))
        try{
          if(useBC){
            for(let k=0;k<3;k++)device.queue.copyExternalImageToTexture({source:bitmaps[k]},{texture:baseStage[k],origin:[0,0,0]},[baseSize,baseSize])
            await buildMips(device,baseStage,[false],[true])
            await drain([
              compressMipChain(device,baseStage[0],maps[0],layer,'bc7','orm'),
              compressMipChain(device,baseStage[1],maps[1],layer,'bc7','orm'),
              compressMipChain(device,baseStage[2],maps[2],layer,'bc7','orm')
            ])
          }else{
            for(let k=0;k<3;k++)device.queue.copyExternalImageToTexture({source:bitmaps[k]},{texture:maps[k],origin:[0,0,layer]},[baseSize,baseSize])
          }
        }finally{
          for(const b of bitmaps)b.close()
        }
      }

      if(!useBC){
        const masked=[...parents.map(m=>!!m.alphaCutoff),...tiled.map(()=>false)]
        const linear=[...parents.map(m=>!!m.linearOrm),...tiled.map(()=>true)]
        await prepareRelief(device,maps[1],maps[2],parents.map(m=>!!m.alphaCutoff||!!m.preserveAlpha||!!m.linearOrm))
        await buildMips(device,maps,masked,linear)
      }

      // Upload high-res detail maps (one slice at a time when compressing to keep peak VRAM low).
      if(fineSlices&&!capacity){
        if(useBC)fineStage=stageAtlas(fineSize,2,fineMips)
        for(const [slice,parent] of full.entries()){
          const layer=parents.indexOf(parent)
          lookup[3*layer]=slice
          const suffix=parent.fineMaps===2048?'-2k':'-4k'
          const bitmaps=await decodeSet([0,1].map(k=>fetchBitmap(`${parent.maps}/${channels[k]}${suffix}.webp`,fineSize,parent.textureRevision)))
          try{
            const targets=useBC?fineStage:fine
            const dstLayer=useBC?0:slice
            for(let k=0;k<2;k++){
              device.queue.copyExternalImageToTexture({source:bitmaps[k]},{texture:targets[k],origin:[0,0,dstLayer]},[fineSize,fineSize])
            }
            if(useBC){
              await buildMips(device,fineStage,[])
              await drain([
                compressMipChain(device,fineStage[0],fine[0],slice,'bc7','color'),
                compressMipChain(device,fineStage[1],fine[1],slice,'bc5','color')
              ])
            }
          }finally{
            for(const b of bitmaps)b.close()
          }
        }
        // Pack up to four 2K scans into each spare 4K slice.
        const packedSlices=Math.ceil(packed.length/4)
        for(let s=0;s<packedSlices;s++){
          const slice=full.length+s
          const group=packed.slice(s*4,s*4+4)
          const targets=useBC?fineStage:fine
          const dstLayer=useBC?0:slice
          for(const [q,parent] of group.entries()){
            const layer=parents.indexOf(parent)
            lookup[3*layer]=-2-(slice*4+q)
            const ox=(q%2)*2048,oy=((q>>1)%2)*2048
            const bitmaps=await decodeSet([0,1].map(k=>fetchBitmap(`${parent.maps}/${channels[k]}-2k.webp`,2048,parent.textureRevision)))
            try{
              for(let k=0;k<2;k++){
                device.queue.copyExternalImageToTexture({source:bitmaps[k]},{texture:targets[k],origin:[ox,oy,dstLayer]},[2048,2048])
              }
            }finally{
              for(const b of bitmaps)b.close()
            }
          }
          if(useBC){
            await buildMips(device,fineStage,[])
            await drain([
              compressMipChain(device,fineStage[0],fine[0],slice,'bc7','color'),
              compressMipChain(device,fineStage[1],fine[1],slice,'bc5','color')
            ])
          }
        }
        if(!useBC)await buildMips(device,fine,[])
      }
    }
    device.queue.writeBuffer(table,0,lookup)
    if(capacity){
      const height=stripeHeight(fineSize)
      stripes=stageAtlas(fineSize,2,fineMips,height)
      const bytes=stripes.reduce((sum,t)=>sum+compressedTextureBytes(t),0)
      stream=fineMapStream(capacity,bytes,async(layer,slice,nextFrame,signal)=>{
        const parent=parents[layer],suffix=parent.fineMaps===2048?'-2k':'-4k'
        const bitmaps=await decodeSet([0,1].map(k=>fetchBitmap(
          `${parent.maps}/${channels[k]}${suffix}.webp`,fineSize,parent.textureRevision,signal)))
        try{
          for(let y=0;y<fineSize;y+=height){
            await nextFrame()
            for(const [k,source] of bitmaps.entries()){
              device.queue.copyExternalImageToTexture({source,origin:[0,y]},{texture:stripes[k]},[fineSize,height])
            }
            await buildMips(device,stripes,[],[],signal)
            signal.throwIfAborted()
            if(useBC){
              await drain([
                compressMipChain(device,stripes[0],fine[0],slice,'bc7','color',y),
                compressMipChain(device,stripes[1],fine[1],slice,'bc5','color',y)
              ])
            }else{
              const encoder=device.createCommandEncoder()
              for(let mip=0;mip<fineMips;mip++)for(let k=0;k<2;k++){
                encoder.copyTextureToTexture({texture:stripes[k],mipLevel:mip},
                  {texture:fine[k],mipLevel:mip,origin:[0,y>>mip,slice]},[fineSize>>mip,height>>mip])
              }
              device.queue.submit([encoder.finish()])
            }
          }
        }finally{
          for(const bitmap of bitmaps)bitmap.close()
        }
      },(layer,value)=>{
        lookup[3*layer]=value
        device.queue.writeBuffer(table,12*layer,lookup,3*layer,1)
      })
    }
  }catch(error){
    dispose()
    throw error
  }finally{
    for(const t of [...baseStage,...fineStage])t.destroy()
  }

  const viewOf=(map:GPUTexture,channel:number)=>useBC
    ?map.createView({dimension:'2d-array',usage:GPUTextureUsage.TEXTURE_BINDING})
    :sampledMap(map,channel)

  const entries:GPUBindGroupEntry[]=maps.map((map,i)=>({binding:17+i,resource:viewOf(map,i)}))
  for(let i=0;i<2;i++)entries.push({binding:36+i,resource:viewOf(fine[i]??maps[i],i)})
  entries.push({binding:39,resource:{buffer:table}})
  entries.push({binding:20,resource:device.createSampler({
    addressModeU:'repeat',addressModeV:'repeat',
    minFilter:'linear',magFilter:'linear',mipmapFilter:'linear',maxAnisotropy:4
  })})

  const textureBytes=[...maps,...fine,...stripes].reduce((bytes,tex)=>bytes+compressedTextureBytes(tex),0)+lookup.byteLength
  return {plan,entries,dispose,coverage,textureBytes,compressed:useBC,baseSize,fineSize,stream}
}

/** Texture availability, independent of per-pixel mip selection and shader blending. */
export function inspectMaterials(registry:MaterialRegistry,maps:MaterialMapsResult,options:MaterialMapOptions){
  const {baseSize,fineSize,mixedTier,wantedSlots=0,capacity=0}=maps.plan
  const {maxMaterialSize,fineMapSlots=0}=options
  const materials=registry.materials.map((m,i)=>{
    const layer=registry.layers[i],requested=m.fineMaps===true?4096:m.fineMaps||1024
    const allocated=m.fineMaps&&fineSize?Math.min(requested,fineSize):baseSize
    const reasons:string[]=[]
    if(requested>maxMaterialSize)reasons.push('max-material-size')
    if(mixedTier&&requested===4096)reasons.push('mixed-streaming-tier')
    if(allocated<Math.min(requested,maxMaterialSize,mixedTier?2048:4096))reasons.push('material-budget')
    const fine=allocated>baseSize
    const {state,fade}=fine&&maps.stream?maps.stream.inspect(layer):
      {state:fine?'eager':'base-only',fade:fine?1:0}
    if(fine&&maps.stream&&m.fineMapPriority===0)reasons.push('priority-zero')
    if(state==='failed')reasons.push('stream-failed')
    return {id:m.id,base:registry.instances[i]?.base,layer,requested,allocated,
      resident:state==='resident'||state==='eager'||state==='fading'?allocated:baseSize,
      packed:fine&&allocated<fineSize,state,fade,reasons}
  })
  return {baseSize,fineSliceSize:fineSize,compressed:maps.compressed,textureBytes:maps.textureBytes,
    requestedSlots:fineMapSlots,capacity,slotsBudgetLimited:capacity<wantedSlots&&maxMaterialSize>=2048,materials}
}
