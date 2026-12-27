import type {V} from './api'

export type ReflectionPortal={a:string,b:string,min:V,max:V}
export type ReflectionLayout={
  signature:string
  probes:{space:string,p:V,min:V,max:V,outdoor:boolean}[]
  portals:ReflectionPortal[]
}

export const maxReflectionProbes=8
export const maxPortals=8
// Frame uniform size (matches Frame struct in world.wgsl: 34 vec4f = 544 bytes)
export const frameBytes=34*16

const faces=[
  [0,0,1, 0,1,0, 1,0,0],[0,0,-1, 0,1,0, -1,0,0],
  [1,0,0, 0,0,1, 0,1,0],[1,0,0, 0,0,-1, 0,-1,0],
  [1,0,0, 0,1,0, 0,0,-1],[-1,0,0, 0,1,0, 0,0,1]
]

const filter=`
@group(0) @binding(0) var src:texture_2d_array<f32>;
@group(0) @binding(1) var dst:texture_storage_2d_array<rgba16float,write>;
@compute @workgroup_size(8,8,1) fn reduceCube(@builtin(global_invocation_id) i:vec3u){
  if(any(i.xy>=textureDimensions(dst))){return;}
  let p=vec2i(i.xy)*2;
  let f=i32(i.z);
  textureStore(dst,vec2i(i.xy),f,.25*(textureLoad(src,p,f,0)+textureLoad(src,p+vec2i(1,0),f,0)+
    textureLoad(src,p+vec2i(0,1),f,0)+textureLoad(src,p+vec2i(1,1),f,0)));
}`

const diffuseFilter=`
@group(0) @binding(0) var scene:texture_cube<f32>;
@group(0) @binding(1) var linearSampler:sampler;
@group(0) @binding(2) var result:texture_storage_2d_array<rgba16float,write>;
@compute @workgroup_size(8,8,1)
fn integrate(@builtin(global_invocation_id) id:vec3u){
  let uv=2.*(vec2f(id.xy)+.5)/vec2f(textureDimensions(result))-1.;
  let u=uv.x;
  let v=uv.y;
  let n=normalize(array<vec3f,6>(vec3f(1.,-v,-u),vec3f(-1.,-v,u),
    vec3f(u,1.,v),vec3f(u,-1.,-v),vec3f(u,-v,1.),vec3f(-u,-v,-1.))[id.z]);
  var sum=vec3f(0.);
  var weight=0.;
  for(var i=0;i<256;i++){
    let y=(f32(i)+.5)/128.-1.;
    let r=sqrt(1.-y*y);
    let angle=2.39996323*f32(i);
    let dir=vec3f(r*cos(angle),y,r*sin(angle));
    let w=max(0.,dot(n,dir));
    let light=textureSampleLevel(scene,linearSampler,dir,3.).rgb;
    sum+=light*w;
    weight+=w;
  }
  textureStore(result,vec2i(id.xy),i32(id.z),vec4f(sum/weight,1.));
}`

export function colorAttachment(surface:GPUTextureView|undefined,target:GPUTextureView):GPURenderPassColorAttachment{
  return surface?{view:surface,resolveTarget:target,loadOp:'clear',storeOp:'discard'}
                :{view:target,loadOp:'clear',storeOp:'store'}
}

function mipBytes(width:number,height:number,layers:number,mips:number,bpp:number){
  let total=0
  for(let m=0;m<mips;m++)total+=Math.max(1,width>>m)*Math.max(1,height>>m)*layers*bpp
  return total
}

export function reflectionProbe(device:GPUDevice,samples:number,motionVectors=true,uniformBytes=frameBytes){
  const size=128,count=7
  const empty=device.createTexture({format:'rgba16float',size:[1,1,6],usage:GPUTextureUsage.TEXTURE_BINDING})
  const sampler=device.createSampler({minFilter:'linear',magFilter:'linear',mipmapFilter:'linear'})
  const metadata=new Float32Array(4+maxReflectionProbes*12+maxPortals*8)
  const layoutBuffer=device.createBuffer({label:'Reflection layout',size:metadata.byteLength,usage:GPUBufferUsage.UNIFORM|GPUBufferUsage.COPY_DST})
  const integrate=device.createComputePipeline({layout:'auto',compute:{module:device.createShaderModule({code:diffuseFilter}),entryPoint:'integrate'}})
  const pipeline=device.createComputePipeline({layout:'auto',compute:{module:device.createShaderModule({code:filter}),entryPoint:'reduceCube'}})
  const attachment=(format:GPUTextureFormat)=>device.createTexture({format,size:[size,size],sampleCount:samples,usage:GPUTextureUsage.RENDER_ATTACHMENT})
  const color=samples===1?undefined:attachment('rgba16float')
  const depth=attachment('depth32float')
  // Scratch velocity attachment matching main MRT layout (discarded after capture).
  const velocityScratch=motionVectors?attachment('rg16float'):undefined
  const velocityView=velocityScratch?.createView()
  const surface=color?.createView(),z=depth.createView()

  let capacity=0
  let cube:GPUTexture|undefined,diffuse:GPUTexture|undefined
  let integrations:GPUBindGroup[]=[],groups:GPUBindGroup[]=[],targets:GPUTextureView[]=[]
  const buffers:GPUBuffer[]=[]
  let layout:ReflectionLayout|undefined

  function allocate(probeCount:number){
    const needed=Math.max(1,probeCount)
    if(needed===capacity&&cube&&diffuse)return false
    cube?.destroy();diffuse?.destroy()
    capacity=needed
    const layers=capacity*6
    cube=device.createTexture({label:'Local environment',format:'rgba16float',size:[size,size,layers],mipLevelCount:count,
      usage:GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.STORAGE_BINDING})
    diffuse=device.createTexture({label:'Diffuse environment',format:'rgba16float',size:[8,8,layers],
      usage:GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.STORAGE_BINDING})
    integrations=Array.from({length:capacity},(_,i)=>{
      const slice={baseArrayLayer:i*6,arrayLayerCount:6}
      return device.createBindGroup({layout:integrate.getBindGroupLayout(0),entries:[
        {binding:0,resource:cube!.createView({...slice,dimension:'cube'})},{binding:1,resource:sampler},
        {binding:2,resource:diffuse!.createView({...slice,dimension:'2d-array'})}
      ]})
    })
    const levels=Array.from({length:count},(_,i)=>cube!.createView({dimension:'2d-array',baseMipLevel:i,mipLevelCount:1}))
    groups=levels.slice(1).map((view,i)=>device.createBindGroup({layout:pipeline.getBindGroupLayout(0),
      entries:[{binding:0,resource:levels[i]},{binding:1,resource:view}]}))
    targets=Array.from({length:layers},(_,i)=>cube!.createView({baseArrayLayer:i,arrayLayerCount:1,dimension:'2d',mipLevelCount:1}))
    return true
  }
  allocate(1)

  function configure(next?:ReflectionLayout){
    if(next?.signature===layout?.signature)return {changed:false,resized:false}
    metadata.fill(0)
    let resized=false
    if(next){
      const {probes,portals}=next
      if(probes.length>maxReflectionProbes||portals.length>maxPortals)throw Error('Reflection layout exceeds shader capacity')
      resized=allocate(probes.length)
      metadata.set([probes.length,portals.length])
      const spaces=[...new Set(probes.map(probe=>probe.space))]
      const index=(space:string)=>spaces.indexOf(space)+1
      probes.forEach(({p,min,max,space,outdoor},i)=>metadata.set([...p,index(space),...min,+outdoor,...max,0],4+i*12))
      portals.forEach(({a,b,min,max},i)=>metadata.set([...min,index(a),...max,index(b)],4+maxReflectionProbes*12+i*8))
    }else{
      resized=allocate(1)
    }
    device.queue.writeBuffer(layoutBuffer,0,metadata)
    layout=next
    return {changed:true,resized}
  }

  function makeEntries(source:GPUTexture){
    return [
      {binding:25,resource:source.createView({dimension:'cube-array'})},
      {binding:26,resource:sampler},
      {binding:49,resource:{buffer:layoutBuffer}}
    ]
  }

  function capture(encoder:GPUCommandEncoder,frame:Float32Array,origin:number[],render:(pass:GPURenderPassEncoder,buffer:GPUBuffer,position:number[],face:number)=>void){
    const data=frame.slice()
    data[3]=2/size;data[16]=data[17]=1;data[35]=-1 // capture pass, omit recursive reflections
    data.fill(0,40,44) // no TAA jitter during probe capture
    const total=layout?.probes.length||1
    for(let i=0;i<total*6;i++){
      const axes=faces[i%6]
      const position=layout?.probes[Math.floor(i/6)]?.p??origin
      data.set(position,0)
      buffers[i]??=device.createBuffer({size:uniformBytes,usage:GPUBufferUsage.UNIFORM|GPUBufferUsage.COPY_DST})
      for(let k=0;k<3;k++)data.set(axes.slice(k*3,k*3+3),4+k*4)
      device.queue.writeBuffer(buffers[i],0,data)
      const pass=encoder.beginRenderPass({
        colorAttachments:[
          colorAttachment(surface,targets[i]),
          ...velocityView?[{view:velocityView,loadOp:'clear' as const,storeOp:'discard' as const}]:[]
        ],
        depthStencilAttachment:{view:z,depthClearValue:0,depthLoadOp:'clear',depthStoreOp:'discard'}
      })
      const axis=axes.findIndex((v,j)=>j>=6&&v!==0)
      render(pass,buffers[i],position,axis-6+(axes[axis]<0?3:0))
      pass.end()
    }
    const reduce=encoder.beginComputePass()
    reduce.setPipeline(pipeline)
    groups.forEach((group,i)=>{
      const n=Math.ceil((size>>(i+1))/8)
      reduce.setBindGroup(0,group);reduce.dispatchWorkgroups(n,n,total*6)
    })
    reduce.setPipeline(integrate)
    for(let i=0;i<total;i++){
      reduce.setBindGroup(0,integrations[i])
      reduce.dispatchWorkgroups(1,1,6)
    }
    reduce.end()
  }

  const emptyEntries=[...makeEntries(empty),{binding:32,resource:empty.createView({dimension:'cube-array'})}]

  return {
    capture,
    configure,
    get count(){return layout?.probes.length??0},
    get entries(){return makeEntries(cube!)},
    get diffuse(){return {binding:32,resource:diffuse!.createView({dimension:'cube-array'})}},
    empty:emptyEntries,
    get bytes(){
      const layers=capacity*6
      const cubeMem=mipBytes(size,size,layers,count,8)
      const diffMem=8*8*layers*8
      const scratch=size*size*(4+(motionVectors?4:0)+(samples>1?8:0))*samples
      return cubeMem+diffMem+scratch+metadata.byteLength+buffers.length*uniformBytes
    },
    dispose(){
      color?.destroy()
      velocityScratch?.destroy()
      cube?.destroy()
      diffuse?.destroy()
      for(const t of [depth,empty,layoutBuffer,...buffers])t.destroy()
    }
  }
}
