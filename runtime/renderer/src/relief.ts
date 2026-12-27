// Recover short-range relief once on upload. A tangent normal contains local
// slopes, not the low-frequency displacement of a scan. Leave authored height
// intact, including white peaks, and never displace opacity cards.
const code=`
struct Survey { packedHeight:atomic<u32>, crossSlope:atomic<i32> }
@group(0) @binding(0) var normals:texture_2d<f32>;
@group(0) @binding(1) var orm:texture_2d<f32>;
@group(0) @binding(2) var<storage,read_write> survey:Survey;
@group(0) @binding(3) var linearRepeat:sampler;
@group(0) @binding(4) var outputMap:texture_storage_2d<rgba8unorm,write>;

var<workgroup> hasHeight:atomic<u32>;
@compute @workgroup_size(8,8)
fn inspect(@builtin(global_invocation_id) id:vec3u,@builtin(local_invocation_index) index:u32){
 let p=vec2i(id.xy);
 if(textureLoad(orm,p,0).a<1.){atomicStore(&hasHeight,1u);}
 workgroupBarrier();
 if(index==0u){
   if(atomicLoad(&hasHeight)!=0u){atomicStore(&survey.packedHeight,1u);}
   // Mixed partials of a height field agree. Their correlation tells us
   // whether positive tangent Y points up or down in the source pixels.
   let q=p+vec2i(4);
   let dx=vec2i(1,0);
   let dy=vec2i(0,1);
   let xy=textureLoad(normals,q+dy,0).r-textureLoad(normals,q-dy,0).r;
   let yx=textureLoad(normals,q+dx,0).g-textureLoad(normals,q-dx,0).g;
   atomicAdd(&survey.crossSlope,i32(round(xy*yx*65535.)));
 }
}

// Integrate opposing slopes along the two texture axes. Bilinear taps
// average adjacent pairs, covering eight pixels either side of the center.
// A constant tilt cancels and a concave fold gives a negative result.
fn opposing(uv:vec2f,step:vec2f,ySign:f32)->f32{
 let dx=vec2f(step.x,0.);
 let dy=vec2f(0.,step.y);
 let x=textureSampleLevel(normals,linearRepeat,uv+dx,0.).r-textureSampleLevel(normals,linearRepeat,uv-dx,0.).r;
 let y=textureSampleLevel(normals,linearRepeat,uv+dy,0.).g-textureSampleLevel(normals,linearRepeat,uv-dy,0.).g;
 return x+ySign*y;
}
@compute @workgroup_size(8,8)
fn prepare(@builtin(global_invocation_id) id:vec3u){
 let p=vec2i(id.xy);
 let field=textureLoad(orm,p,0);
 let pixel=1./vec2f(textureDimensions(normals));
 let uv=(vec2f(p)+.5)*pixel;
 let ySign=select(-1.,1.,atomicLoad(&survey.crossSlope)>0);
 let fine=opposing(uv,1.5*pixel,ySign);
 let relief=.4*fine+.3*opposing(uv,3.5*pixel,ySign)+.2*opposing(uv,5.5*pixel,ySign)+.1*opposing(uv,7.5*pixel,ySign);
 let height=select(clamp(.5+.85*relief,.06,.94),field.a,atomicLoad(&survey.packedHeight)!=0u);
 // Reduce the correction where the scan already contains deep occlusion.
 let fold=smoothstep(.025,.36,-mix(relief,fine,.4));
 let ao=field.r*(1.-.32*field.r*fold);
 textureStore(outputMap,p,vec4f(ao,field.gb,height));
}
`

async function pipelines(device:GPUDevice){
 const module=device.createShaderModule({label:'Material relief',code})
 return Promise.all(['inspect','prepare'].map(entryPoint=>device.createComputePipelineAsync({
  label:'Material relief '+entryPoint,layout:'auto',compute:{module,entryPoint}
 })))
}
const cache=new WeakMap<GPUDevice,ReturnType<typeof pipelines>>()

export async function prepareRelief(device:GPUDevice,normal:GPUTexture,orm:GPUTexture,masked:boolean[]){
 if(!masked.some(value=>!value))return
 const pending=cache.get(device)??pipelines(device)
 cache.set(device,pending)
 const [inspect,prepare]=await pending
 // Reuse one layer of scratch across the entire array. A separate output
 // keeps the source readable and avoids a read/write texture requirement.
 const {width,height}=orm
 const scratch=device.createTexture({label:'Material relief',size:[width,height],format:'rgba8unorm',
  usage:GPUTextureUsage.STORAGE_BINDING|GPUTextureUsage.COPY_SRC})
 const survey=device.createBuffer({size:8,usage:GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_DST})
 try{
  const sampler=device.createSampler({minFilter:'linear',magFilter:'linear',addressModeU:'repeat',addressModeV:'repeat'})
  const target=scratch.createView()
  const encoder=device.createCommandEncoder({label:'Prepare material relief'})
  for(const [layer,cutout] of masked.entries()){
   if(cutout)continue
   const view=(map:GPUTexture)=>map.createView({dimension:'2d',baseArrayLayer:layer,arrayLayerCount:1,mipLevelCount:1,
    usage:GPUTextureUsage.TEXTURE_BINDING})
   encoder.clearBuffer(survey)
   const pass=encoder.beginComputePass()
   const input=[view(normal),view(orm),{buffer:survey}]
   function dispatch(pipeline:GPUComputePipeline,resources:GPUBindingResource[]){
    pass.setPipeline(pipeline)
    pass.setBindGroup(0,device.createBindGroup({layout:pipeline.getBindGroupLayout(0),
     entries:resources.map((resource,binding)=>({resource,binding}))}))
    pass.dispatchWorkgroups(width/8,height/8)
   }
   dispatch(inspect,input)
   dispatch(prepare,[...input,sampler,target])
   pass.end()
   encoder.copyTextureToTexture({texture:scratch},{texture:orm,origin:[0,0,layer]},[width,height])
  }
  device.queue.submit([encoder.finish()])
 }finally{survey.destroy();scratch.destroy()}
}
