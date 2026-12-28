// All three channels share the footprint of the same four texels. The
// sampled color view decodes sRGB on load. Storage views are linear UNORM,
// so re-encode only the color channel before writing the next level.
const code=`
@group(0) @binding(0) var colorMap:texture_2d_array<f32>;
@group(0) @binding(1) var normalMap:texture_2d_array<f32>;
@group(0) @binding(2) var ormMap:texture_2d_array<f32>;
@group(0) @binding(3) var colorMip:texture_storage_2d_array<rgba8unorm,write>;
@group(0) @binding(4) var normalMip:texture_storage_2d_array<rgba8unorm,write>;
@group(0) @binding(5) var ormMip:texture_storage_2d_array<rgba8unorm,write>;

fn srgb(c:vec3f)->vec3f {
 return select(12.92*c,1.055*pow(c,vec3f(1./2.4))-.055,c>vec3f(.0031308));
}

// Bit 0 weights cutout pixels by coverage. Bit 1 preserves a linear
// procedural field in every channel instead of filtering roughness.
@group(0) @binding(6) var<storage,read> flags:array<u32>;

fn storePair(p:vec2i,layer:i32,color:vec4f,normal:vec4f){
 // Opposing vectors can cancel. Preserve the neutral tangent-space normal
 // instead of normalizing a zero vector or amplifying UNORM rounding noise.
 let n=normal.xyz*2.-1.;
 let len2=dot(n,n);
 let direction=select(vec3f(0.,0.,1.),n*inverseSqrt(max(1e-4,len2)),len2>1e-4);
 textureStore(colorMip,p,layer,vec4f(srgb(color.rgb),color.a));
 textureStore(normalMip,p,layer,vec4f(direction*.5+.5,normal.a));
}

@compute @workgroup_size(8,8,1)
fn downsampleFine(@builtin(global_invocation_id) id:vec3u){
 if(any(id.xy>=textureDimensions(colorMip))){return;}
 let p=vec2i(id.xy);
 let layer=i32(id.z);
 var color=vec4f(0.);
 var normal=vec4f(0.);
 for(var j=0;j<4;j++){
  let q=2*p+vec2i(j%2,j/2);
  color+=textureLoad(colorMap,q,layer,0);
  normal+=textureLoad(normalMap,q,layer,0);
 }
 storePair(p,layer,color*.25,normal*.25);
}

@compute @workgroup_size(8,8,1)
fn downsample(@builtin(global_invocation_id) id:vec3u){
 if(any(id.xy>=textureDimensions(colorMip))){return;}
 let p=vec2i(id.xy);
 let layer=i32(id.z);
 var color=vec4f(0.);
 var normal=vec4f(0.);
 var orm=vec4f(0.);
 var weight=0.;
 let linearField=(flags[id.z]&2u)!=0u;
 for(var j=0;j<4;j++){
  let q=2*p+vec2i(j%2,j/2);
  let o=textureLoad(ormMap,q,layer,0);
  // Empty pixels occupy area, but contribute no leaf color or normal.
  let w=select(1.,o.b,(flags[id.z]&1u)!=0u);
  weight+=w;
  color+=textureLoad(colorMap,q,layer,0)*w;
  normal+=textureLoad(normalMap,q,layer,0)*w;
  orm+=vec4f(o.r,select(o.g*o.g,o.g,linearField),o.b,o.a);
 }
 color/=max(weight,.00001);
 normal=select(vec4f(.5,.5,1.,1.),normal/max(weight,.00001),weight>0.);
 orm*=.25;
 if(linearField){
  textureStore(colorMip,p,layer,vec4f(srgb(color.rgb),color.a));
  textureStore(normalMip,p,layer,normal);
 }else{
  storePair(p,layer,color,normal);
 }
 textureStore(ormMip,p,layer,vec4f(orm.r,select(sqrt(orm.g),orm.g,linearField),orm.b,orm.a));
}
`

export function sampledMap(map:GPUTexture,channel:number,level?:number){
 return map.createView({dimension:'2d-array',usage:GPUTextureUsage.TEXTURE_BINDING,
  format:channel===0?'rgba8unorm-srgb':'rgba8unorm',
  baseMipLevel:level??0,mipLevelCount:level===undefined?map.mipLevelCount:1})
}

const pipelines=new WeakMap<GPUDevice,Promise<GPUComputePipeline>>()
const finePipelines=new WeakMap<GPUDevice,Promise<GPUComputePipeline>>()
export async function buildMips(device:GPUDevice,maps:GPUTexture[],masked:boolean[],linearOrm:readonly boolean[]=[],signal?:AbortSignal){
 const {mipLevelCount,width,depthOrArrayLayers}=maps[0]
 if(mipLevelCount===1)return
 const fine=maps.length===2,cache=fine?finePipelines:pipelines
 let pending=cache.get(device)
 if(!pending){
  const module=device.createShaderModule({label:'PBR mips',code})
  pending=device.createComputePipelineAsync({label:'PBR mips',layout:'auto',compute:{module,entryPoint:fine?'downsampleFine':'downsample'}})
  cache.set(device,pending)
 }
 const pipeline=await pending
 signal?.throwIfAborted()
 const encoder=device.createCommandEncoder({label:'PBR mips'})
 const flags=fine?undefined:device.createBuffer({size:depthOrArrayLayers*4,usage:GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_DST})
 if(flags)device.queue.writeBuffer(flags,0,Uint32Array.from(masked,(cut,i)=>Number(cut)|(linearOrm[i]?2:0)))
 const pass=encoder.beginComputePass()
 pass.setPipeline(pipeline)
 for(let level=1;level<mipLevelCount;level++){
  // Disjoint one-level views prevent a dispatch from reading its own output.
  const input=maps.map((map,i)=>sampledMap(map,i,level-1))
  const output=maps.map(map=>map.createView({dimension:'2d-array',usage:GPUTextureUsage.STORAGE_BINDING,
    baseMipLevel:level,mipLevelCount:1}))
  const entries:GPUBindGroupEntry[]=[...input.map((resource,binding)=>({resource,binding})),
   ...output.map((resource,i)=>({resource,binding:i+3}))]
  if(flags)entries.push({binding:6,resource:{buffer:flags}})
  pass.setBindGroup(0,device.createBindGroup({layout:pipeline.getBindGroupLayout(0),entries}))
  const groups=Math.ceil((width>>level)/8)
  pass.dispatchWorkgroups(groups,Math.ceil((maps[0].height>>level)/8),depthOrArrayLayers)
 }
 pass.end()
 device.queue.submit([encoder.finish()])
 flags?.destroy()
}
