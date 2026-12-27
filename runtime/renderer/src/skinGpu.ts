import type {MeshSkin} from './mesh'

// Rest streams are packed as 6 or 12 floats, without WGSL vec3 padding.
// Emit three vec4s per vertex to match the shared 48-byte mesh layout.
const skinning=`
struct Pose {
  centerScale:vec4f,
  bones:array<mat4x4f>,
}
@group(0) @binding(0) var<storage,read> rest:array<f32>;
@group(0) @binding(1) var<storage,read> starts:array<u32>;
@group(0) @binding(2) var<storage,read> joints:array<u32>;
@group(0) @binding(3) var<storage,read> weights:array<f32>;
@group(0) @binding(4) var<storage,read> pose:Pose;
@group(0) @binding(5) var<storage,read_write> vertices:array<vec4f>;

fn xyz(k:u32)->vec3f {
  return vec3f(rest[k],rest[k+1u],rest[k+2u]);
}

@compute @workgroup_size(64)
fn skin(@builtin(global_invocation_id) id:vec3u) {
  let i=id.x;
  let count=arrayLength(&starts)-1u;
  if(i>=count){return;}
  let hasUV=arrayLength(&rest)==count*12u;
  let k=i*select(6u,12u,hasUV);
  let point=vec4f(xyz(k),1);
  let normal=vec4f(xyz(k+3u),0);
  var uv=vec2f(0);
  var tangent=vec4f(0);
  var signT=0.0;
  if(hasUV){
    uv=vec2f(rest[k+6u],1.0-rest[k+7u]);
    signT=rest[k+11u];
    tangent=vec4f(xyz(k+8u),0);
  }
  var p=vec3f(0);
  var n=vec3f(0);
  var t=vec3f(0);
  let end=starts[i+1u];
  for(var j=starts[i];j<end;j++){
    let bone=(joints[j>>1u]>>((j&1u)*16u))&65535u;
    let m=pose.bones[bone];
    let w=weights[j];
    p+=w*(m*point).xyz;
    n+=w*(m*normal).xyz;
    if(signT!=0.0){t+=w*(m*tangent).xyz;}
  }
  if(signT==0.0){
    t=select(vec3f(n.z,0,-n.x),vec3f(0,-n.z,n.y),abs(n.y)>abs(n.x));
    signT=1.0;
  }
  vertices[3u*i]=vec4f((p-pose.centerScale.xyz)*pose.centerScale.w,n.x);
  vertices[3u*i+1u]=vec4f(n.yz,uv);
  vertices[3u*i+2u]=vec4f(t,signT);
}
`

export function createSkinGpu(device:GPUDevice){
  const pipeline=device.createComputePipeline({label:'Character skinning',layout:'auto',
    compute:{module:device.createShaderModule({label:'Character skinning',code:skinning}),entryPoint:'skin'}})
  const layout=pipeline.getBindGroupLayout(0)
  type Rest=MeshSkin['source']['rest']
  const sources=new Map<Rest,{buffers:GPUBuffer[],bytes:number,refs:number}>()
  const streams=new Map<GPUBuffer,{rest:Rest,pose:GPUBuffer,bytes:number,data:Float32Array<ArrayBuffer>,group:GPUBindGroup}>()
  let totalBytes=0

  function upload(data:Float32Array|Uint32Array|Uint16Array){
    const size=Math.ceil(data.byteLength/4)*4
    const buffer=device.createBuffer({label:'Skin source',size,usage:GPUBufferUsage.STORAGE,mappedAtCreation:true})
    new Uint8Array(buffer.getMappedRange()).set(new Uint8Array(data.buffer,data.byteOffset,data.byteLength))
    buffer.unmap()
    return {buffer,size}
  }
  function bind({source:{rest,starts,joints,weights},palette}:MeshSkin,vertices:GPUBuffer){
    let source=sources.get(rest)
    if(!source){
      const uploaded=[rest,starts,joints,weights].map(upload)
      const bytes=uploaded.reduce((s,u)=>s+u.size,0)
      source={buffers:uploaded.map(u=>u.buffer),bytes,refs:0}
      sources.set(rest,source)
      totalBytes+=bytes
    }
    source.refs++
    const data=new Float32Array(4+palette.length)
    const pose=device.createBuffer({label:'Skin palette',size:data.byteLength,usage:GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_DST})
    totalBytes+=data.byteLength
    const group=device.createBindGroup({layout,entries:[...source.buffers,pose,vertices].map((buffer,binding)=>({binding,resource:{buffer}}))})
    const stream={rest,pose,bytes:data.byteLength,data,group}
    streams.set(vertices,stream)
    return stream
  }
  function dispatch(encoder:GPUCommandEncoder,skin:MeshSkin,vertices:GPUBuffer,timestamps?:GPUComputePassTimestampWrites){
    const {data,pose,group}=streams.get(vertices)??bind(skin,vertices)
    data.set(skin.center);data[3]=1/skin.span
    data.set(skin.palette,4)
    device.queue.writeBuffer(pose,0,data)
    const pass=encoder.beginComputePass({label:'Character skinning',timestampWrites:timestamps})
    pass.setPipeline(pipeline)
    pass.setBindGroup(0,group)
    pass.dispatchWorkgroups(Math.ceil((skin.source.starts.length-1)/64))
    pass.end()
  }
  function release(vertices:GPUBuffer){
    const stream=streams.get(vertices)
    if(!stream)return
    stream.pose.destroy()
    totalBytes-=stream.bytes
    streams.delete(vertices)
    const source=sources.get(stream.rest)!
    if(!--source.refs){
      for(const buffer of source.buffers)buffer.destroy()
      totalBytes-=source.bytes
      sources.delete(stream.rest)
    }
  }
  return {
    dispatch,
    release,
    get bytes(){return totalBytes},
    dispose(){for(const vertices of [...streams.keys()])release(vertices)}
  }
}
