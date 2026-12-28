// Real-time GPU block compression for BC5 (normal RG) and BC7 (albedo / ORM RGBA).
// Runs per-layer during material upload so peak and steady-state VRAM stay 4x lower
// than uncompressed RGBA8 while preserving PBR fidelity across the entire mip chain.

const code=`
@group(0) @binding(0) var srcTex:texture_2d<f32>;
@group(0) @binding(1) var<storage,read_write> outBlocks:array<vec4u>;
struct Params { width:u32, height:u32, rowBlocks:u32, mode:u32 }
@group(0) @binding(2) var<uniform> params:Params;

// Pack a single 8-byte BC4 channel (8-level interpolation when a0 > a1).
fn encodeBC4(v:array<u32,16>)->vec2u {
  var lo=255u;
  var hi=0u;
  for(var i=0u;i<16u;i++){
    lo=min(lo,v[i]);
    hi=max(hi,v[i]);
  }
  if(hi==lo){return vec2u(lo|(lo<<8u),0u);}
  var w0=hi|(lo<<8u);
  var w1=0u;
  let invSpan=7./f32(hi-lo);
  for(var p=0u;p<16u;p++){
    let t=u32(clamp(round(f32(hi-v[p])*invSpan),0.,7.));
    let idx=select(select(t+1u,1u,t==7u),0u,t==0u);
    let bit=16u+p*3u;
    if(bit<32u){
      w0|=idx<<bit;
      if(bit+3u>32u){w1|=idx>>(32u-bit);}
    }else{
      w1|=idx<<(bit-32u);
    }
  }
  return vec2u(w0,w1);
}

@compute @workgroup_size(8,8,1)
fn compressBC5(@builtin(global_invocation_id) id:vec3u){
  let bx=id.x;
  let by=id.y;
  let blocksX=(params.width+3u)>>2u;
  let blocksY=(params.height+3u)>>2u;
  if(bx>=blocksX||by>=blocksY){return;}
  var r:array<u32,16>;
  var g:array<u32,16>;
  let maxX=params.width-1u;
  let maxY=params.height-1u;
  for(var y=0u;y<4u;y++){
    let py=min(by*4u+y,maxY);
    for(var x=0u;x<4u;x++){
      let px=min(bx*4u+x,maxX);
      let c=textureLoad(srcTex,vec2u(px,py),0);
      let k=y*4u+x;
      r[k]=u32(clamp(round(c.r*255.),0.,255.));
      g[k]=u32(clamp(round(c.g*255.),0.,255.));
    }
  }
  outBlocks[by*params.rowBlocks+bx]=vec4u(encodeBC4(r),encodeBC4(g));
}

// --- BC7 bit writer (128 bits stored little-endian in vec4u) ---
struct BitWriter {
  w:vec4u,
  pos:u32,
}
fn putBits(bw:ptr<function,BitWriter>,value:u32,count:u32){
  let word=(*bw).pos>>5u;
  let bit=(*bw).pos&31u;
  (*bw).w[word]|=(value<<bit);
  if(bit+count>32u){
    (*bw).w[word+1u]|=(value>>(32u-bit));
  }
  (*bw).pos+=count;
}

const w4=array<u32,16>(0u,4u,9u,13u,17u,21u,26u,30u,34u,38u,43u,47u,51u,55u,60u,64u);
const w2=array<u32,4>(0u,21u,43u,64u);

struct BC7Candidate {
  bits:vec4u,
  err:f32,
}

fn unq7(e:u32)->u32 {return (e<<1u)|(e>>6u);}

fn fitLine4(pixels:ptr<function,array<vec4f,16>>,e0Out:ptr<function,vec4f>,e1Out:ptr<function,vec4f>){
  var lo=vec4f(255.);
  var hi=vec4f(0.);
  var mean=vec4f(0.);
  for(var i=0u;i<16u;i++){
    let p=(*pixels)[i];
    lo=min(lo,p);hi=max(hi,p);mean+=p;
  }
  mean*=.0625;
  var axis=hi-lo;
  let span2=dot(axis,axis);
  if(span2<1e-4){
    *e0Out=lo;*e1Out=hi;return;
  }
  // 3 iterations of covariance power iteration for optimal 4D principal axis.
  axis*=inverseSqrt(span2);
  for(var iter=0;iter<3;iter++){
    var next=vec4f(0.);
    for(var i=0u;i<16u;i++){
      let d=(*pixels)[i]-mean;
      next+=d*dot(d,axis);
    }
    let len2=dot(next,next);
    if(len2<1e-6){break;}
    axis=next*inverseSqrt(len2);
  }
  var minT=1e9;
  var maxT=-1e9;
  for(var i=0u;i<16u;i++){
    let t=dot((*pixels)[i]-mean,axis);
    minT=min(minT,t);maxT=max(maxT,t);
  }
  var e0=clamp(mean+axis*minT,vec4f(0.),vec4f(255.));
  var e1=clamp(mean+axis*maxT,vec4f(0.),vec4f(255.));
  // Two least-squares endpoint refinement steps using exact 4-bit weights.
  for(var step=0;step<2;step++){
    let dir=e1-e0;
    let d2=dot(dir,dir);
    if(d2<1e-4){break;}
    var aa=0.;var ab=0.;var bb=0.;
    var xa=vec4f(0.);var xb=vec4f(0.);
    for(var i=0u;i<16u;i++){
      let p=(*pixels)[i];
      let t=clamp(dot(p-e0,dir)/d2,0.,1.);
      let q=f32(w4[u32(clamp(round(t*15.),0.,15.))])/64.;
      let a=1.-q;
      aa+=a*a;ab+=a*q;bb+=q*q;
      xa+=p*a;xb+=p*q;
    }
    let det=aa*bb-ab*ab;
    if(abs(det)>1e-4){
      let inv=1./det;
      e0=clamp((bb*xa-ab*xb)*inv,vec4f(0.),vec4f(255.));
      e1=clamp((aa*xb-ab*xa)*inv,vec4f(0.),vec4f(255.));
    }
  }
  *e0Out=e0;
  *e1Out=e1;
}

fn encodeMode6(pixels:ptr<function,array<vec4f,16>>)->BC7Candidate {
  var e0=vec4f(0.);
  var e1=vec4f(0.);
  fitLine4(pixels,&e0,&e1);

  // Pick optimal P-bits (p0, p1) in {0,1}^2 minimizing endpoint quantization error.
  var bestP0=0u;
  var bestP1=0u;
  var bestQ0=vec4u(0u);
  var bestQ1=vec4u(0u);
  var bestEP=1e30;
  for(var p0=0u;p0<2u;p0++){
    let q0=vec4u(clamp(round((e0-f32(p0))*.5),vec4f(0.),vec4f(127.)));
    let r0=vec4f((q0<<vec4u(1u))|vec4u(p0));
    let d0=dot(r0-e0,r0-e0);
    for(var p1=0u;p1<2u;p1++){
      let q1=vec4u(clamp(round((e1-f32(p1))*.5),vec4f(0.),vec4f(127.)));
      let r1=vec4f((q1<<vec4u(1u))|vec4u(p1));
      let err=d0+dot(r1-e1,r1-e1);
      if(err<bestEP){bestEP=err;bestP0=p0;bestP1=p1;bestQ0=q0;bestQ1=q1;}
    }
  }
  var c0=(bestQ0<<vec4u(1u))|vec4u(bestP0);
  var c1=(bestQ1<<vec4u(1u))|vec4u(bestP1);
  let fc0=vec4f(c0);
  let fc1=vec4f(c1);
  let dir=fc1-fc0;
  let d2=dot(dir,dir);

  var indices:array<u32,16>;
  var totalErr=0.;
  for(var i=0u;i<16u;i++){
    let p=(*pixels)[i];
    var bestIdx=0u;
    var bestE=1e30;
    if(d2>1e-4){
      let est=i32(clamp(round(dot(p-fc0,dir)/d2*15.),0.,15.));
      let loIdx=max(0,est-1);
      let hiIdx=min(15,est+1);
      for(var k=loIdx;k<=hiIdx;k++){
        let w=w4[u32(k)];
        let rec=vec4f(((64u-w)*c0+w*c1+vec4u(32u))>>vec4u(6u));
        let diff=rec-p;
        let e=dot(diff,diff);
        if(e<bestE){bestE=e;bestIdx=u32(k);}
      }
    }else{
      let diff=fc0-p;
      bestE=dot(diff,diff);
    }
    indices[i]=bestIdx;
    totalErr+=bestE;
  }

  // Enforce Mode 6 anchor bit: index 0 MSB must be 0 (indices[0] <= 7).
  if(indices[0]>=8u){
    let tq=bestQ0;bestQ0=bestQ1;bestQ1=tq;
    let tp=bestP0;bestP0=bestP1;bestP1=tp;
    for(var i=0u;i<16u;i++){indices[i]=15u-indices[i];}
  }

  var bw=BitWriter(vec4u(0u),0u);
  putBits(&bw,64u,7u); // Mode 6
  putBits(&bw,bestQ0.r,7u);putBits(&bw,bestQ1.r,7u);
  putBits(&bw,bestQ0.g,7u);putBits(&bw,bestQ1.g,7u);
  putBits(&bw,bestQ0.b,7u);putBits(&bw,bestQ1.b,7u);
  putBits(&bw,bestQ0.a,7u);putBits(&bw,bestQ1.a,7u);
  putBits(&bw,bestP0,1u);putBits(&bw,bestP1,1u);
  putBits(&bw,indices[0],3u);
  for(var i=1u;i<16u;i++){putBits(&bw,indices[i],4u);}
  return BC7Candidate(bw.w,totalErr);
}

fn rotateChannels(c:vec4f,rot:u32)->vec4f {
  if(rot==1u){return vec4f(c.a,c.g,c.b,c.r);}
  if(rot==2u){return vec4f(c.r,c.a,c.b,c.g);}
  if(rot==3u){return vec4f(c.r,c.g,c.a,c.b);}
  return c;
}

// BC7 Mode 5: independent 8-bit rotated scalar channel + 7-bit RGB color channel.
fn encodeMode5(pixels:ptr<function,array<vec4f,16>>,rot:u32)->BC7Candidate {
  var cLo=vec3f(255.);var cHi=vec3f(0.);var cMean=vec3f(0.);
  var aLo=255.;var aHi=0.;
  var rotPx:array<vec4f,16>;
  for(var i=0u;i<16u;i++){
    let p=rotateChannels((*pixels)[i],rot);
    rotPx[i]=p;
    cLo=min(cLo,p.rgb);cHi=max(cHi,p.rgb);cMean+=p.rgb;
    aLo=min(aLo,p.a);aHi=max(aHi,p.a);
  }
  cMean*=.0625;
  var axis=cHi-cLo;
  var e0=cLo;var e1=cHi;
  let span2=dot(axis,axis);
  if(span2>1e-4){
    axis*=inverseSqrt(span2);
    for(var iter=0;iter<2;iter++){
      var next=vec3f(0.);
      for(var i=0u;i<16u;i++){
        let d=rotPx[i].rgb-cMean;
        next+=d*dot(d,axis);
      }
      let l2=dot(next,next);
      if(l2<1e-6){break;}
      axis=next*inverseSqrt(l2);
    }
    var minT=1e9;var maxT=-1e9;
    for(var i=0u;i<16u;i++){
      let t=dot(rotPx[i].rgb-cMean,axis);
      minT=min(minT,t);maxT=max(maxT,t);
    }
    e0=clamp(cMean+axis*minT,vec3f(0.),vec3f(255.));
    e1=clamp(cMean+axis*maxT,vec3f(0.),vec3f(255.));
  }
  var q0=vec3u(clamp(round(e0*(127./255.)),vec3f(0.),vec3f(127.)));
  var q1=vec3u(clamp(round(e1*(127./255.)),vec3f(0.),vec3f(127.)));
  var u0=vec3u(unq7(q0.r),unq7(q0.g),unq7(q0.b));
  var u1=vec3u(unq7(q1.r),unq7(q1.g),unq7(q1.b));
  var a0=u32(clamp(round(aLo),0.,255.));
  var a1=u32(clamp(round(aHi),0.,255.));

  var cIdx:array<u32,16>;
  var aIdx:array<u32,16>;
  var totalErr=0.;
  for(var i=0u;i<16u;i++){
    let p=rotPx[i];
    var bc=0u;var bce=1e30;
    for(var k=0u;k<4u;k++){
      let w=w2[k];
      let rec=vec3f(((64u-w)*u0+w*u1+vec3u(32u))>>vec3u(6u));
      let d=rec-p.rgb;
      let e=dot(d,d);
      if(e<bce){bce=e;bc=k;}
    }
    var ba=0u;var bae=1e30;
    for(var k=0u;k<4u;k++){
      let w=w2[k];
      let rec=f32(((64u-w)*a0+w*a1+32u)>>6u);
      let d=rec-p.a;
      let e=d*d;
      if(e<bae){bae=e;ba=k;}
    }
    cIdx[i]=bc;aIdx[i]=ba;
    totalErr+=bce+bae;
  }

  if(cIdx[0]>=2u){
    let t=q0;q0=q1;q1=t;
    for(var i=0u;i<16u;i++){cIdx[i]=3u-cIdx[i];}
  }
  if(aIdx[0]>=2u){
    let t=a0;a0=a1;a1=t;
    for(var i=0u;i<16u;i++){aIdx[i]=3u-aIdx[i];}
  }

  var bw=BitWriter(vec4u(0u),0u);
  putBits(&bw,32u,6u); // Mode 5
  putBits(&bw,rot,2u);
  putBits(&bw,q0.r,7u);putBits(&bw,q1.r,7u);
  putBits(&bw,q0.g,7u);putBits(&bw,q1.g,7u);
  putBits(&bw,q0.b,7u);putBits(&bw,q1.b,7u);
  putBits(&bw,a0,8u);putBits(&bw,a1,8u);
  putBits(&bw,cIdx[0],1u);
  for(var i=1u;i<16u;i++){putBits(&bw,cIdx[i],2u);}
  putBits(&bw,aIdx[0],1u);
  for(var i=1u;i<16u;i++){putBits(&bw,aIdx[i],2u);}
  return BC7Candidate(bw.w,totalErr);
}

@compute @workgroup_size(8,8,1)
fn compressBC7(@builtin(global_invocation_id) id:vec3u){
  let bx=id.x;
  let by=id.y;
  let blocksX=(params.width+3u)>>2u;
  let blocksY=(params.height+3u)>>2u;
  if(bx>=blocksX||by>=blocksY){return;}
  var pixels:array<vec4f,16>;
  let maxX=params.width-1u;
  let maxY=params.height-1u;
  for(var y=0u;y<4u;y++){
    let py=min(by*4u+y,maxY);
    for(var x=0u;x<4u;x++){
      let px=min(bx*4u+x,maxX);
      pixels[y*4u+x]=textureLoad(srcTex,vec2u(px,py),0)*255.;
    }
  }
  // mode==0: correlated color (Mode 6); mode==1: multi-channel ORM (Mode 6 + Mode 5 rotations);
  // mode==2: cutout ORM (Mode 5 with B-channel isolated + Mode 6).
  var best=encodeMode6(&pixels);
  if(params.mode==1u){
    for(var rot=0u;rot<4u;rot++){
      let cand=encodeMode5(&pixels,rot);
      if(cand.err<best.err){best=cand;}
    }
  }else if(params.mode==2u){
    // Prioritize independent B (opacity) accuracy for alpha-cutout layers.
    let cut=encodeMode5(&pixels,3u);
    if(cut.err<=best.err*1.25){best=cut;}
  }
  outBlocks[by*params.rowBlocks+bx]=best.bits;
}
`

export type BC7Mode='color'|'orm'|'cutout'

type Compressor={
  bc5:GPUComputePipeline
  bc7:GPUComputePipeline
}
const cache=new WeakMap<GPUDevice,Promise<Compressor>>()

async function getPipelines(device:GPUDevice):Promise<Compressor>{
  let pending=cache.get(device)
  if(!pending){
    const module=device.createShaderModule({label:'BCn block compressor',code})
    pending=Promise.all([
      device.createComputePipelineAsync({label:'Compress BC5',layout:'auto',compute:{module,entryPoint:'compressBC5'}}),
      device.createComputePipelineAsync({label:'Compress BC7',layout:'auto',compute:{module,entryPoint:'compressBC7'}})
    ]).then(([bc5,bc7])=>({bc5,bc7}))
    cache.set(device,pending)
  }
  return pending
}

// Compute aligned 256-byte row pitch (in 16-byte blocks) for copyBufferToTexture.
function alignedRowBlocks(blocksX:number){
  return Math.ceil(blocksX/16)*16
}

export async function compressMipChain(
  device:GPUDevice,
  src:GPUTexture,
  dst:GPUTexture,
  dstLayer:number,
  kind:'bc5'|'bc7',
  bc7Mode:BC7Mode='color',
  dstY=0
){
  const {bc5,bc7}=await getPipelines(device)
  const pipeline=kind==='bc5'?bc5:bc7
  const modeVal=bc7Mode==='cutout'?2:bc7Mode==='orm'?1:0
  const mips=dst.mipLevelCount
  const maxBlocksX=Math.max(1,(src.width+3)>>2)
  const maxBlocksY=Math.max(1,(src.height+3)>>2)
  const maxBytes=alignedRowBlocks(maxBlocksX)*16*maxBlocksY
  const staging=device.createBuffer({
    label:'BCn staging',
    size:maxBytes,
    usage:GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_SRC
  })
  const paramsBuffers:GPUBuffer[]=[]
  try{
    const encoder=device.createCommandEncoder({label:'Compress '+kind+' layer '+dstLayer})
    for(let mip=0;mip<mips;mip++){
      const w=Math.max(1,src.width>>mip)
      const h=Math.max(1,src.height>>mip)
      const blocksX=Math.max(1,(w+3)>>2)
      const blocksY=Math.max(1,(h+3)>>2)
      const rowBlocks=alignedRowBlocks(blocksX)
      const uBuf=device.createBuffer({
        size:16,
        usage:GPUBufferUsage.UNIFORM|GPUBufferUsage.COPY_DST,
        mappedAtCreation:true
      })
      new Uint32Array(uBuf.getMappedRange()).set([w,h,rowBlocks,modeVal])
      uBuf.unmap()
      paramsBuffers.push(uBuf)

      const srcView=src.createView({
        dimension:'2d',
        format:'rgba8unorm',
        baseArrayLayer:0,
        arrayLayerCount:1,
        baseMipLevel:mip,
        mipLevelCount:1
      })
      const group=device.createBindGroup({
        layout:pipeline.getBindGroupLayout(0),
        entries:[
          {binding:0,resource:srcView},
          {binding:1,resource:{buffer:staging}},
          {binding:2,resource:{buffer:uBuf}}
        ]
      })
      const pass=encoder.beginComputePass()
      pass.setPipeline(pipeline)
      pass.setBindGroup(0,group)
      pass.dispatchWorkgroups(Math.ceil(blocksX/8),Math.ceil(blocksY/8),1)
      pass.end()

      encoder.copyBufferToTexture(
        {buffer:staging,bytesPerRow:rowBlocks*16,rowsPerImage:blocksY},
        {texture:dst,mipLevel:mip,origin:[0,dstY>>mip,dstLayer]},
        [blocksX*4,blocksY*4,1]
      )
    }
    device.queue.submit([encoder.finish()])
  }finally{
    staging.destroy()
    for(const b of paramsBuffers)b.destroy()
  }
}

export function compressedTextureBytes(texture:GPUTexture){
  const fmt=texture.format
  const compressed=fmt.startsWith('bc')
  const bpp=compressed?1:4
  let bytes=0
  for(let level=0;level<texture.mipLevelCount;level++){
    const w=Math.max(1,texture.width>>level)
    const h=Math.max(1,texture.height>>level)
    if(compressed){
      bytes+=Math.ceil(w/4)*Math.ceil(h/4)*16*texture.depthOrArrayLayers
    }else{
      bytes+=w*h*bpp*texture.depthOrArrayLayers
    }
  }
  return bytes
}
