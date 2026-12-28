// Linear HDR post-processing: auto-exposure, motion-vector TAA (YCoCg Karis
// variance clipping + closest-depth velocity dilation + Catmull-Rom history),
// 6-level HDR bloom, filmic tonemapping and mild TAA-only CAS sharpen.

@group(0) @binding(9) var history: texture_2d<f32>;
@group(0) @binding(10) var linearFilter: sampler;
@group(0) @binding(11) var glare0: texture_2d<f32>;
@group(0) @binding(12) var glare1: texture_2d<f32>;
@group(0) @binding(13) var glare2: texture_2d<f32>;
@group(0) @binding(14) var glare3: texture_2d<f32>;
@group(0) @binding(27) var glare4: texture_2d<f32>;
@group(0) @binding(28) var glare5: texture_2d<f32>;
@group(0) @binding(15) var<storage,read_write> meterOut: array<f32>;
@group(0) @binding(16) var<storage,read> meterIn: array<f32>;
var<workgroup> readings: array<vec2f,256>;
fn luminance(c:vec3f)->f32 {return dot(c,vec3f(.2126,.7152,.0722));}

@compute @workgroup_size(16,16)
fn meter(@builtin(local_invocation_id) id:vec3u,@builtin(local_invocation_index) i:u32){
  let uv=vec2f(.13,.14)+(vec2f(id.xy)+.5)/16.*vec2f(.74,.63);
  let p=vec2i(uv*vec2f(textureDimensions(image)));
  let c=textureLoad(image,p,0);
  let radial=uv*2.-1.;
  let weight=(1.-.75*max(0.,c.a))/(1.+dot(radial,radial));
  readings[i]=vec2f(log2(clamp(luminance(c.rgb),.004,6.))*weight,weight);
  workgroupBarrier();
  for(var step=128u;step>0u;step/=2u){
    if(i<step){readings[i]+=readings[i+step];}
    workgroupBarrier();
  }
  if(i==0u){
    let average=readings[0].x/max(.001,readings[0].y);
    let stops=(log2(.18)-average)*.86;
    let targetEV=clamp(min(stops,.62)+.22*max(0.,stops-3.),-2.25,1.42);
    let ev=select(meterOut[0],targetEV,readings[0].y>1.)*frame.options.y;
    let speed=select(.85,2.65,ev<meterOut[0]);
    let amount=select(1.-exp(-frame.options.x*speed),1.,frame.options.z>.5||frame.options.y==0.);
    meterOut[0]=mix(meterOut[0],ev,amount);
  }
}

@fragment fn accumulate(@builtin(position) pos:vec4f)->@location(0) vec4f {
  let pixel=vec2i(pos.xy);
  let sz=vec2i(textureDimensions(image));
  let uv=pos.xy/vec2f(sz);
  let base=textureLoad(image,pixel,0);
  var z=linearDepth(pixel,sz);
  var now=base.rgb;
  let xy=(uv*2.-1.)*vec2f(1.,-1.)-frame.jitter.xy;
  let ray=frame.forward.xyz+frame.right.xyz*xy.x*frame.lens.x+frame.up.xyz*xy.y*frame.lens.y;

  var wet=false;
  if(useWater&&ray.y<-.0001&&z<frame.lens.w*.999&&frame.eye.y>frame.terrain.y&&groundData.blend.w==0.){
    let sheet=(frame.terrain.y-frame.eye.y)/ray.y;
    let site=frame.eye.xz+ray.xz*sheet-groundData.bounds.xy;
    if(sheet<z&&all(site>=vec2f(0.))&&all(site<groundData.bounds.zw)){
      now=waterShade(uv,sz,ray,z,sheet,now);
      z=sheet;
      wet=true;
    }
  }

  var shafts=vec3f(0.);
  if((canopyShafts()&&groundData.blend.w==0.)||any(frame.beams>vec4f(0.))){
    shafts=filteredVolumeAtDepth(uv,min(65000.,z*length(ray)));
    now+=shafts;
  }

  return temporalResolve(pixel,sz,uv,ray,z,now,shafts,wet);
}

@fragment fn finish(@builtin(position) pos:vec4f)->@location(0) vec4f {
  let size=vec2i(textureDimensions(image));
  let uv=pos.xy/vec2f(size);
  let pixel=vec2i(pos.xy);
  let center=textureLoad(image,pixel,0).rgb;
  var base=center;
  // Apply mild contrast-adaptive sharpening only when TAA is active.
  if(frame.options.w>.5){
    let n=textureLoad(image,min(pixel+vec2i(0,1),size-1),0).rgb;
    let s=textureLoad(image,max(pixel-vec2i(0,1),vec2i(0)),0).rgb;
    let e=textureLoad(image,min(pixel+vec2i(1,0),size-1),0).rgb;
    let w=textureLoad(image,max(pixel-vec2i(1,0),vec2i(0)),0).rgb;
    let neighbors=.25*(n+s+e+w);
    base=center+clamp((center-neighbors)*.28,-center*.1,center*.1);
  }
  let glare=textureSampleLevel(glare0,linearFilter,uv,0.).rgb*.48+
    textureSampleLevel(glare1,linearFilter,uv,0.).rgb*.32+
    textureSampleLevel(glare2,linearFilter,uv,0.).rgb*.15+
    textureSampleLevel(glare3,linearFilter,uv,0.).rgb*.09+
    textureSampleLevel(glare4,linearFilter,uv,0.).rgb*.11+
    textureSampleLevel(glare5,linearFilter,uv,0.).rgb*.21;
  let vignette=1.-.38*dot(uv-.5,uv-.5);
  let hdr=base+glare*.022*frame.air.z;
  let color=hdr*vignette*exp2(frame.air.w+meterIn[0]);
  let edge=smoothstep(.45,1.,length(uv-.5)*1.414214);
  return vec4f(mix(film(color),frame.edgeTint.rgb,edge*frame.edgeTint.a),1.);
}
