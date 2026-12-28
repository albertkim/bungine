struct BakeData {
  origin:vec4f,
  spacing:vec4f,
  counts:vec4f,
  lobes:array<vec4f,6>,
  coords:array<vec2f>,
}
@group(0) @binding(50) var<storage,read> bake:BakeData;
@group(0) @binding(51) var lightmap:texture_2d<f32>;

fn lightmapUV(o:Instance,face:u32,uv:vec2f)->vec2f {
  if(o.vegetation.z<=0.){return vec2f(0.);}
  let i=u32(o.vegetation.z)-1u+face*2u;
  return uv*bake.coords[i]+bake.coords[i+1u];
}

fn meshLightmapUV(o:Instance,vertex:u32)->vec2f {
  if(o.vegetation.z<=0.){return vec2f(0.);}
  return lightmapUV(o,0u,bake.coords[u32(o.vegetation.w)+vertex]);
}

fn probeLobe(face:u32,uv:vec2f,dv:f32,f:f32)->vec3f {
  let chart=bake.lobes[face];
  let st=uv*chart.xy+chart.zw;
  let a=textureSampleLevel(lightmap,glossySampler,st,0.).rgb;
  let b=textureSampleLevel(lightmap,glossySampler,st+vec2f(0.,dv*chart.y),0.).rgb;
  return mix(a,b,f);
}

// RGB is irradiance. Alpha is ambient visibility, neutral for lit probes and legacy charts.
fn bakedSample(v:Vert,n:vec3f,visibility:f32)->vec4f {
  let chart=objects[v.index].vegetation.z;
  if(chart==0.){return vec4f(0.,0.,0.,1.);}
  if(chart>0.){
    let texel=textureSampleLevel(lightmap,glossySampler,v.lightUV,0.);
    if(bake.origin.w==1.){return vec4f(0.,0.,0.,texel.r);}
    return vec4f(texel.rgb,select(1.,texel.a,bake.origin.w==2.));
  }
  // Hardware bilinear interpolation within XY slices, explicit blend across Z.
  let counts=bake.counts.xyz;
  let cell=(v.world-bake.origin.xyz)/bake.spacing.xyz;
  if(any(cell<vec3f(0.))||any(cell>counts-1.)){return vec4f(0.,0.,0.,1.);}
  let p=clamp(cell+.15*normalize(v.normal),vec3f(0.),counts-1.);
  let slice=min(floor(p.z),counts.z-2.);
  let height=counts.y*counts.z-1.;
  let uv=vec2f(p.x/(counts.x-1.),(p.y+slice*counts.y)/height);
  let dv=counts.y/height;
  let f=p.z-slice;
  let face=select(vec3u(0,2,4),vec3u(1,3,5),n>vec3f(0.));
  let w=n*n;
  let value=w.x*probeLobe(face.x,uv,dv,f)+w.y*probeLobe(face.y,uv,dv,f)+w.z*probeLobe(face.z,uv,dv,f);
  if(bake.origin.w==1.){return vec4f(0.,0.,0.,value.r);}
  // Probes miss fine cavities but already capture broad shadowing.
  return vec4f(value*mix(1.,visibility,.5),1.);
}
