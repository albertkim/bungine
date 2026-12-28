struct LocalGrid { lowerWords:vec4f, scale:vec4f }
struct LocalEmitter {
  centerInvRange2:vec4f, emissionShadow:vec4f, axisOuter:vec4f,
  acrossInner:vec4f, halfSize:vec4f, reflection:vec4f,
}
fn localEmission(light:LocalEmitter)->vec3f{
  return select(light.emissionShadow.rgb,light.reflection.rgb,frame.high.w<0.);
}
@group(0) @binding(21) var<uniform> localGrid:LocalGrid;
@group(0) @binding(22) var<storage,read> localEmitters:array<LocalEmitter>;
@group(0) @binding(23) var<storage,read> localMasks:array<u32>;
@group(0) @binding(24) var localDepth:texture_depth_2d_array;

const localNear=.025;

@vertex fn meshLocalCaster(v:VertexData,@builtin(instance_index) i:u32)->ShadowVertex{
  return ShadowVertex(localClip(instancePosition(v.pos,i,frame.grade.w)),v.uv,i);
}

fn groundFogEnabled()->bool{
  return frame.effects.y>0.;
}

struct SurfaceResponse {
  reflectance:f32,
  reflectivity:f32,
  transmission:f32,
  twoSided:bool,
}
fn surfaceResponse(obj:Instance)->SurfaceResponse{
  return SurfaceResponse(.038,obj.response.z,obj.response.x,obj.response.y>0.);
}

struct DirectLobe { fresnel:vec3f, specular:vec3f }

fn directLobe(n:vec3f,v:vec3f,h:vec3f,nl:f32,rough:f32,f0:vec3f,response:SurfaceResponse,limit:f32)->DirectLobe{
  let nh=clamp(dot(n,h),0.,1.);
  let nv=clamp(dot(n,v),0.,1.);
  let vh=clamp(dot(v,h),0.,1.);
  let a2=rough*rough*rough*rough;
  let q=nh*nh*(a2-1.)+1.;
  let k=(rough+1.)*(rough+1.)*.125;
  let d=a2/max(1e-8,q*q);
  let smith=.25/max(.001,mix(nl,1.,k)*mix(nv,1.,k));
  let f=saturate(response.reflectivity*mix(f0,vec3f(1.),pow(1.-vh,5.)));
  return DirectLobe(f,f*min(limit,d*smith));
}
fn localLobe(n:vec3f,v:vec3f,l:vec3f,baseColor:vec3f,rough:f32,metal:f32,response:SurfaceResponse)->vec3f{
  let h=normalize(l+v+vec3f(1e-7));
  let nl=clamp(dot(n,l),0.,1.);
  let lobe=directLobe(n,v,h,nl,rough,reflectanceAtNormal(baseColor,metal,response.reflectance),response,32.);
  return (nl*(1.-lobe.fresnel)+transmittedLight(response,n,v,l))*(1.-metal)*baseColor+nl*lobe.specular;
}

override useLtc:bool=false;
override referenceArea:bool=false;
@group(0) @binding(46) var areaTables:texture_2d_array<f32>;

fn rectangleLight(n:vec3f,v:vec3f,center:vec3f,u:vec3f,w:vec3f,base:vec3f,rough:f32,metal:f32,response:SurfaceResponse)->vec3f{
  let nv=clamp(dot(n,v),0.,1.);
  let plane=v-n*dot(n,v);
  let axis=select(vec3f(0.,1.,0.),vec3f(1.,0.,0.),abs(n.y)>.9);
  let tangent=normalize(select(plane,cross(axis,n),dot(plane,plane)<1e-8));
  let basis=transpose(mat3x3f(tangent,cross(n,tangent),n));
  let uv=(vec2f(clamp(rough,0.,1.),sqrt(1.-nv))*63.+.5)/64.;
  let m=textureSampleLevel(areaTables,glossySampler,uv,0,0.);
  let fit=textureSampleLevel(areaTables,glossySampler,uv,1,0.).xy;
  let inverseLobe=mat3x3f(vec3f(m.x,0.,m.y),vec3f(0.,1.,0.),vec3f(m.z,0.,m.w));
  let f0=reflectanceAtNormal(base,metal,response.reflectance);
  let glossy=response.reflectivity*(f0*fit.x+(1.-f0)*fit.y)*ltcRectangle(inverseLobe*basis,center,u,w);
  let matte=(1.-saturate(response.reflectivity*f0))*(1.-metal)*base*ltcRectangle(basis,center,u,w);
  return matte+glossy;
}

fn localContribution(light:LocalEmitter,p:vec3f,normal:vec3f,n:vec3f,v:vec3f,baseColor:vec3f,rough:f32,metal:f32,response:SurfaceResponse,shelter:f32)->vec3f{
  let center=light.centerInvRange2.xyz-p;
  let d2=dot(center,center);
  let relative=d2*light.centerInvRange2.w;
  if(relative>=1.||d2<1e-8){return vec3f(0.);}
  let facing=dot(-center,light.axisOuter.xyz)*inverseSqrt(d2);
  let cone=smoothstep(light.axisOuter.w,light.acrossInner.w,facing);
  let area=light.halfSize.x>0.;
  if(cone<=0.||(area&&facing<=0.)){return vec3f(0.);}
  var visibility=1.-.72*shelter;
  let frontOnly=response.transmission<=0.;
  if(light.emissionShadow.w>.5){
    if(frontOnly&&dot(n,center)<=-length(light.halfSize.xy)){return vec3f(0.);}
    visibility=localVisibility(-center+receiverNormal(response,normal,center)*.004,i32(light.halfSize.z));
    if(visibility<=0.){return vec3f(0.);}
  }
  let r=1.-relative*relative;
  let power=localEmission(light)*(r*r*cone*visibility);
  let across=light.acrossInner.xyz;
  let down=cross(light.axisOuter.xyz,across);
  let extent=light.halfSize.xy;
  let standardArea=area&&response.transmission<=0.;
  if(useLtc&&standardArea){
    if(dot(n,center)+dot(abs(vec2f(dot(n,across),dot(n,down))),extent)<=0.){return vec3f(0.);}
    let flux=power*(3.14159265/(4.*extent.x*extent.y));
    return flux*rectangleLight(n,v,center,across*extent.x,down*extent.y,baseColor,rough,metal,response);
  }
  let dense=referenceArea&&standardArea;
  let taps=select(select(1u,4u,area),64u,dense);
  var sum=vec3f(0.);
  for(var j=0u;j<taps;j++){
    let st=select((vec2f(f32(j&1u),f32(j>>1u))*2.-1.)*extent*.57735027,
      ((vec2f(f32(j%8u),f32(j/8u))+.5)*.25-1.)*extent,dense);
    let delta=center+across*st.x+down*st.y;
    let distance2=max(.00001,dot(delta,delta));
    let direction=delta*inverseSqrt(distance2);
    if(frontOnly&&dot(n,direction)<=0.){continue;}
    let cosine=select(1.,max(0.,dot(-direction,light.axisOuter.xyz)),area);
    let falloff=cosine/(distance2+select(.018+.24*extent.x*extent.y,0.,dense));
    let perceptual=min(1.,sqrt(rough*rough+(.0003+.065*extent.x*extent.y)/(distance2+.01)));
    sum+=localLobe(n,v,direction,baseColor,select(perceptual,rough,dense),metal,response)*falloff;
  }
  return power*sum/f32(taps);
}
