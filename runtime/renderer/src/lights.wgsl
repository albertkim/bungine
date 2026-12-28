// Model 0 is standard, 1 skin, 2 eye, 3 hair.
struct SurfaceResponse {
  model:f32,
  reflectance:f32,
  diffusion:f32,
  strand:vec3f,
  specular:bool,
  fresnel:bool,
  reflectivity:f32,
  transmission:f32,
  twoSided:bool,
}
fn surfaceResponse(obj:Instance,model:f32,controls:vec4f,specular:bool,fresnel:bool)->SurfaceResponse{
  let gain=select(obj.response.z*controls.z,1.,controls.z<0.||obj.response.z==1.);
  return SurfaceResponse(model,.038,0.,vec3f(0.),specular,fresnel,gain,
    obj.response.x*controls.x,obj.response.y*controls.y>0.);
}
// Widen the red lobe at the terminator and normalize each channel over the hemisphere.

fn skinIrradiance(cosine:f32,width:f32)->vec3f{
  let wrap=vec3f(.42,.17,.09)*width;
  return max(vec3f(0.),vec3f(cosine)+wrap)/((1.+wrap)*(1.+wrap));
}
// Two shifted longitudinal lobes in the groom's local flow frame.
fn fiberLobe(axis:vec3f,h:vec3f,n:vec3f,roughness:f32)->vec3f{
  let offset=dot(axis,h);
  let primary=offset+.085*dot(n,h);
  let secondary=offset-.19*dot(n,h);
  let strength=1.-.75*smoothstep(.57,.81,roughness);
  return strength*(vec3f(.072)*exp(-primary*primary*95.)+vec3f(.043,.028,.018)*exp(-secondary*secondary*43.));
}

// Sun and local lights share the same material response. Each source
// supplies its own irradiance, visibility and highlight limit.
struct DirectLobe { fresnel:vec3f, specular:vec3f }

fn directLobe(n:vec3f,v:vec3f,h:vec3f,nl:f32,rough:f32,f0:vec3f,response:SurfaceResponse,limit:f32)->DirectLobe{
  if(!response.specular){return DirectLobe();}
  let nh=clamp(dot(n,h),0.,1.);
  let nv=clamp(dot(n,v),0.,1.);
  let vh=clamp(dot(v,h),0.,1.);
  let a2=rough*rough*rough*rough;
  let q=nh*nh*(a2-1.)+1.;
  let k=(rough+1.)*(rough+1.)*.125;
  let d=a2/max(1e-8,q*q);
  let smith=.25/max(.001,mix(nl,1.,k)*mix(nv,1.,k));
  let f=saturate(response.reflectivity*select(f0,mix(f0,vec3f(1.),pow(1.-vh,5.)),response.fresnel));
  return DirectLobe(f,f*min(limit,d*smith));
}
fn localLobe(n:vec3f,v:vec3f,l:vec3f,baseColor:vec3f,rough:f32,metal:f32,response:SurfaceResponse)->vec3f{
  let h=normalize(l+v+vec3f(1e-7));
  let nl=clamp(dot(n,l),0.,1.);
  let lobe=directLobe(n,v,h,nl,rough,reflectanceAtNormal(baseColor,metal,response.reflectance),response,32.);
  let f=lobe.fresnel;
  if(response.model==1.){
    return skinIrradiance(dot(n,l),response.diffusion)*(1.-f)*baseColor+nl*lobe.specular;
  }
  if(response.model==3.){
    if(!response.specular){return nl*baseColor;}
    return nl*(baseColor+fiberLobe(response.strand,h,n,rough));
  }
  return (nl*(1.-f)+transmittedLight(response,n,v,l))*(1.-metal)*baseColor+nl*lobe.specular;
}
// Heitz et al., Real-Time Polygonal-Light Shading with Linearly Transformed
// Cosines. The two LUT layers encode the GGX transform and Fresnel fit.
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
  let f0=select(vec3f(0.),reflectanceAtNormal(base,metal,response.reflectance),response.specular);
  let glossy=response.reflectivity*(f0*fit.x+(1.-f0)*select(0.,fit.y,response.specular&&response.fresnel))*ltcRectangle(inverseLobe*basis,center,u,w);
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
  // One filtered depth lookup supplies center visibility for the entire
  // emitter in every evaluation mode.
  // Only approximate local visibility where no shadow map exists.
  var visibility=1.-.72*shelter;
  let frontOnly=response.model!=1.&&response.transmission<=0.;
  if(light.emissionShadow.w>.5){
    if(frontOnly&&dot(n,center)<=-length(light.halfSize.xy)){return vec3f(0.);}
    visibility=localVisibility(-center+receiverNormal(response,normal,center)*.004,i32(light.halfSize.z));
    if(visibility<=0.){return vec3f(0.);}
  }
  let r=1.-relative*relative;
  let power=localEmission(light)*(r*r*cone*visibility);
  // A one-sided rectangle distributes a fixed total flux, independent of area.
  let across=light.acrossInner.xyz;
  let down=cross(light.axisOuter.xyz,across);
  let extent=light.halfSize.xy;
  // The LTC fit is one-sided. Integrate thin sheets with the existing taps.
  let standardArea=area&&response.transmission<=0.&&response.model==0.;
  if(useLtc&&standardArea){
    if(dot(n,center)+dot(abs(vec2f(dot(n,across),dot(n,down))),extent)<=0.){return vec3f(0.);}
    // Existing light intensity absorbs Lambert's 1/pi and represents the
    // whole rectangle. Convert to radiance per unit area for integration.
    let flux=power*(3.14159265/(4.*extent.x*extent.y));
    return flux*rectangleLight(n,v,center,across*extent.x,down*extent.y,baseColor,rough,metal,response);
  }
  // Default to two-point Gauss quadrature per axis. The 8x8 midpoint
  // reference omits the sparse sampler's extra blur.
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
  var result=power*sum/f32(taps);
  if(area&&response.model==2.){
    // Intersect the reflected ray with the actual emitter. Four area
    // samples alone turn the reflection in a wet eye into four dots.
    let ray=reflect(-v,n);
    let denominator=dot(ray,light.axisOuter.xyz);
    if(denominator<-.001){
      let hit=ray*(dot(center,light.axisOuter.xyz)/denominator)-center;
      let edge=abs(vec2f(dot(hit,across),dot(hit,down)))-extent;
      let blur=.015+.026*sqrt(d2);
      let cover=1.-smoothstep(-blur,blur,max(edge.x,edge.y));
      result+=power*cover*(response.reflectance*3.14159/max(.08,4.*extent.x*extent.y));
    }
  }
  return result;
}
