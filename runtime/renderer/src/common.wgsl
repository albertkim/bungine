// Four rotated hardware PCF taps share sixteen depth comparisons.
fn shadowVisibility(map:texture_depth_2d_array,layer:u32,clip:vec4f)->f32 {
  if(clip.z<0.||clip.z>1.){return 1.;}
  let st=clip.xy*vec2f(.5,-.5)+.5;
  let d=clip.z-.00009;
  const r=.00068;
  let lit=textureSampleCompareLevel(map,pcf,st+vec2f(-.38*r,-.92*r),layer,d)
         +textureSampleCompareLevel(map,pcf,st+vec2f(.92*r,-.38*r),layer,d)
         +textureSampleCompareLevel(map,pcf,st+vec2f(.38*r,.92*r),layer,d)
         +textureSampleCompareLevel(map,pcf,st+vec2f(-.92*r,.38*r),layer,d);
  return mix(lit*.25,mix(1.,.23,frame.right.w),smoothstep(.88,1.,max(abs(clip.x),abs(clip.y))));
}

fn lightClip(p:vec3f) -> vec4f {
  let q=vec3f(dot(p,frame.across.xyz),dot(p,frame.high.xyz),dot(p,frame.sun.xyz))-frame.shadow.xyz;
  return vec4f(q.xy/vec2f(frame.shadow.w,frame.coverage.x),.5-q.z/(frame.coverage.y*2.),1.);
}
fn shadowPoint(p:vec3f,n:vec3f)->vec4f {
  return lightClip(p+n*max(frame.shadow.w,frame.coverage.x)*.00095);
}

@vertex fn caster(@builtin(vertex_index) v:u32,@builtin(instance_index) i:u32) -> @builtin(position) vec4f {
  return lightClip(cube(v,i).world);
}

// Isolate the rays blocked only by foliage.
fn leafSun(point:vec4f,visibility:f32)->f32 {
  if(visibility>=.999||frame.localShadows.z==0.){return 0.;}
  return .105*max(0.,shadowVisibility(distantDepth,u32(frame.localShadows.y),point)-visibility);
}

fn sunVisibility(receiver:vec3f,biasNormal:vec3f)->vec2f {
  let sun=frame.sun.xyz;
  var visibility=1.;
  var throughLeaves=0.;
  let lightPoint=shadowPoint(receiver,biasNormal);
  let edge=max(abs(lightPoint.x),abs(lightPoint.y));
  let blendFar=select(0.,smoothstep(.73,.88,max(edge,abs(2.*lightPoint.z-1.))),frame.localShadows.y>0.);
  if(blendFar<1.){
    visibility=shadowVisibility(sunDepth,0u,lightPoint);
    throughLeaves=leafSun(lightPoint,visibility);
  }
  var landscapeWeight=blendFar;
  if(blendFar>0.&&frame.localShadows.y>1.){
    let mid=midFrame.shadow;
    let point=receiver+biasNormal*mid.w*.00095;
    let q=vec3f(dot(point,frame.across.xyz),dot(point,frame.high.xyz),dot(point,sun))-mid.xyz;
    let clip=vec4f(q.xy/mid.w,.5-q.z/(2.*midFrame.coverage.y),1.);
    let edgeMid=max(max(abs(clip.x),abs(clip.y)),abs(2.*clip.z-1.));
    landscapeWeight*=smoothstep(.68,.88,edgeMid);
    if(edgeMid<.88){
      visibility=mix(visibility,shadowVisibility(distantDepth,0u,clip),blendFar);
    }
  }
  if(landscapeWeight>0.){
    let far=distantFrame.shadow;
    let bounds=distantFrame.coverage.xy;
    let point=receiver+biasNormal*max(far.w,bounds.x)*.00096;
    let q=vec3f(dot(point,distantFrame.across.xyz),dot(point,distantFrame.high.xyz),dot(point,sun))-far.xyz;
    let clip=vec4f(q.xy/vec2f(far.w,bounds.x),.5-q.z/(2.*bounds.y),1.);
    visibility=mix(visibility,shadowVisibility(distantDepth,u32(frame.localShadows.y)-1u,clip),landscapeWeight);
  }
  return vec2f(visibility,throughLeaves*(1.-blendFar));
}

// Integrate a periodic line over an approximate pixel footprint in each
// direction. Fade before Nyquist independently on the two axes.
fn gridCoverage(uv:vec2f,stepSize:vec2f,width:f32) -> f32 {
  let distance = abs(fract(uv+.5)-.5)/stepSize;
  let coverage = max(vec2f(0.),min(vec2f(width),(.5+.5*width)-distance));
  let line = coverage*(1.-smoothstep(vec2f(.09),vec2f(.34),stepSize));
  return line.x+line.y-line.x*line.y;
}

fn roomProbes(p:vec3f,room:f32)->ReflectionPair {
  var a=0u;
  var b=0u;
  var first=1e30;
  var second=1e30;
  for(var i=0u;i<u32(reflectionLayout.info.x);i++){
    let probe=reflectionLayout.probes[i];
    if(probe.origin.w!=room){continue;}
    let d=p-probe.origin.xyz;
    let dist=dot(d,d);
    if(dist<first){second=first;b=a;first=dist;a=i;}
    else if(dist<second){second=dist;b=i;}
  }
  if(second>=1e29){return ReflectionPair(a,a,0.);}
  let anchor=reflectionLayout.probes[a].origin.xyz;
  let line=reflectionLayout.probes[b].origin.xyz-anchor;
  let t=dot(p-anchor,line)/max(dot(line,line),.0001);
  return ReflectionPair(a,b,smoothstep(0.,1.,t));
}

fn reflectionPair(p:vec3f)->ReflectionPair {
  if(reflectionLayout.info.x==0.){return ReflectionPair(0u,0u,0.);}
  var room=0.;
  var best=1e30;
  for(var i=0u;i<u32(reflectionLayout.info.x);i++){
    let probe=reflectionLayout.probes[i];
    let outside=p-clamp(p,probe.lo.xyz,probe.hi.xyz);
    let d=dot(outside,outside);
    if(d>0.&&probe.lo.w==0.){continue;}
    if(d<best){best=d;room=probe.origin.w;}
    if(d==0.){break;}
  }
  if(room==0.){return ReflectionPair(0u,0u,0.);}
  for(var i=0u;i<u32(reflectionLayout.info.y);i++){
    let portal=reflectionLayout.portals[i];
    let a=portal.lo.w;
    let b=portal.hi.w;
    if(room!=a&&room!=b){continue;}
    let span=portal.hi.xyz-portal.lo.xyz;
    let axis=select(select(2u,1u,span.y<span.z),0u,span.x<min(span.y,span.z));
    var gap=min(p-portal.lo.xyz,portal.hi.xyz-p);
    let depth=max(0.,-gap[axis]);
    gap[axis]=1.;
    let edge=min(gap.x,min(gap.y,gap.z));
    if(depth>=2.||edge<=0.){continue;}
    let other=select(a,b,room==a);
    let weight=.5*(1.-smoothstep(0.,2.,depth))*smoothstep(0.,.35,edge);
    return ReflectionPair(roomProbes(p,room).a,roomProbes(p,other).a,weight);
  }
  return roomProbes(p,room);
}

fn reflectionRay(i:u32,p:vec3f,ray:vec3f)->vec3f {
  let probe=reflectionLayout.probes[i];
  let flip=vec3f(1.,1.,-1.);
  if(reflectionLayout.info.x==0.||probe.lo.w>0.){return ray*flip;}
  let face=select(probe.lo.xyz,probe.hi.xyz,ray>=vec3f(0.));
  let t=select(abs(face-p)/max(abs(ray),vec3f(.00001)),vec3f(1e8),abs(ray)<vec3f(.00001));
  let hit=p+ray*min(t.x,min(t.y,t.z));
  return (hit-probe.origin.xyz)*flip;
}

fn localReflection(pair:ReflectionPair,p:vec3f,ray:vec3f,mip:f32)->vec3f {
  let a=textureSampleLevel(panorama,glossySampler,reflectionRay(pair.a,p,ray),i32(pair.a),mip).rgb;
  if(pair.blend<=0.){return a;}
  let b=textureSampleLevel(panorama,glossySampler,reflectionRay(pair.b,p,ray),i32(pair.b),mip).rgb;
  return mix(a,b,pair.blend);
}

fn rotate(p:vec3f,q:vec4f) -> vec3f {
  return p+2.*cross(q.xyz,cross(q.xyz,p)+q.w*p);
}

@vertex fn screen(@builtin(vertex_index) i:u32) -> @builtin(position) vec4f {
  return vec4f(array<vec2f,3>(vec2f(-1,-1),vec2f(3,-1),vec2f(-1,3))[i],1.,1.);
}

fn coverageMask(coverage:f32)->u32 {
  if(msaaSamples==1){return select(0u,1u,coverage>=.5);}
  return array<u32,5>(0u,1u,9u,13u,15u)[u32(coverage*4.+.5)];
}

fn surfaceNormal(n:vec3f,eye:vec3f,response:SurfaceResponse)->vec3f {
  return select(n,-n,response.twoSided&&dot(n,eye)<0.);
}

// lights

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

fn localClip(p:vec3f)->vec4f{
  let delta=p-frame.eye.xyz;
  let face=u32(frame.eye.w);
  let axis=face%3u;
  let w=delta[axis]*select(1.,-1.,face>=3u);
  return vec4f(delta[(axis+1u)%3u],-delta[(axis+2u)%3u],w-localNear,w);
}

@vertex fn localCaster(@builtin(vertex_index) v:u32,@builtin(instance_index) i:u32)->@builtin(position) vec4f{
  return localClip(cube(v,i).world);
}

fn localVisibility(delta:vec3f,layer:i32)->f32{
  let ad=abs(delta);
  let axis=select(select(0u,1u,ad.y>ad.x),2u,ad.z>max(ad.x,ad.y));
  let w=ad[axis];
  if(w<=localNear){return 1.;}
  let coord=vec2f(delta[(axis+1u)%3u],delta[(axis+2u)%3u])/w*.5+.5;
  let tile=vec2f(f32(axis),select(0.,1.,delta[axis]<0.));
  let border=1.5/f32(textureDimensions(localDepth).x);
  let uv=(tile+clamp(coord,vec2f(border),vec2f(1.-border)))/vec2f(3.,2.);
  return textureSampleCompareLevel(localDepth,pcf,uv,layer,1.-localNear/(w-.002));
}

// Integral of a knee-high layer that fades smoothly to zero at 65 cm.
fn fogColumn(y:f32)->f32{
  let u=clamp((.65-y)/.4,0.,1.);
  return max(.25-y,0.)+.4*u*u*u*(1.-.5*u);
}

fn fogTransmission(dy:f32,travel:f32)->f32{
  let y=frame.eye.y;
  let end=y+dy*travel;
  if(!groundFogEnabled()||min(y,end)>=.65){return 1.;}
  let column=abs(fogColumn(y)-fogColumn(end));
  let mean=select(column/max(.001,abs(y-end)),1.-smoothstep(.25,.65,y),abs(y-end)<.001);
  return exp(-.018*mean*travel);
}

// Integrate only the visible part of the spot cone. From the light, points
// on the ray sweep an angle around the closest point. Equal angular steps
// concentrate samples near the source, where irradiance changes fastest.
fn spotScatter(light:LocalEmitter,ray:vec3f,distanceToSurface:f32)->vec3f{
  let offset=frame.eye.xyz-light.centerInvRange2.xyz;
  let along=-dot(offset,ray);
  let side=offset+along*ray;
  let r=max(length(side),.001);
  let axis=light.axisOuter.xyz;
  let projection=vec2f(dot(axis,side/r),dot(axis,ray));
  let magnitude=length(projection);
  if(magnitude<=light.axisOuter.w||r*r*light.centerInvRange2.w>=1.){return vec3f(0.);}
  let angle=atan2(projection.y,projection.x);
  let halfAngle=acos(light.axisOuter.w/magnitude);
  let rangeHalf=acos(min(1.,r*sqrt(light.centerInvRange2.w)));
  let start=max(max(angle-halfAngle,-rangeHalf),atan2(-along,r));
  let end=min(min(angle+halfAngle,rangeHalf),atan2(distanceToSurface-along,r));
  if(end<=start){return vec3f(0.);}
  let step=(end-start)/12.;
  var integral=0.;
  for(var i=0;i<12;i++){
    let t=along+r*tan(start+(f32(i)+.5)*step);
    let delta=offset+ray*t;
    let d2=max(dot(delta,delta),1e-7);
    let relative=d2*light.centerInvRange2.w;
    if(relative>=1.){continue;}
    let dir=delta*inverseSqrt(d2);
    let cone=smoothstep(light.axisOuter.w,light.acrossInner.w,dot(dir,axis));
    if(cone<=0.){continue;}
    let falloff=1.-relative*relative;
    let phase=.00065+.0025*pow(max(0.,-dot(ray,dir)),4.);
    var visibility=1.;
    if(light.emissionShadow.w>0.){visibility=localVisibility(delta,i32(light.halfSize.z));}
    integral+=cone*falloff*falloff*visibility*phase*fogTransmission(ray.y,t)*d2/(d2+.06);
  }
  return localEmission(light)*(integral*step/r)*light.halfSize.w;
}

// Illuminate the existing front face only within the fixture's lens volume.
// Spotlights use acrossInner.xyz for the lens instead of a rectangle axis.
fn lensEmission(world:vec3f,normal:vec3f,pixel:f32)->vec3f{
  var result=vec3f(0.);
  for(var i=0u;i<4u;i++){
    if(frame.beams[i]==0.){break;}
    if(frame.high.w<0.&&abs(frame.beams[i])>localGrid.scale.w){continue;}
    let light=localEmitters[u32(abs(frame.beams[i]))-1u];
    let lens=light.acrossInner.xyz;
    let axis=light.axisOuter.xyz;
    if(lens.z<=0.||dot(normal,axis)<.8){continue;}
    let offset=world-light.centerInvRange2.xyz;
    let depth=-dot(offset,axis);
    if(depth<0.||depth>lens.z){continue;}
    let across=normalize(cross(axis,select(vec3f(0.,1.,0.),vec3f(0.,0.,1.),abs(axis.y)>.99)));
    let uv=vec2f(dot(offset,across),dot(offset,cross(across,axis)));
    let edge=abs(uv)-.5*lens.xy;
    let mask=1.-smoothstep(-pixel,pixel,max(edge.x,edge.y));
    result+=localEmission(light)*(mask*.035);
  }
  return result;
}

fn spotlightScatter(ray:vec3f,dist:f32)->vec3f{
  var light=vec3f(0.);
  for(var i=0u;i<4u;i++){
    if(frame.beams[i]>0.){light+=spotScatter(localEmitters[u32(frame.beams[i])-1u],ray,dist);}
  }
  return light;
}

fn transmittedLight(response:SurfaceResponse,n:vec3f,v:vec3f,l:vec3f)->f32{
  if(response.transmission<=0.){return 0.;}
  let forward=max(-dot(v,l),0.);
  return response.transmission*max(-dot(n,l),0.)*(.28+.72*pow(forward,4.));
}

fn receiverNormal(response:SurfaceResponse,n:vec3f,l:vec3f)->vec3f{
  return select(n,-n,(response.twoSided||response.transmission>0.)&&dot(n,l)<0.);
}

fn reflectanceAtNormal(base:vec3f,metal:f32,reflectance:f32)->vec3f{
  return mix(vec3f(reflectance),base,metal);
}

fn environmentFresnel(f0:vec3f,rough:f32,nv:f32)->vec3f{
  return mix(f0,max(vec3f(1.-rough),f0),pow(1.-nv,5.));
}

fn ltcEdge(a:vec3f,b:vec3f)->vec3f{
  let x=clamp(dot(a,b),-1.,1.);
  let y=abs(x);
  let weight=(.8543985+y*(.4965155+.0145206*y))/(3.417594+y*(4.1616724+y));
  return cross(a,b)*select(.5*inverseSqrt(max(1e-7,1.-x*x))-weight,weight,x>0.);
}

fn ltcRectangle(transform:mat3x3f,center:vec3f,u:vec3f,w:vec3f)->f32{
  let p=transform*center;
  let x=transform*u;
  let y=transform*w;
  let a=normalize(p+x-y);
  let b=normalize(p-x-y);
  let c=normalize(p-x+y);
  let d=normalize(p+x+y);
  let f=ltcEdge(a,b)+ltcEdge(b,c)+ltcEdge(c,d)+ltcEdge(d,a);
  return max(0.,(dot(f,f)+f.z)/(1.+length(f)));
}

fn localLighting(p:vec3f,normal:vec3f,n:vec3f,v:vec3f,baseColor:vec3f,rough:f32,metal:f32,response:SurfaceResponse,shelter:f32)->vec3f{
  let words=u32(localGrid.lowerWords.w);
  if(words==0u){return vec3f(0.);}
  let cell=(p-localGrid.lowerWords.xyz)*localGrid.scale.xyz;
  if(any(cell<vec3f(0.))||any(cell>=vec3f(256.))){return vec3f(0.);}
  let start=(vec3u(cell)+vec3u(0,256,512))*words;
  var total=vec3f(0.);
  for(var i=0u;i<words;i++){
    var bits=localMasks[start.x+i]&localMasks[start.y+i]&localMasks[start.z+i];
    while(bits!=0u){
      let index=i*32u+firstTrailingBit(bits);
      bits&=bits-1u;
      if(frame.high.w<0. && index>=u32(localGrid.scale.w)){break;}
      total+=localContribution(localEmitters[index],p,normal,n,v,baseColor,rough,metal,response,shelter);
    }
  }
  return total;
}

// presentation

fn fourTap(p:vec2f)->vec3f {
  let dx=1./vec2f(textureDimensions(image));
  let uv=p*2.*dx;
  let r=dx*.81;
  return .25*(textureSampleLevel(image,linearFilter,uv-r,0.).rgb+
    textureSampleLevel(image,linearFilter,uv+r,0.).rgb+
    textureSampleLevel(image,linearFilter,uv+vec2f(-r.x,r.y),0.).rgb+
    textureSampleLevel(image,linearFilter,uv+vec2f(r.x,-r.y),0.).rgb);
}

@fragment fn prefilter(@builtin(position) p:vec4f)->@location(0) vec4f {
  let c=fourTap(p.xy);
  let energy=max(c.r,max(c.g,c.b))*exp2(frame.air.w+meterIn[0]);
  return vec4f(c*smoothstep(1.25,3.,energy),1.);
}

@fragment fn reduce(@builtin(position) p:vec4f)->@location(0) vec4f {
  return vec4f(fourTap(p.xy),1.);
}

fn encodeSRGB(c:vec3f)->vec3f {
  return select(12.92*c,1.055*pow(max(c,vec3f(0.)),vec3f(1./2.4))-.055,c>vec3f(.0031308));
}

fn film(x:vec3f)->vec3f {
  let t=max(x-.001,vec3f(0.));
  let curve=t*(1.55*t+.232)/(t*(1.52*t+.89)+.21);
  let y=luminance(curve);
  let graded=mix(vec3f(y),curve,1.04-.21*smoothstep(.57,1.,y));
  let white=mix(vec3f(.935,1.,1.065),vec3f(1.032,1.002,.963),smoothstep(.03,.68,y));
  let balanced=graded*white;
  let chroma=mix(vec3f(luminance(balanced)),balanced,frame.grade.y);
  let c=clamp((chroma-.18)*frame.grade.x+.18,vec3f(0.),vec3f(1.));
  return encodeSRGB(c);
}

// air

fn airNoise(uv:vec2f) -> f32 {
  let ij=floor(uv);
  let t=fract(uv);
  let blend=t*t*(3.-2.*t);
  let x=vec4f(ij.x,ij.x+1.,ij.x,ij.x+1.);
  let y=vec4f(ij.y,ij.y,ij.y+1.,ij.y+1.);
  var p=fract(x*.1031+y*.11369);
  var q=fract(y*.13787-x*.1099);
  let r=p*(q+19.19)+q*(p+17.17);
  p+=r;
  q+=r;
  let corners=fract((p+q)*p);
  return mix(mix(corners.x,corners.y,blend.x),
             mix(corners.z,corners.w,blend.x),blend.y);
}

fn airOctave(p:vec2f) -> vec2f {
  return vec2f(.8*p.x+.6*p.y,.8*p.y-.6*p.x)*2.12+vec2f(11.9,6.28);
}

fn billows(p:vec2f) -> f32 {
  let q=airOctave(p);
  let r=airOctave(q);
  return .56*airNoise(p)+.29*airNoise(q)+.15*airNoise(r);
}

fn canopyClip(p:vec3f)->vec4f {
  let q=p-floor(frame.eye.xyz/32.+.5)*32.;
  return vec4f(dot(q,frame.across.xyz)/64.,dot(q,frame.high.xyz)/64.,.5-dot(q,frame.sun.xyz)/256.,1.);
}

@vertex fn canopyCaster(@builtin(vertex_index) v:u32,@builtin(instance_index) i:u32)->@builtin(position) vec4f {
  return canopyClip(cube(v,i).world);
}

fn filteredVolume(uv:vec2f,dist:f32)->vec3f {
  return filteredVolumeAtDepth(uv,min(68.,dist));
}

fn filteredVolumeAtDepth(uv:vec2f,z:f32)->vec3f {
  let size=vec2i(textureDimensions(volumeImage));
  let p=uv*vec2f(size)-.5;
  var sum=vec3f(0.);
  var weight=0.;
  for(var y=-1;y<=1;y++){for(var x=-1;x<=1;x++){
    let site=vec2i(round(p))+vec2i(x,y);
    let v=textureLoad(volumeImage,clamp(site,vec2i(0),size-1),0);
    let delta=vec2f(site)-p;
    let depthError=(z-v.a)/max(.12,.052*z);
    let w=exp(-dot(delta,delta)*.92)*(.001+exp(-depthError*depthError));
    let limit=min(1.,z/max(v.a,.01));
    sum+=v.rgb*w*limit*limit;
    weight+=w;
  }}
  return sum/weight;
}

// water

fn waterUV(p:vec3f)->vec2f {
  let z=dot(p,frame.forward.xyz);
  let xy=vec2f(dot(p,frame.right.xyz),dot(p,frame.up.xyz))/(frame.lens.xy*max(z,.0001));
  return .5+vec2f(.5,-.5)*(xy+frame.jitter.xy);
}

fn waterRipple(p:vec2f,time:f32,footprint:f32)->vec2f {
  let flow=p-vec2f(.026,.34)*time;
  let swell=airNoise(flow*vec2f(1.28,.96)+time*.13);
  let q=flow*vec2f(3.7,7.4)+swell*1.85;
  let a=vec2f(airNoise(q),airNoise(q+vec2f(19.83,7.91)))-.5;
  let r=vec2f(q.y+q.x*.84,q.y*.65-q.x)*1.87+vec2f(.57,-.62)*time;
  let b=vec2f(airNoise(r),airNoise(r+vec2f(-1.3,4.7)))-.5;
  return a*vec2f(.123,.169)*(.42+.58*(1.-smoothstep(.04,.26,footprint)))
        + b*vec2f(.11,.13)*(1.-smoothstep(.015,.12,footprint));
}

fn waterFresnel(cosine:f32)->f32 {
  return .0204+.9796*pow(1.-clamp(cosine,0.,1.),5.);
}

fn waterGlint(n:vec3f,sun:vec3f,view:vec3f,nv:f32,key:f32,a2:f32)->vec3f {
  let halfDir=normalize(sun+view+vec3f(.00001));
  let nl=max(dot(n,sun),0.);
  let nh=max(dot(n,halfDir),0.);
  let d=nh*nh*(a2-1.)+1.;
  let smith=.5/max(.001,nl*sqrt(nv*nv*(1.-a2)+a2)+nv*sqrt(nl*nl*(1.-a2)+a2));
  let highlight=nl*smith*waterFresnel(dot(halfDir,view))*a2/(3.14159*d*d);
  return vec3f(1.23,1.064,.86)*key*min(6.,highlight);
}
