// Public shader extension contract for game-defined procedural surfaces.
struct SurfaceInput {
  color: vec3f,
  normal: vec3f,
  roughness: f32,
  metallic: f32,
  emission: vec3f,
  cavity: f32,
  lightScale: f32,
  specScale: f32,
}
struct SurfaceContext {
  position: vec3f,
  normal: vec3f,
  uv: vec2f,
  layer: i32,
  distance: f32,
  time: f32,
  tag: f32,
  isTerrain: bool,
  isBlade: bool,
  coverWeight: f32,
}

// All channels share UV gradients, including across stochastic boundaries.
// Nearby opaque surfaces can crossfade to higher-resolution color and normal layers.
@group(0) @binding(36) var fineColor:texture_2d_array<f32>;
@group(0) @binding(37) var fineNormal:texture_2d_array<f32>;
struct SurfaceLayers { fine:i32, tiles:i32, repeatsPerMetre:f32 }
@group(0) @binding(39) var<storage,read> surfaceLayers:array<SurfaceLayers>;

struct Scan {
  color:vec3f,
  normal:vec3f, // encoded [0,1] unit tangent-space normal
  orm:vec4f,
}

fn assetVisibility(occlusion:f32)->f32 {
  return max(.18,1.-occlusion);
}

// Placement rays include the mesh itself. Count overlapping occlusion once.
fn diffuseVisibility(cavity:f32,asset:f32,placement:f32)->f32 {
  return cavity*min(asset,placement);
}

// Reconstruct unit tangent-space Z from RG slopes. Works identically for
// BC5 (2-channel) and RGBA8/BC7 normal maps.
fn unpackNormalEncoded(rgb:vec3f)->vec3f {
  let rg=rgb.rg;
  let xy=rg*2.-1.;
  let z=sqrt(max(0.,1.-dot(xy,xy)));
  return vec3f(rg,z*.5+.5);
}

fn reliefTravel(ray:vec3f,n:vec3f,worldDx:vec3f,worldDy:vec3f,dx:vec2f,dy:vec2f,depth:f32,dist:f32)->vec2f {
  let facing=abs(dot(n,ray));
  let area=dot(worldDx,cross(worldDy,n));
  if(dist>=10.||facing<=.065||abs(area)<1e-12){return vec2f(0.);}
  let slope=(dx*dot(ray,cross(worldDy,n))+dy*dot(ray,cross(n,worldDx)))/area;
  let travel=slope*depth/max(.3,facing);
  let fade=(1.-smoothstep(3.,10.,dist))*smoothstep(.065,.25,facing);
  return travel*(fade*min(1.,.016/max(.00001,length(travel))));
}

fn reliefUV(layer:i32,uv:vec2f,dx:vec2f,dy:vec2f,travel:vec2f)->vec2f {
  let footprint=max(1e-6,max(length(dx),length(dy)));
  let pixels=length(travel)/footprint;
  if(pixels<.45){return uv;}
  let lod=max(0.,log2(footprint*f32(textureDimensions(ormMaps).x)));
  let center=textureSampleLevel(ormMaps,repeatSampler,uv,layer,lod);
  let shift=travel*smoothstep(.45,1.6,pixels)*(1.-smoothstep(.1,.55,center.b));
  if(dot(shift,shift)<1e-12){return uv;}
  var prev=1.;
  var offset=-.5;
  for(var i=1;i<=6;i++){
    let t=f32(i)/6.;
    let h=textureSampleLevel(ormMaps,repeatSampler,uv+shift*(t-.5),layer,lod).a;
    let gap=1.-t-h;
    if(gap<=0.){
      offset=t-.5+gap/(6.*max(.00001,prev-gap));
      break;
    }
    prev=gap;
  }
  return uv+shift*offset;
}

fn reliefShadow(layer:i32,uv:vec2f,height:f32,dx:vec2f,dy:vec2f,travel:vec2f)->f32{
  let rise=1.-height;
  let footprint=max(1e-6,max(length(dx),length(dy)));
  let pixels=length(travel)*rise/footprint;
  if(pixels<=.65){return 0.;}
  var blocker=0.;
  for(var i=1;i<6;i++){
    let t=f32(i)/6.;
    let step=rise*t*t;
    let h=textureSampleGrad(ormMaps,repeatSampler,uv+travel*step,layer,dx,dy).a;
    blocker=max(blocker,h-height-step);
  }
  return smoothstep(.025,.16,blocker)*smoothstep(.65,2.,pixels);
}

fn scanPatch(layer:i32,source:vec2f,dx:vec2f,dy:vec2f,travel:vec2f)->Scan {
  return scanAt(layer,reliefUV(layer,source,dx,dy,travel),dx,dy);
}
fn scanAt(layer:i32,uv:vec2f,dx:vec2f,dy:vec2f)->Scan {
  let orm=textureSampleGrad(ormMaps,repeatSampler,uv,layer,dx,dy);
  return scanAppearance(layer,uv,dx,dy,orm);
}
fn scanBase(layer:i32,uv:vec2f,dx:vec2f,dy:vec2f,orm:vec4f)->Scan {
  let color=textureSampleGrad(baseMaps,repeatSampler,uv,layer,dx,dy).rgb;
  let normal=unpackNormalEncoded(textureSampleGrad(normalMaps,repeatSampler,uv,layer,dx,dy).rgb);
  return Scan(color,normal,orm);
}
fn scanAppearance(layer:i32,uv:vec2f,dx:vec2f,dy:vec2f,orm:vec4f)->Scan {
  let fine=surfaceLayers[layer].fine;
  var weight=0.;
  var color=vec3f(0.);
  var normal=vec3f(0.);
  if(fine!=-1){
    let span=vec2f(length(dx),length(dy));
    let texels=max(min(span.x,span.y),.25*max(span.x,span.y))*f32(textureDimensions(baseMaps).x);
    weight=1.-smoothstep(.65,1.1,texels);
    var coord=uv;
    var scale=1.;
    var slice=fine;
    // Streamed layers store an 8-bit fade above the 16-bit slice index.
    // @stream slice=fine&65535;
    // @stream weight*=f32(fine>>16u)/255.;
    if(fine< -1){
      let tile=-2-fine;
      slice=tile/4;
      scale=.5;
      let q=fract(uv);
      let edge=min(q,1.-q);
      weight*=smoothstep(.005,.01,min(edge.x,edge.y));
      coord=(q+vec2f(f32(tile%2),f32((tile/2)%2)))*scale;
    }
    if(weight>0.){
      color=textureSampleGrad(fineColor,repeatSampler,coord,slice,dx*scale,dy*scale).rgb;
      normal=unpackNormalEncoded(textureSampleGrad(fineNormal,repeatSampler,coord,slice,dx*scale,dy*scale).rgb);
      if(weight>=1.){return Scan(color,normal,orm);}
    }
  }
  let base=scanBase(layer,uv,dx,dy,orm);
  return Scan(mix(base.color,color,weight),mix(base.normal,normal,weight),orm);
}

fn scanOffset(cell:vec2f)->vec2f {
  let p=fract(cell.xyx*vec3f(.1031,.103,.0973));
  let q=p+dot(p,p.yzx+33.33);
  return fract((q.xx+q.yz)*q.zy);
}

fn scanSurface(layer:i32,coord:vec2f,dx:vec2f,dy:vec2f,stochastic:bool,travel:vec2f)->Scan {
  let flip=vec2f(1.,-1.);
  if(!stochastic){return scanPatch(layer,coord*flip,dx,dy,travel);}
  let skew=vec2f(coord.x-coord.y*.57735027,coord.y*1.15470054)*1.45;
  let cell=floor(skew);
  let f=fract(skew);
  let u=step(1.,f.x+f.y);
  let t=mix(f,1.-f,u);
  var w=max(vec3f(1.-t.x-t.y,t),vec3f(0.));
  w*=w;
  w*=w;
  w=select(vec3f(0.),w,w>=vec3f(dot(w,vec3f(1.))/512.));
  w/=dot(w,vec3f(1.));
  let corners=array<vec2f,3>(vec2f(u),vec2f(1.-u,u),vec2f(u,1.-u));
  var s=Scan();
  for(var i=0;i<3;i++){
    if(w[i]>0.){
      let tap=scanPatch(layer,(coord+scanOffset(cell+corners[i]))*flip,dx,dy,travel);
      s.color+=tap.color*w[i];
      s.normal+=tap.normal*w[i];
      s.orm+=tap.orm*w[i];
    }
  }
  return s;
}

fn scanWeather(p:vec3f,amount:f32)->f32 {
  if(amount<=0.){return 0.;}
  let field=sin(dot(p,vec3f(.24,.12,.15))+.8)
    +.7*sin(dot(p,vec3f(-.31,.36,.2)))
    +.45*sin(dot(p,vec3f(.41,.29,-.55))+2.);
  return clamp(.77*field,-1.,1.)*amount;
}

struct TileDetail { slope:vec3f, finish:vec2f }
fn projectedDetail(layer:i32,mask:vec2f,p:vec3f,n:vec3f,dx:vec3f,dy:vec3f)->TileDetail {
  var weights=n*n;
  weights*=weights;
  weights*=weights;
  weights/=dot(weights,vec3f(1.));
  var result=TileDetail();
  for(var axis=0;axis<3;axis++){
    if(weights[axis]<.003){continue;}
    let u=(axis+1)%3;
    let v=(axis+2)%3;
    let uv=vec2f(p[u],-p[v]);
    let gx=vec2f(dx[u],-dx[v]);
    let gy=vec2f(dy[u],-dy[v]);
    let slopes=textureSampleGrad(normalMaps,repeatSampler,uv,layer,gx,gy)-.5;
    let finish=textureSampleGrad(ormMaps,repeatSampler,uv,layer,gx,gy)-.5;
    let w=mask*weights[axis];
    let xy=slopes.xy*w.x+slopes.zw*w.y;
    result.slope[u]+=xy.x;
    result.slope[v]+=xy.y;
    result.finish+=finish.xy*w.x+finish.zw*w.y;
  }
  return result;
}
