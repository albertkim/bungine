struct Frame {
  eye: vec4f, // xyz, pixel width on unit view plane
  right: vec4f, // w: canopy fill
  up: vec4f, // w: low mist
  forward: vec4f,
  lens: vec4f, // half-width, half-height on unit plane, near, far
  shadow: vec4f, // light-space snapped center (across, up, sun) and half-width
  sun: vec4f, // dir xyz, intensity
  across: vec4f, // light across xyz, sky fill
  high: vec4f, // light up xyz, probe mode (-1 capturing, 0 disabled, 1 sampling)
  air: vec4f, // fog, clouds, bloom, exposure
  jitter: vec4f, // curr NDC xy, prev NDC xy
  options: vec4f, // dt, adaptation, historyReset, temporalEnabled
  oldEye: vec4f, // xyz, prevTime
  oldRight: vec4f, // xyz, oldLensX
  oldUp: vec4f, // xyz, oldLensY
  oldForward: vec4f, // xyz, reflectionIntensity
  edgeTint: vec4f,
  terrain: vec4f, // hasTerrain, waterLevel, fogStart, fogDensity
  coverage: vec4f, // shadow half-height, half-depth, distanceFog, shafts
  grade: vec4f, // contrast, saturation, skyMultiplier, currTime
  beams: vec4f, // signed 1-based spotlight indices (negative = lens only)
  contact: vec4f, // contact sun dir xyz, ssao enabled
  attenuation: vec4f, // falloff, extinction, fogQuadratic, skyOcclusionMode
  airSky: vec4f, // diffuse scatter rgb, nearScatter
  airLight: vec4f, // cloudEdge, cloudOpacity, beam, crossing
  effects: vec4f, // canopyShafts, groundFog, microshadowsScale, floorLight
  localShadows: vec4f, // sunShadows, landscapeLayers, solidSunLayer, airShadows
  skyZenith: vec4f, // zenith rgb, sunDisc
  skyHorizon: vec4f, // horizon rgb, horizonHeight
  skySunCloud: vec4f, // sunHalo rgb, groundMode (0=none, 1=studioGrid, 2=flatHorizon)
  skyCloudColor: vec4f, // cloudLit rgb, cloudScaleX
  skyGround: vec4f, // groundNear rgb, cloudScaleY
  skyGroundFar: vec4f, // groundFar rgb, cloudWindX
  skyCloudShade: vec4f, // cloudShade rgb, cloudWindY
}

struct Instance {
  center: vec4f, // xyz, coplanar rank (0..128)
  size: vec4f, // xyz, custom surfaceShader tag
  tint: vec4f, // sRGB color (or calibrated RGB scale), emissive glow
  mapping: vec4f, // mappingMode (<0 = -alphaCutoff, >0 = stochastic), macroOrDetail, normalGain, repeat (<0 = metricUV)
  material: vec4f, // roughness/offset, metallic/roughScale, layerPlus1 (-1=terrain, 0=untextured), foliageMode (-1=vcolor, 1=crown, 2=frond)
  orientation: vec4f, // current quaternion xyzw
  vegetation: vec4f, // windBend, isBlade, lightmap chart, UV offset
  cutoffs: vec4f, // mip cutout thresholds (mips 2, 4, 5, 6)
  response: vec4f, // transmission, twoSided, reflectivity, minRoughness
  prevCenter: vec4f, // previous-frame xyz, surface effect stack offset
  prevOrientation: vec4f, // previous-frame quaternion xyzw
  prevSize: vec4f, // previous-frame scale xyz, optical response model
}

@group(0) @binding(17) var baseMaps:texture_2d_array<f32>;
@group(0) @binding(18) var normalMaps:texture_2d_array<f32>;
@group(0) @binding(19) var ormMaps:texture_2d_array<f32>;
@group(0) @binding(20) var repeatSampler:sampler;
@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var<storage,read> objects: array<Instance>;
@group(0) @binding(44) var<uniform> midFrame:Frame;
@group(0) @binding(34) var distantDepth:texture_depth_2d_array;
@group(0) @binding(35) var<uniform> distantFrame:Frame;
@group(0) @binding(2) var sunDepth: texture_depth_2d_array;
@group(0) @binding(3) var pcf: sampler_comparison;

fn sunlit(p:vec3f,n:vec3f)->f32 {
  if(frame.localShadows.x==0.){return 1.;}
  return shadowVisibility(sunDepth,0u,shadowPoint(p,n));
}

@group(0) @binding(25) var panorama:texture_cube_array<f32>;
@group(0) @binding(32) var diffuseEnvironment:texture_cube_array<f32>;
@group(0) @binding(26) var glossySampler:sampler;

struct ReflectionProbe { origin:vec4f, lo:vec4f, hi:vec4f }
struct ReflectionPortal { lo:vec4f, hi:vec4f }
struct ReflectionLayout {
  info:vec4f,
  probes:array<ReflectionProbe,8>,
  portals:array<ReflectionPortal,8>,
}
@group(0) @binding(49) var<uniform> reflectionLayout:ReflectionLayout;
struct ReflectionPair { a:u32, b:u32, blend:f32 }

struct Vert {
  @invariant @builtin(position) clip: vec4f,
  @location(0) world: vec3f,
  @location(1) normal: vec3f,
  @location(2) plane: vec2f,
  @location(3) halfSize: vec2f,
  @location(4) @interpolate(flat) index: u32,
  @location(5) tangent: vec4f,
  @location(6) canopy: vec4f,
  @location(7) occlusion: f32,
  @location(8) currClip: vec4f,
  @location(9) prevClip: vec4f,
  // @baked @location(10) lightUV: vec2f,
}

fn cube(vertex:u32,idx:u32) -> Vert {
  let box=objects[idx];
  let face=vertex/6u;
  let axis=face/2u;
  let side=select(-1.,1.,face%2u==1u);
  let n=vec3f(f32(axis==0u),f32(axis==1u),f32(axis==2u));
  let uv=array<vec2f,6>(vec2f(-1,-1),vec2f(1,-1),vec2f(1,1),
                        vec2f(-1,-1),vec2f(1,1),vec2f(-1,1))[vertex%6u];
  let corner=n*side+n.zxy*uv.x*side+n.yzx*uv.y;
  let extent=box.size.xyz*.5;
  let halfSize=vec2f(dot(extent,n.zxy),dot(extent,n.yzx));
  let pos=rotate(corner*extent,box.orientation)+box.center.xyz;
  let prevPos=rotate(corner*(box.prevSize.xyz*.5),box.prevOrientation)+box.prevCenter.xyz;
  let prevClip=projectUnjittered(prevPos,frame.oldEye.xyz,frame.oldRight.xyz,frame.oldUp.xyz,frame.oldForward.xyz,vec2f(frame.oldRight.w,frame.oldUp.w));
  return Vert(vec4f(0),pos,rotate(n*side,box.orientation),uv*halfSize,halfSize,idx,vec4f(0.),vec4f(0.),0.,vec4f(0.),prevClip
    // @baked ,uv*.5+.5
  );
}

@vertex fn geometry(@builtin(vertex_index) v:u32,@builtin(instance_index) i:u32) -> Vert {
  var out=cube(v,i);
  // @baked out.lightUV=lightmapUV(objects[i],v/6u,out.lightUV);
  return project(out,i);
}

struct VertexData {
  @location(0) pos:vec3f,
  @location(1) normal:vec3f,
  @location(2) uv:vec2f,
  @location(3) tangent:vec4f,
}

fn instancePosition(pos:vec3f,i:u32,clock:f32)->vec3f {
  let o=objects[i];
  let p=rotate(pos*o.size.xyz,o.orientation)+o.center.xyz;
  return applyWind(p,pos.y,o.vegetation.x,clock);
}

fn instancePrevPosition(pos:vec3f,i:u32)->vec3f {
  let o=objects[i];
  let p=rotate(pos*o.prevSize.xyz,o.prevOrientation)+o.prevCenter.xyz;
  return applyWind(p,pos.y,o.vegetation.x,frame.oldEye.w);
}

fn mappingParams(obj:Instance)->vec4f {return obj.mapping;}

@vertex fn meshCaster(v:VertexData,@builtin(instance_index) i:u32)->ShadowVertex{
  return ShadowVertex(lightClip(instancePosition(v.pos,i,frame.grade.w)),v.uv,i);
}

@vertex fn meshGeometry(v:VertexData,@builtin(instance_index) i:u32
  // @baked ,@builtin(vertex_index) vertex:u32
)->Vert {
  let o=objects[i];
  let normal=normalize(rotate(v.normal/o.size.xyz,o.orientation));
  let t=normalize(rotate(v.tangent.xyz*o.size.xyz,o.orientation));
  let p=instancePosition(v.pos,i,frame.grade.w);
  let prevP=instancePrevPosition(v.pos,i);
  let prevClip=projectUnjittered(prevP,frame.oldEye.xyz,frame.oldRight.xyz,frame.oldUp.xyz,frame.oldForward.xyz,vec2f(frame.oldRight.w,frame.oldUp.w));

  var canopy=vec4f(normal,1.);
  var uv=v.uv;
  if(o.material.w<0.){
    let rgb=unpack4x8unorm(u32(v.uv.x)).xyz;
    canopy=vec4f(rgb*rgb,1.);
    uv=vec2f(0.);
  }else if(o.material.w==1.){
    let q=v.pos*2.;
    let radius=length(q*vec3f(1.,.65,1.));
    let outward=rotate(vec3f(q.x,q.y*.45+.08,q.z),o.orientation);
    canopy=vec4f(normalize(outward+normal*.001),.35+.65*smoothstep(.08,.92,radius));
  }else if(o.material.w==2.||o.vegetation.y>0.){
    canopy.w=mix(.23,1.,smoothstep(0.,.5,v.pos.y+.5));
  }
  let ao=select(0.,saturate(abs(v.tangent.w)-1.),o.mapping.x>=0.&&o.material.z>=0.&&o.vegetation.y==0.);
  return project(Vert(vec4f(0.),p,normal,uv,vec2f(0.),i,vec4f(t,sign(v.tangent.w)),canopy,ao,vec4f(0.),prevClip
    // @baked ,meshLightmapUV(o,vertex)
  ),i);
}

fn project(vertex:Vert,i:u32)->Vert {
  var out=vertex;
  let curr=projectUnjittered(out.world,frame.eye.xyz,frame.right.xyz,frame.up.xyz,frame.forward.xyz,frame.lens.xy);
  out.currClip=curr;
  let delta=out.world-frame.eye.xyz;
  let rank=clamp(objects[i].center.w,0.,128.);
  let n=out.normal;
  let planeDistance=abs(dot(n,delta));
  let projected=vec2f(dot(n,frame.right.xyz),dot(n,frame.up.xyz));
  let slope=length(projected)*frame.eye.w/max(planeDistance,.0001);
  let biased=curr.z*(1.+rank*.0000019073486328125)+rank*frame.lens.z*curr.w*slope/128.;
  out.clip=vec4f(curr.xy+frame.jitter.xy*curr.w,biased,curr.w);
  return out;
}

@vertex fn background(@builtin(vertex_index) i:u32) -> Vert {
  let xy=array<vec2f,3>(vec2f(-1,-1),vec2f(3,-1),vec2f(-1,3))[i];
  var out:Vert;
  out.clip=vec4f(xy,0.,1.);
  let lensXY=(xy-frame.jitter.xy)*frame.lens.xy;
  out.world=frame.forward.xyz+frame.right.xyz*lensXY.x+frame.up.xyz*lensXY.y;
  out.currClip=vec4f(xy-frame.jitter.xy,0.,1.);
  return out;
}

struct SkyPixel {
  @location(0) color:vec4f,
  @location(1) velocity:vec2f,
}

@fragment fn atmosphere(v:Vert) -> SkyPixel {
  let ray=normalize(v.world);
  let currUV=.5+vec2f(.5,-.5)*v.currClip.xy;
  let prevZ=dot(ray,frame.oldForward.xyz);
  var vel=vec2f(10.,10.);
  if(prevZ>.0001){
    let prevNDC=vec2f(dot(ray,frame.oldRight.xyz),dot(ray,frame.oldUp.xyz))/(vec2f(frame.oldRight.w,frame.oldUp.w)*prevZ);
    let prevUV=.5+vec2f(.5,-.5)*prevNDC;
    vel=prevUV-currUV;
  }
  return SkyPixel(vec4f(skyBackdrop(ray),0.),vel);
}

fn boxNormal(obj:Instance,world:vec3f,n:vec3f,pixel:f32) -> vec3f {
  let halfSize=obj.size.xyz*.5;
  let local=rotate(world-obj.center.xyz,vec4f(-obj.orientation.xyz,obj.orientation.w));
  let radius=min(.055,min(min(halfSize.x,halfSize.y),halfSize.z)*.33);
  let band=max(.00001,radius+pixel*.36);
  let dist=max(vec3f(0.),halfSize-abs(local));
  let arc=max(vec3f(0.),1.-dist/band);
  let rolled=rotate(arc*arc*sign(local),obj.orientation);
  let tangent=rolled-n*dot(rolled,n);
  return normalize(n+tangent*smoothstep(.11,1.25,radius/max(pixel,.00001)));
}

struct SurfacePixel {
  @location(0) color:vec4f,
  @location(1) velocity:vec2f,
  @builtin(sample_mask) mask:u32,
}

fn ambientNormal(v:Vert,obj:Instance,n:vec3f,response:SurfaceResponse)->vec3f {
  var skyN=n;
  if(obj.material.w==1.){skyN=normalize(mix(n,v.canopy.xyz,.65));}
  if(response.twoSided){skyN.y=abs(skyN.y);}
  return skyN;
}
fn foliageSurface(obj:Instance)->bool {
  return obj.material.w==1.||obj.material.w==2.||obj.vegetation.y>0.;
}
fn canopyExposure(v:Vert,obj:Instance)->f32 {
  return select(1.,v.canopy.w,foliageSurface(obj)&&abs(v.tangent.w)>.5);
}

@fragment fn primeDepth(v:Vert)->@builtin(sample_mask) u32 {
  let obj=objects[v.index];
  let uv=v.plane+v.halfSize;
  let st=surfaceMapping(v,obj,uv,true).st*vec2f(1.,-1.);
  let du=dpdx(st);
  let dv=dpdy(st);
  if(obj.material.z<=0.||abs(v.tangent.w)<.5){return 0u;}
  if(obj.mapping.x<0.){
    let opacity=textureSampleGrad(ormMaps,repeatSampler,st,i32(obj.material.z)-1,du,dv).b;
    return cutoutMask(obj,du,dv,opacity,obj.prevSize.w==3.);
  }
  return 0xffffffffu;
}

override standardMesh:bool=false;
@fragment fn surface(v:Vert) -> SurfacePixel {
  var mask=0xffffffffu;
  let obj=objects[v.index];
  let vel=screenVelocity(v.currClip,v.prevClip);
  let delta=v.world-frame.eye.xyz;
  let dist=length(delta);
  let ray=delta/max(.00001,dist);
  let uv=v.plane+v.halfSize;
  let footprint=max(fwidth(uv),vec2f(.00001));
  let pixel=max(footprint.x,footprint.y);
  let mesh=abs(v.tangent.w)>.5;
  var n=normalize(v.normal);
  let floorLight=select(0.,frame.effects.w,frame.sun.w>0.);
  let microshadows=frame.effects.z;
  var groundHit=vec4f(0.);
  if(!mesh){n=boxNormal(obj,v.world,n,pixel);}
  let geometric=n;
  var base=obj.tint.rgb*obj.tint.rgb;
  if(obj.material.w<0.){base*=v.canopy.xyz;}
  var roughness=clamp(obj.material.x,.09,1.);
  var metal=obj.material.y;
  var cavity=1.;
  let isTerrain=!standardMesh&&useTerrain&&obj.material.z<0.;
  let mapped=standardMesh||obj.material.z>0.;
  var response=surfaceResponse(obj,obj.prevSize.w,vec4f(1.),true,true);
  if(response.model==1.){response.diffusion=1.;response.reflectance=.026;}
  if(response.model==3.){response.strand=select(vec3f(0.,1.,0.),v.tangent.xyz,mesh);}
  let mapping=surfaceMapping(v,obj,uv,mesh);
  let st=mapping.st;
  let axisU=mapping.axisU;
  let axisV=mapping.axisV;
  let du=dpdx(st)*vec2f(1.,-1.);
  let dv=dpdy(st)*vec2f(1.,-1.);
  let worldDx=dpdx(v.world);
  let worldDy=dpdy(v.world);
  let groundDx=dpdx(v.world.xz)*vec2f(1.,-1.);
  let groundDy=dpdy(v.world.xz)*vec2f(1.,-1.);
  var lightScale=1.;
  var specScale=1.;
  var coverWeight=0.;
  // @effects var extra=GroundExtras();

  if(isTerrain){
    let site=groundSample(v.world.xz);
    let weights=layerWeights(site);
    if(groundData.blend.w>0.){return SurfacePixel(vec4f(groundPreview(weights),0.),vel,mask);}
    let travel=reliefTravel(ray,n,worldDx,worldDy,groundDx,groundDy,.028,dist);
    let tangent=normalize(v.tangent.xyz-n*dot(n,v.tangent.xyz));
    let bitangent=normalize(cross(n,tangent))*sign(v.tangent.w);
    coverWeight=groundScalar(site,3u);
    let scan=groundScan(v.world.xz,groundDx,groundDy,weights,travel
      // @effects ,SurfaceContext(v.world,geometric,v.plane,-1,dist,frame.grade.w,obj.size.w,true,false,coverWeight),mat3x3f(tangent,bitangent,n),&extra
    );
    n=normalize(n*max(.05,scan.normal.z)+tangent*scan.normal.x+bitangent*scan.normal.y);
    base=scan.color;
    roughness=clamp(scan.orm.g,.09,1.);
    metal=scan.orm.b;
    let dry=saturate(dot(weights,groundData.dry));
    if(dry>0.){
      roughness=mix(roughness,max(roughness,.82),dry);
      response.reflectance=mix(response.reflectance,.015,dry);
      let q=v.world.xz;
      let dir=vec2f(.46,.888);
      let warp=airNoise(q*.53)+.4*airNoise(q*1.8);
      let phase=dot(q,dir)*12.+warp*6.;
      let fade=1.-smoothstep(.06,.23,max(length(groundDx),length(groundDy)));
      let patches=smoothstep(.25,.68,airNoise(q*.23));
      let wave=(cos(phase)+.21*cos(2.*phase))*dot(weights,groundData.ripples)*fade*patches;
      n=normalize(n-vec3f(dir.x,0.,dir.y)*wave*.21);
      base*=mix(1.,.93+.14*(airNoise(q*.39)-.5),dry)+wave*.06;
    }
    cavity=scan.orm.r*(1.-groundScalar(site,2u));
  }else if(mapped){
    let layer=i32(obj.material.z)-1;
    var cutoutORM=vec4f(0.);
    if(obj.mapping.x<0.&&mesh){
      cutoutORM=textureSampleGrad(ormMaps,repeatSampler,st*vec2f(1.,-1.),layer,du,dv);
      mask=cutoutMask(obj,du,dv,cutoutORM.b,obj.prevSize.w==3.);
      if(mask==0u){return SurfacePixel(vec4f(0.),vel,0u);}
      // Fast foliage card lighting path (crown/frond cutouts without specular lobes).
      if(obj.vegetation.y==0.&&(obj.material.w==1.||obj.material.w==2.)
        // @effects &&obj.prevCenter.w==0.
      ){
        let color=textureSampleGrad(baseMaps,repeatSampler,st*vec2f(1.,-1.),layer,du,dv).rgb*obj.tint.rgb;
        let leafN=surfaceNormal(geometric,-ray,response);
        let key=max(0.,dot(leafN,frame.sun.xyz))+transmittedLight(response,leafN,-ray,frame.sun.xyz);
        var visibility=vec2f(1.,0.);
        if(frame.localShadows.x>0.&&key>0.){visibility=sunVisibility(v.world,receiverNormal(response,v.normal,frame.sun.xyz));}
        let up=.5+.5*ambientNormal(v,obj,leafN,response).y;
        let hemi=mix(vec3f(.38,.29,.20),vec3f(.50,.63,.81),up*up);
        let irr=irradiance(v.world,v.normal,false);
        let indirect=hemi*frame.across.w*.78*(.26+.92*irr.w)+irr.rgb+floorLight;
        let solar=mix(vec3f(1.23,1.064,.86),vec3f(1.1,.776,.47),frame.right.w)*frame.sun.w*1.65*(1.-floorLight);
        var placement=1.;
        let asset=assetVisibility(v.occlusion);
        // @baked let leafBake=bakedSample(v,leafN,diffuseVisibility(cutoutORM.r,asset,1.));
        // @baked placement=leafBake.a;
        let occlusion=diffuseVisibility(cutoutORM.r,asset,placement);
        let daylight=solar*(visibility.x+visibility.y*vec3f(.93,1.,.73));
        var result=color*(indirect*occlusion*v.canopy.w+daylight*key);
        // @baked result+=color*leafBake.rgb;
        result+=localLighting(v.world,geometric,leafN,-ray,color,.8,0.,response,v.occlusion);
        return finishSurface(delta,dist,ray,geometric,result,saturate(obj.tint.a),vel,mask);
      }
    }
    let material=decodeMaterial(v,obj,mapping,du,dv,worldDx,worldDy,delta,n,cutoutORM,
                                obj.vegetation.y==0.&&obj.prevSize.w==0.,false,obj.prevSize.w==3.);
    response.strand=material.strand;
    if(microshadows>0.&&frame.high.w>=0.&&!mesh&&geometric.y>.5){
      groundHit=vec4f(material.reliefHit,material.orm.a);
    }
    let orm=material.orm;
    base=material.color;
    n=material.normal;
    roughness=material.rough;
    metal=select(orm.b,0.,obj.mapping.x<0.);
    cavity=orm.r;
    // Terrain contact deposit blending onto rocks/props near the ground.
    if(useTerrain&&obj.mapping.x>=0.&&obj.vegetation.y==0.&&metal<.5&&groundData.grid.z>=0.&&groundData.blend.z>0.){
      let input=SurfaceInput(base,n,roughness,metal,vec3f(0.),cavity,1.,1.);
      let layer=terrainDeposit(input,v.world,v.normal.y,obj.size.y,axisU,axisV,worldDx,worldDy);
      base=layer.color;
      n=layer.normal;
      roughness=layer.roughness;
      cavity=layer.cavity;
      metal=layer.metallic;
    }
  }

  let isBlade=obj.vegetation.y>0.;
  if(isBlade){
    var root=obj.center.y-.5*obj.size.y;
    if(useTerrain){root=groundHeight(groundSample(v.world.xz));}
    let tip=smoothstep(0.,.56*obj.size.y,v.world.y-root);
    cavity*=mix(.2,1.,tip);
    lightScale=mix(.24,1.,smoothstep(.01,.74*obj.size.y,v.world.y-root));
    base*=mix(vec3f(.48,.44,.31),vec3f(1.04,1.16,.99),tip);
  }

  // Invoke game-provided surface shader extension.
  let ctx=SurfaceContext(v.world,geometric,v.plane,i32(obj.material.z)-1,dist,frame.grade.w,obj.size.w,isTerrain,isBlade,coverWeight);
  var materialInput=SurfaceInput(base,n,roughness,metal,vec3f(0.),cavity,lightScale,specScale);
  // @effects materialInput=composeSurface(materialInput,ctx,obj,extra);
  let custom=bungineSurface(materialInput,ctx);
  base=custom.color;
  n=normalize(custom.normal);
  roughness=clamp(custom.roughness,.04,1.);
  metal=saturate(custom.metallic);
  cavity=saturate(custom.cavity);
  lightScale=custom.lightScale;
  specScale=custom.specScale;

  n=surfaceNormal(n,-ray,response);
  let ambientN=ambientNormal(v,obj,n,response);
  let asset=assetVisibility(v.occlusion);
  var placement=1.;
  // @baked let baked=bakedSample(v,n,select(diffuseVisibility(cavity,asset,1.),1.,isBlade));
  // @baked placement=baked.a;
  if(!isBlade){cavity*=canopyExposure(v,obj);}
  let ambientCavity=diffuseVisibility(cavity,asset,placement);
  cavity*=asset;
  let glaze=1.-roughness;
  let viewCos=clamp(-dot(n,ray),0.,1.);
  let reflectDir=reflect(ray,n);

  let up=.5+.5*ambientN.y;
  let sky=vec3f(.43,.56,.74);
  let bounce=vec3f(.27,.248,.22);
  let open=.64+.36*smoothstep(-.3,2.5,v.world.y);
  let irrDir=select(v.normal,normalize(v.normal+n*.68),useTerrain);
  let indirectLight=irradiance(v.world,irrDir,frame.attenuation.w>.5);
  let skyAccess=indirectLight.w*mix(.30,1.,smoothstep(.16,.96,indirectLight.w));
  let shelter=mix(.22,1.,smoothstep(.08,.92,indirectLight.w));
  let glossAccess=mix(shelter,1.,.58*glaze);
  let porous=frame.right.w;
  let access=mix(skyAccess,.26+.92*skyAccess,porous);
  let openSky=vec3f(.52,.65,.84);
  let groundBounce=vec3f(.48,.344,.207);
  let hemisphere=mix(mix(bounce,sky,up),mix(groundBounce,openSky,up*up),porous);
  var fill=hemisphere*frame.across.w*.78;
  let surfacePoint=frame.eye.xyz+delta+geometric*.01;
  var pair=ReflectionPair(0u,0u,0.);
  if(frame.high.w>.5){
    pair=reflectionPair(surfacePoint);
    let diffuseRay=ambientN*vec3f(1.,1.,-1.);
    var incident=textureSampleLevel(diffuseEnvironment,glossySampler,diffuseRay,i32(pair.a),0.).rgb;
    if(pair.blend>0.){
      incident=mix(incident,textureSampleLevel(diffuseEnvironment,glossySampler,diffuseRay,i32(pair.b),0.).rgb,pair.blend);
    }
    let peak=max(incident.r,max(incident.g,incident.b));
    let bounded=incident*min(1.,max(.01,frame.across.w)/max(.001,peak));
    fill=mix(fill,bounded,.55);
  }
  let indirect=fill*(open*access)+indirectLight.rgb+floorLight;

  let sun=frame.sun.xyz;
  let backlight=transmittedLight(response,n,-ray,sun);
  let key=max(dot(n,sun),0.);
  var sunlightAccess=vec2f(1.,0.);
  if(frame.localShadows.x>0.&&(key+backlight>0.||response.model==1.)){
    sunlightAccess=sunVisibility(v.world,receiverNormal(response,v.normal,sun));
  }
  if(groundHit.z>0.&&key*(sunlightAccess.x+sunlightAccess.y)>0.&&floorLight<1.&&dot(geometric,sun)>0.){
    let travel=reliefTravel(sun,geometric,worldDx,worldDy,du,dv,groundHit.z,dist);
    let relief=1.-microshadows*reliefShadow(i32(obj.material.z)-1,groundHit.xy,groundHit.w,du,dv,travel);
    sunlightAccess*=relief;
  }
  let solar=mix(vec3f(1.23,1.064,.86),vec3f(1.1,.776,.47),frame.right.w)*frame.sun.w*1.65*(1.-floorLight);
  let sunlight=solar*sunlightAccess.x;
  let leafLight=solar*sunlightAccess.y*sqrt(saturate(cavity));
  let diffuseSun=sunlight+leafLight*vec3f(.93,1.,.73);
  let local=localLighting(frame.eye.xyz+delta,geometric,n,-ray,base,roughness,metal,response,v.occlusion);
  let specularSun=sunlight+leafLight;

  let f0=reflectanceAtNormal(base,metal,response.reflectance);
  let halfDir=normalize(sun-ray+vec3f(.00001));
  let lobe=directLobe(n,-ray,halfDir,key,roughness,f0,response,10.);
  var incidence=vec3f(key);
  if(response.model==1.){incidence=skinIrradiance(dot(n,sun),response.diffusion);}
  let diffuse=base*(1.-metal)*max(indirect*ambientCavity+
    // @baked baked.rgb+
    diffuseSun*((1.-lobe.fresnel)*incidence+backlight),vec3f(0.));
  var spec=specularSun*key*lobe.specular;
  if(response.model==3.){spec=specularSun*key*fiberLobe(response.strand,halfDir,n,roughness);}

  let reflected=mix(bounce,sky,smoothstep(-.45,.64,reflectDir.y));
  let fresnelEnv=saturate(response.reflectivity*environmentFresnel(f0,roughness,viewCos));
  var env=fresnelEnv*reflected*(.18+.57*glaze)*frame.across.w*indirectLight.w;
  let reflStrength=frame.oldForward.w;
  if(frame.high.w>.5&&reflStrength>0.&&(metal>.1||roughness<.45)){
    let scene=localReflection(pair,surfacePoint,reflectDir,roughness*roughness*7.);
    env=mix(env,fresnelEnv*scene*glossAccess*(1.-.55*roughness),max(metal,1.-smoothstep(.22,.45,roughness))*.87);
  }
  env=max(env,vec3f(0.));
  if(frame.high.w>=0.){env*=reflStrength;}

  let lighting=lightScale*(diffuse+spec*specScale+env*cavity*mix(.065,1.,specScale)+local);
  let result=lighting+base*(obj.tint.a*3.05)+custom.emission;
  return finishSurface(delta,dist,ray,geometric,result,saturate(obj.tint.a),vel,mask);
}

fn finishSurface(delta:vec3f,dist:f32,ray:vec3f,geometric:vec3f,color:vec3f,emission:f32,vel:vec2f,mask:u32)->SurfacePixel {
  var result=color;
  if(frame.beams.x!=0.){
    result+=lensEmission(frame.eye.xyz+delta,geometric,max(.0001,dist*frame.eye.w));
  }
  if(frame.high.w>=0.&&groundFogEnabled()){
    result=mix(vec3f(.085,.108,.14),result,fogTransmission(ray.y,dist));
  }
  let scatter=aerial(ray,dist);
  result=result*scatter.a+scatter.rgb;
  return SurfacePixel(vec4f(result,emission),vel,mask);
}

@group(0) @binding(4) var image: texture_2d<f32>;
fn linearDepth(p:vec2i,sz:vec2i) -> f32 {
  let z=textureLoad(depth,clamp(p,vec2i(0),sz-1),0);
  return frame.lens.z*frame.lens.w/(frame.lens.z+z*(frame.lens.w-frame.lens.z));
}

fn contactLight(center:vec3f)->vec3f {return frame.contact.xyz;}

@vertex fn meshLocalCaster(v:VertexData,@builtin(instance_index) i:u32)->ShadowVertex{
  return ShadowVertex(localClip(instancePosition(v.pos,i,frame.grade.w)),v.uv,i);
}

fn groundFogEnabled()->bool{
  return frame.effects.y>0.;
}
