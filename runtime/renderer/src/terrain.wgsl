// No terrain sampling in ordinary world pipelines. The specialization is
// fixed at pipeline creation, while the palette and weights remain editable.
override useTerrain:bool=false;
struct GroundLayer {
  map:vec4f, // texture array index, metres, normal gain, roughness gain
  gain:vec4f,
}
struct GroundField {
  bounds:vec4f,
  grid:vec4f,
  blend:vec4f,
  layers:array<GroundLayer,4>,
  dry:vec4f,
  ripples:vec4f,
  roughnessOffset:vec4f,
  weights:array<u32>,
}
@group(0) @binding(29) var<storage,read> groundData:GroundField;

struct GroundSample { indices:vec3u, factors:vec3f }
fn groundSample(xz:vec2f)->GroundSample {
  let cells=groundData.grid.xy-1.;
  let pos=clamp((xz-groundData.bounds.xy)/groundData.bounds.zw,vec2f(0.),vec2f(1.))*cells;
  let cell=min(floor(pos),cells-1.);
  let stride=u32(groundData.grid.x);
  let k=u32(cell.x)+u32(cell.y)*stride;
  let f=pos-cell;
  // Same diagonal and barycentric coordinates as createTerrain.heightAt.
  let second=f.x+f.y>1.;
  let t=select(f,1.-f,second);
  let corner=select(k,k+stride+1u,second);
  return GroundSample(vec3u(corner,k+1u,k+stride),vec3f(1.-t.x-t.y,select(t,t.yx,second)));
}
fn layerWeights(s:GroundSample)->vec4f {
  return unpack4x8unorm(groundData.weights[s.indices.x])*s.factors.x
       + unpack4x8unorm(groundData.weights[s.indices.y])*s.factors.y
       + unpack4x8unorm(groundData.weights[s.indices.z])*s.factors.z;
}
fn groundScalar(s:GroundSample,channel:u32)->f32 {
  let k=s.indices+vec3u(u32(groundData.grid.w)*channel);
  return dot(s.factors,bitcast<vec3f>(vec3u(groundData.weights[k.x],groundData.weights[k.y],groundData.weights[k.z])));
}

fn groundHeight(s:GroundSample)->f32 {return groundScalar(s,1u);}

fn groundPreview(weights:vec4f)->vec3f {
  let view=i32(groundData.blend.w);
  if(view>=2){return vec3f(weights[min(view-2,3)]);}
  return weights.rgb+vec3f(1.,.8,0.)*weights.a;
}

fn groundScan(xz:vec2f,dx:vec2f,dy:vec2f,weights:vec4f,travel:vec2f
  // @effects ,site:SurfaceContext,basis:mat3x3f,extra:ptr<function,GroundExtras>
)->Scan {
  var taps:array<Scan,4>;
  var score=vec4f(-1e10);
  let softness=max(.001,groundData.blend.y);
  let presence=smoothstep(vec4f(0.),vec4f(.05),weights);
  for(var i=0;i<4;i++){
    if(weights[i]<=0.){continue;}
    let parent=groundData.layers[i];
    let scale=1./parent.map.y;
    let scan=scanSurface(i32(parent.map.x),xz*scale,dx*scale,dy*scale,true,travel*scale);
    // ORM alpha is relative relief. Keep height out of the actual geometry.
    // An almost absent layer must not win solely on a local height peak.
    let relief=groundData.blend.x;
    score[i]=mix(-abs(relief)-softness,weights[i]+(scan.orm.a-.5)*relief,presence[i]);
    let slope=scan.normal*2.-1.;
    taps[i]=Scan(scan.color*parent.gain.rgb,vec3f(slope.xy*parent.map.z,slope.z),
                 vec4f(scan.orm.r,scan.orm.g*parent.map.w+groundData.roughnessOffset[i],scan.orm.ba));
  }
  let peak=max(max(score.x,score.y),max(score.z,score.w));
  let w=max(score-peak+softness,vec4f(0.))*presence;
  let mixWeights=w/max(.000001,dot(w,vec4f(1.)));
  var result=Scan();
  for(var i=0;i<4;i++){
    // @effects taps[i]=effectTap(taps[i],i,mixWeights[i],site,basis,extra);
    result.color+=taps[i].color*mixWeights[i];
    result.normal+=taps[i].normal*mixWeights[i];
    result.orm+=taps[i].orm*mixWeights[i];
  }
  return result;
}

// Wrap the painted terrain layer onto the foot of nearby receiving surfaces.
fn terrainDeposit(input:SurfaceInput,position:vec3f,up:f32,height:f32,
                  axisU:vec3f,axisV:vec3f,worldDx:vec3f,worldDy:vec3f)->SurfaceInput {
  var m=input;
  let site=groundSample(position.xz);
  let h=position.y-groundHeight(site);
  let index=i32(groundData.grid.z);
  let sand=groundData.dry[index];
  let band=mix(groundData.blend.z,min(groundData.blend.z*.31,height*.19),sand);
  if(h>=-.12&&h<band*1.5&&up>-.45){
    let painted=layerWeights(site);
    let support=dot(painted,vec4f(groundData.layers[0].gain.w,groundData.layers[1].gain.w,
      groundData.layers[2].gain.w,groundData.layers[3].gain.w));
    let amount=max(max(painted[index],support*.85),sand*.46);
    let parent=groundData.layers[index];
    let u=axisU/parent.map.y;
    let w=axisV/parent.map.y;
    let deposit=scanSurface(i32(parent.map.x),vec2f(dot(u,position),dot(w,position)),
      vec2f(dot(u,worldDx),-dot(w,worldDx)),vec2f(dot(u,worldDy),-dot(w,worldDy)),true,vec2f(0.));
    let breakup=.49*airNoise(position.xz*2.9+position.y*1.4)+.31*deposit.orm.a+.2*airNoise(position.xz*15.+position.y*13.);
    let edge=band*clamp(.12+.9*amount+1.26*(breakup-.44)+.13*up,.03,1.33);
    let coverage=smoothstep(.07,.63,amount)*(1.-smoothstep(edge-band*.32,edge+band*.13,h));
    let relief=(deposit.normal.xy*2.-1.)*parent.map.z;
    let detail=(axisU*relief.x+axisV*relief.y);
    m.normal=normalize(m.normal+coverage*.62*(detail-m.normal*dot(detail,m.normal)));
    m.color=mix(m.color,deposit.color*parent.gain.rgb,coverage*.93);
    m.roughness=mix(m.roughness,clamp(deposit.orm.g*parent.map.w+groundData.roughnessOffset[index],.32,1.),coverage);
    m.cavity=mix(m.cavity,deposit.orm.r,coverage)*(1.-.24*coverage*(1.-smoothstep(0.,.13,h)));
    m.metallic*=1.-coverage;
  }
  return m;
}
