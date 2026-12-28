// Compose the water sheet against the current HDR frame. Reconstructing the
// riverbed from opaque depth also puts the shoreline on rocks and tree roots.
// The ordinary presentation pipeline specializes away this code.
override useWater:bool=false;

fn waterReflection(start:vec3f,dir:vec3f,sz:vec2i,distance:f32,units:f32,distantSky:vec3f)->vec3f {
 let sky=skyColor(dir);
 var fallback=sky*sky*frame.grade.z;
 let distant=units>0.;
 if(distant){
  fallback=distantSky;
 }else if(frame.high.w>.5){
  let p=frame.eye.xyz+start;
  let environment=localReflection(reflectionPair(p),p,dir,1.35);
  fallback=mix(environment,fallback,.04);
 }
 let facing=dot(dir,frame.forward.xyz);
 let scale=select(1.,units,distant);
 let limit=select(55.,105.*scale,distant);
 if(dir.y<=0.||facing<=-.2||distance>limit){return fallback;}
 // March from a short stride near the bank to a broad one for distant trees.
 var lo=0.;
 for(var i=1;i<=16;i++){
  // Clear the projected pixel footprint before searching for a skyline
  // hit. Otherwise the first tap can reflect the water plane itself.
  var hi=select(.035,max(.035,frame.eye.w*distance/max(.06,dir.y)),distant)+34.*scale*f32(i*i)/256.;
  let pt=start+dir*hi;
  let uv=waterUV(pt);
  let vz=dot(pt,frame.forward.xyz);
  if(vz<=.01||any(uv<=vec2f(0.))||any(uv>=vec2f(1.))){break;}
  let k=vec2i(uv*vec2f(sz));
  if(textureLoad(depth,k,0)>worldDepthLimit){break;}
  if(vz>linearDepth(k,sz)){
   for(var j=0;j<6;j++){
    let mid=(lo+hi)*.5;
    let q=start+dir*mid;
    let px=vec2i(waterUV(q)*vec2f(sz));
    if(dot(q,frame.forward.xyz)>linearDepth(px,sz)){hi=mid;}else{lo=mid;}
   }
   let hit=start+dir*hi;
   let st=waterUV(hit);
   let px=vec2i(st*vec2f(sz));
   if(textureLoad(depth,px,0)>worldDepthLimit){break;}
   let hitZ=dot(hit,frame.forward.xyz);
   let gap=hitZ-linearDepth(px,sz);
   let above=hit.y*(1.-gap/hitZ)-start.y;
   if(above<0.){break;}
   // Near vertical banks, adjacent pixels can alternate between the distant
   // background and a foreground blade. Limit the near-bank hit to the
   // actual waterline to avoid flickering patches of the fallback sky.
   let edge=min(st,1.-st);
   let confidence=smoothstep(0.,.085,min(edge.x,edge.y))*(1.-smoothstep(.15,.37,gap/scale))
     *smoothstep(-.2,.3,facing)*(1.-smoothstep(25.,34.,hi/scale))*(1.-smoothstep(select(34.,70.*scale,distant),limit,distance));
   let onScreen=textureSampleLevel(image,linearFilter,st,0.).rgb;
   let acceptance=mix(.52,.98,smoothstep(.015,.18,dir.y))*smoothstep(0.,.05,above);
   return mix(fallback,onScreen,confidence*acceptance);
  }
  lo=hi;
 }
 return fallback;
}

// Probe the water plane in metres. A nearby solid above the sheet pushes
// waves around it. Reject unrelated occluders like the player or log bridge.
fn waterObstacle(q:vec3f,sz:vec2i,level:f32)->f32 {
 let site=frame.eye.xz+q.xz;
 let local=site-groundData.bounds.xy;
 if(any(local<vec2f(0.))||any(local>groundData.bounds.zw)){return 0.;}
 let bank=smoothstep(-.065,.04,groundHeight(groundSample(site))-level);
 let st=waterUV(q);
 if(any(st<=vec2f(0.))||any(st>=vec2f(1.))){return bank;}
 let k=vec2i(st*vec2f(sz));
 let vz=dot(q,frame.forward.xyz);
 if(vz<=.025||textureLoad(depth,k,0)>worldDepthLimit){return bank;}
 let delta=vz-linearDepth(k,sz);
 let height=-q.y*delta/max(.001,vz);
 return max(bank,smoothstep(.002,.055,height)*(1.-smoothstep(.34,.72,delta)));
}

fn waterShade(uv:vec2f,sz:vec2i,ray:vec3f,bedZ:f32,sheetZ:f32,base:vec3f,level:f32)->vec3f {
 let start=sheetZ*ray;
 let p=frame.eye.xyz+start;
 let view=-normalize(ray);
 let distance=length(start);
 let thickness=bedZ-sheetZ;
 let vertical=-ray.y*thickness;
 let time=frame.grade.w;
 let footprint=frame.eye.w*sheetZ/max(.08,view.y);
 var ripple=waterRipple(p.xz,time,footprint);
 var wake=0.;
 let close=1.-smoothstep(.04,.18,footprint);
 if(close>0.){
  let side=vec3f(.18,0.,0.);
  let drift=vec3f(.55*ripple.x,0.,.31);
  let across=waterObstacle(start-side,sz,level)-waterObstacle(start+side,sz,level);
  let behind=waterObstacle(start-drift,sz,level);
  let gradient=vec2f(across,behind-waterObstacle(start+drift*.55,sz,level));
  wake=close*max(.68*behind,min(1.,length(gradient)));
  ripple=ripple*(1.+.57*behind*close)+.042*gradient*close*sin(11.*wake-time*4.);
 }
 let n=normalize(vec3f(ripple.x,1.,ripple.y));
 let nv=clamp(dot(n,view),0.,1.);
 let slope=vec3f(ripple.x,0.,ripple.y);
 let offset=vec2f(dot(slope,frame.right.xyz),-dot(slope,frame.up.xyz))*min(1.,thickness*2.5)*.045;
 let sampleUV=uv+offset;
 var bed=base;
 var bedPoint=frame.eye.xyz+ray*bedZ;
 var path=thickness*length(ray);
 // Clamp the four bilinear taps to the submerged side of the surface.
 let size=vec2f(sz);
 let k=vec2i(floor(sampleUV*size-.5));
 if(all(k>=vec2i(0))&&all(k+1<sz)){
  let nearest=max(max(textureLoad(depth,k,0),textureLoad(depth,k+vec2i(1,0),0)),
                  max(textureLoad(depth,k+vec2i(0,1),0),textureLoad(depth,k+1,0)));
  let nearZ=frame.lens.z*frame.lens.w/(frame.lens.z+nearest/worldDepthLimit*(frame.lens.w-frame.lens.z));
  let adjusted=ray+2.*(frame.right.xyz*offset.x*frame.lens.x-frame.up.xyz*offset.y*frame.lens.y);
  if(nearZ>sheetZ&&frame.eye.y+adjusted.y*nearZ<p.y){
   let sampleZ=linearDepth(vec2i(sampleUV*size),sz);
   bedPoint=frame.eye.xyz+adjusted*sampleZ;
   path=length(adjusted*sampleZ-start);
   bed=textureSampleLevel(image,linearFilter,sampleUV,0.).rgb;
  }
 }
 let lit=sunlit(p,vec3f(0.,1.,0.));
 let sun=frame.sun.xyz;
 let key=frame.sun.w*lit;
 let light=clamp(sun.y*key,0.,1.);
 // Follow displaced gravel and its own shadow as the surface refracts it.
 var caustic=0.;
 if(path<3.&&nv>.05&&sun.y>0.){
  let curve=waterRipple(bedPoint.xz*1.57,time*.46,footprint);
  let focus=1.-smoothstep(.001,.021,abs(curve.x+curve.y));
  let loc=lightClip(bedPoint);
  let sunlight=textureSampleCompareLevel(sunDepth,pcf,loc.xy*vec2f(.5,-.5)+.5,0,loc.z-.0003);
  caustic=focus*sunlight*min(1.,sun.y*frame.sun.w)*smoothstep(.05,.55,nv)*smoothstep(.01,.12,path)*exp(-1.2*path);
 }
 let through=bed*(1.+.32*caustic)*exp(-vec3f(.48,.33,.56)*path);
 let scatter=vec3f(.0356,.0561,.0369)*(.49+.51*light)*sqrt(frame.across.w);
 let transmission=mix(through,scatter,1.-exp(-.45*path))*exp(-vec3f(.83,.61,.92)*min(3.,path));
 let reflected=waterReflection(start,reflect(-view,n),sz,distance,0.,vec3f(0.));
 var color=mix(transmission,reflected,waterFresnel(nv));
 color+=waterGlint(n,sun,view,nv,key,.0016);
 let shore=1.-smoothstep(.025,.15,vertical);
 let foam=max(shore,wake)*smoothstep(.012,.081,ripple.x+ripple.y)*.24;
 color=mix(color,vec3f(.82,.79,.67)*(.25+.75*light),foam);
 return mix(base,color,smoothstep(0.,.065,thickness));
}
