// Unified data-driven sky, clouds, atmospheric scattering and volumetric canopy shafts.
// All sky aesthetics are driven by Atmosphere / SkyStyle uniforms rather than hardcoded scenes.

fn horizonGlow(ray:vec3f)->vec3f {
  let phase=max(0.,dot(ray,frame.sun.xyz));
  return frame.grade.z*(frame.skyHorizon.rgb+frame.skySunCloud.rgb*pow(phase,8.));
}

fn skyColor(ray:vec3f) -> vec3f {
  let grad=1.-exp(-max(0.,ray.y)*3.2);
  let sky=mix(frame.skyHorizon.rgb,frame.skyZenith.rgb,grad);
  let spot=min(1.,frame.sun.w)*max(dot(ray,frame.sun.xyz),0.);
  return sky+frame.skySunCloud.rgb*(.26*pow(spot,10.)+.65*pow(spot,380.));
}

fn cloudSky(ray:vec3f,base:vec3f) -> vec3f {
  if(ray.y<=.038||frame.air.y<=0.){return base;}
  let altitude=smoothstep(.038,.26,ray.y);
  let scale=vec2f(frame.skyCloudColor.w,frame.skyGround.w);
  let wind=vec2f(frame.skyGroundFar.w,frame.skyCloudShade.w)*frame.grade.w;
  let uv=ray.xz*scale/(ray.y+.16)+vec2f(17.6,9.94)+wind;
  let curl=vec2f(airNoise(uv*.73),airNoise(uv*.91+3.4))-.5;
  let warped=uv+.49*curl;
  let broad=billows(warped);
  let fine=airOctave(airOctave(airOctave(warped)));
  let detail=.67*airNoise(fine)+.33*airNoise(airOctave(fine));
  let amount=min(2.,frame.air.y);
  let edge=frame.airLight.x-.097*(amount-1.);
  let density=broad+.16*(detail-.5);
  let thickness=smoothstep(edge-.056,edge+.19,density);
  let cloud=thickness*altitude*min(amount,1.)*frame.airLight.y;
  let shade=billows(warped+frame.sun.xz*.28);
  let lit=clamp(.34+2.8*(density-shade)+.25*frame.sun.y,0.,1.);
  let toward=max(0.,dot(ray,frame.sun.xyz));
  let forward=pow(toward,12.);
  let rim=(1.-smoothstep(edge,edge+.165,density))*(.47+.65*forward);
  let ambient=mix(frame.skyCloudShade.rgb,frame.skyCloudColor.rgb,altitude)*sqrt(frame.across.w);
  let light=vec3f(1.,.934,.825)*sqrt(frame.sun.w)*(.38*lit+.39*rim+.14*forward);
  let silver=max(vec3f(0.),base-.88)*.78;
  return mix(base,ambient+light+silver,cloud);
}

fn gridCoverage(uv:vec2f,stepSize:vec2f,width:f32) -> f32 {
  let distance=abs(fract(uv+.5)-.5)/stepSize;
  let coverage=max(vec2f(0.),min(vec2f(width),(.5+.5*width)-distance));
  let line=coverage*(1.-smoothstep(vec2f(.09),vec2f(.34),stepSize));
  return line.x+line.y-line.x*line.y;
}

// Unified sky backdrop driven by SkyStyle uniforms.
// groundMode==1 renders a studio datum plane; groundMode==2 renders an open
// landscape horizon with drifting cloud sky (used by open fields/meadows).
fn skyBackdrop(ray:vec3f)->vec3f {
  let groundMode=frame.skySunCloud.w;
  if(groundMode>1.5){
    let horizon=horizonGlow(ray);
    let ridge=.005*(airNoise(ray.xz*23.)-.5)+.0015*(airNoise(ray.xz*112.)-.5);
    let y=ray.y-ridge;
    if(y<0.){
      let dist=min(1800.,max(80.,max(1.5,frame.eye.y)/-y));
      let p=frame.eye.xz+ray.xz*dist;
      let patchNoise=smoothstep(.19,.86,.66*airNoise(p*vec2f(.033,.087)+3.2)+.34*airNoise(p*.218));
      let carpet=mix(frame.skyGround.rgb,frame.skyGroundFar.rgb,patchNoise);
      let air=aerial(ray,dist);
      return mix(horizon,carpet*air.a+air.rgb,smoothstep(0.,.0025,-y));
    }
    let phase=clamp(dot(frame.sun.xyz,ray),0.,1.);
    let scale=vec2f(frame.skyCloudColor.w,frame.skyGround.w);
    let wind=vec2f(frame.skyGroundFar.w,frame.skyCloudShade.w)*frame.grade.w;
    let uv=ray.xz*scale/(ray.y+.135)+vec2f(14.74,8.91);
    let w=uv+wind+.62*billows(uv*.72+wind);
    let coarse=billows(w);
    let detail=billows(w*5.4);
    let density=coarse*.79+detail*.21;
    let sunEdge=clamp((coarse-billows(w+frame.sun.xz*.13))*2.,-.25,.3);
    let clouds=smoothstep(.29,.56,density+.18*(frame.air.y-1.))*min(1.,frame.air.y);
    let silver=pow(phase,20.)*(1.41-.96*clouds);
    let under=mix(frame.skyCloudColor.rgb,frame.skyCloudShade.rgb,smoothstep(.32,.74,density));
    let blue=mix(frame.skyHorizon.rgb*vec3f(.65,.78,.91),frame.skyZenith.rgb,smoothstep(.12,.8,ray.y));
    let sky=mix(blue,under*(1.-sunEdge),clouds)+frame.skySunCloud.rgb*vec3f(3.2,3.7,4.8)*(silver+pow(phase,900.)*(1.-clouds)*frame.skyZenith.w);
    return mix(horizon,sky*frame.grade.z,smoothstep(0.,frame.skyHorizon.w,y));
  }else{
    let skyBase=cloudSky(ray,skyColor(ray))*.89;
    var result=skyBase;
    if(groundMode>.5){
      let distance=(frame.eye.y+1.72)/max(-ray.y,.0001);
      let p=frame.eye.xyz+distance*ray;
      let uv=p.xz*.5;
      let stepSize=max(fwidth(uv),vec2f(.00001));
      let grid=.032*gridCoverage(uv,stepSize,.85)+.026*gridCoverage(uv*.2,stepSize*.2,1.);
      let shade=sunlit(p,vec3f(0,1,0));
      let slate=mix(frame.skyGround.rgb,frame.skyGroundFar.rgb,exp(-length(p.xz)*.016));
      let ground=(slate+grid)*(.66+.34*shade);
      let fade=smoothstep(.02,.23,-ray.y)*(1.-smoothstep(185.,460.,distance))*smoothstep(0.,2.,frame.eye.y+1.72);
      result=mix(skyBase,ground,fade);
    }
    return result*result*1.48*frame.grade.z;
  }
}

override useCanopy:bool=false;
fn canopyShafts()->bool {
  return useCanopy && frame.effects.x>0.;
}

fn aerial(ray:vec3f,dist:f32) -> vec4f {
  // Data-driven open-horizon fog (when fogDensity > 0).
  if(frame.terrain.w>0.){
    let depth=max(0.,dist-frame.terrain.z);
    let tau=depth*(frame.terrain.w*frame.air.x+frame.attenuation.z*depth*frame.coverage.z);
    let trans=exp(-tau);
    return vec4f(horizonGlow(ray)*(1.-trans),trans);
  }
  let haze=frame.air.x;
  let distanceFog=frame.coverage.z;
  let shafts=frame.coverage.w;
  if((haze+distanceFog+shafts)<=0.||dist<=.02){return vec4f(0.,0.,0.,1.);}
  let eye=frame.eye.xyz;
  let lowMist=frame.up.w>.5;
  let mistStart=select(0.,min(21.,dist),lowMist);
  let scale=select(frame.attenuation.x,.245,lowMist);
  let y0=max(0.,eye.y+ray.y*mistStart)*scale;
  let y1=max(0.,eye.y+ray.y*dist)*scale;
  let span=abs(y1-y0);
  let density=exp(-min(y0,y1))*select(1.-.5*span,(1.-exp(-span))/max(.001,span),span>.001);
  let phase=clamp(dot(frame.sun.xyz,ray),0.,1.);
  if(lowMist&&(canopyShafts()||shafts<=0.)){
    let tau=(dist-mistStart)*(.024*distanceFog*density+.00058*haze)+.23*haze*smoothstep(52.,124.,dist);
    let opacity=min(.52,1.-exp(-tau));
    let diffuse=vec3f(.145,.207,.29)*frame.across.w;
    let forward=vec3f(.031,.017,.006)*frame.sun.w*pow(phase,5.);
    return vec4f((diffuse+forward)*opacity,1.-opacity);
  }
  let path=dist*(.12+.57*smoothstep(10.,125.,dist));
  let depth=path*haze*frame.attenuation.y*(.09+.91*density);
  let transmit=exp(-depth);
  let near=min(dist,42.);
  let sun=frame.sun.w;
  let sky=frame.airSky.xyz*frame.across.w;
  let sunTint=select(vec3f(1.,.83,.6),vec3f(1.,.726,.395),canopyShafts());
  let direct=sunTint*sun*(.4+.55*phase*phase+1.67*pow(phase,11.));
  var shadowed=0.;
  var beam=0.;
  if(canopyShafts()){
    shadowed=.48*min(1.,near/max(dist,.01));
  }else if(frame.localShadows.x>0.&&sun>.001&&(haze+shafts)>0.&&(y0<4.||shafts>0.)&&near>1.){
    if(shafts<=0.&&frame.localShadows.w==0.){
      shadowed=.48*(near/dist)*smoothstep(1.,2.,near)*(1.-smoothstep(2.5,4.,y0));
    }else{
      let taps=select(12,clamp(i32(near*1.25),12,24),shafts>0.);
      let stride=near/f32(taps);
      var phaseOffset=0.;
      if(shafts>0.){phaseOffset=airNoise(ray.xz*51.+ray.y*vec2f(23.,-33.));}
      let start=lightClip(eye).xyz;
      let step=(lightClip(eye+ray*near).xyz-start)/f32(taps);
      for(var i=0;i<taps;i++){
        var offset=.5;
        if(shafts>0.){offset+=.27*sin(f32(i)*2.39996+phaseOffset*3.14159);}
        let t=f32(i)+offset;
        let loc=start+step*t;
        let uv=loc.xy*vec2f(.5,-.5)+.5;
        let visibility=textureSampleCompareLevel(sunDepth,pcf,uv,0,loc.z-.00008);
        let border=1.-smoothstep(.81,1.,max(max(abs(loc.x),abs(loc.y)),abs(2.*loc.z-1.)));
        shadowed+=(1.-visibility)*border;
        if(shafts>0.){
          let travel=t*stride;
          beam+=visibility*border*max(0.,1.-.033*travel)*smoothstep(0.,1.5,travel);
        }
      }
      if(shafts>0.){
        beam*=stride*shafts*sun*(.004+.016*phase*phase+.013*smoothstep(0.,.75,ray.y));
        if(!lowMist){
          let shade=shadowed/f32(taps);
          let crossing=4.*shade*(1.-shade);
          beam*=frame.airLight.z+frame.airLight.w*crossing;
        }
      }
      shadowed*=stride/dist*smoothstep(1.,2.,near)*(1.-smoothstep(2.5,4.,y0));
    }
  }
  let scatter=select(1.,mix(frame.airSky.w,1.,smoothstep(45.,165.,dist)),frame.airSky.w!=1.&&!lowMist);
  let lighting=sky+direct*(1.-shadowed)*scatter;
  let farTransmit=exp(-pow(dist*distanceFog*.011,2.));
  let mist=vec3f(.12,.15,.19)*(1.-farTransmit);
  return vec4f(lighting*(1.-transmit)*farTransmit+mist+vec3f(.84,.91,1.)*beam,transmit*farTransmit);
}

// Static canopy volume shadow map for directional sun shafts.
@group(0) @binding(30) var canopyDepth:texture_depth_2d;

@vertex fn meshCanopyCaster(v:VertexData,@builtin(instance_index) i:u32)->@builtin(position) vec4f {
  return canopyClip(instancePosition(v.pos,i,frame.grade.w));
}

@fragment fn scatterVolume(@builtin(position) pos:vec4f)->@location(0) vec4f {
  let sz=vec2i(textureDimensions(depth));
  let pixel=min(vec2i(pos.xy*2.),sz-1);
  let xy=(pos.xy*2./ceil(vec2f(sz)*.5)-1.)*vec2f(1.,-1.)-frame.jitter.xy;
  let view=frame.forward.xyz+frame.right.xyz*xy.x*frame.lens.x+frame.up.xyz*xy.y*frame.lens.y;
  let ray=normalize(view);
  let dist=linearDepth(pixel,sz)*length(view);
  var light=vec3f(0.);
  for(var i=0u;i<4u;i++){
    if(frame.beams[i]>0.){light+=spotScatter(localEmitters[u32(frame.beams[i])-1u],ray,dist);}
  }
  let z=min(65000.,dist);
  if(frame.effects.x<=0.){return vec4f(light,z);}
  let reach=min(68.,dist);
  let origin=canopyClip(frame.eye.xyz).xyz;
  let slope=canopyClip(frame.eye.xyz+ray).xyz-origin;
  let stride=reach/32.;
  let offset=.125+.25*f32(((pixel.x/2)&1)+2*((pixel.y/2)&1));
  var lit=0.;
  var transmission=1.;
  for(var i=0;i<32;i++){
    let travel=(f32(i)+offset)*stride;
    let loc=origin+slope*travel;
    let uv=loc.xy*vec2f(.5,-.5)+.5;
    let edge=max(abs(loc.x),abs(loc.y));
    let border=1.-smoothstep(.81,1.,edge);
    let visibility=textureSampleCompareLevel(canopyDepth,pcf,uv,loc.z-.00065);
    let density=.022*exp(-max(0.,frame.eye.y+ray.y*travel)*.12);
    let next=transmission*exp(-density*stride);
    lit+=(transmission-next)*mix(.45,visibility,border);
    transmission=next;
  }
  let g=.64;
  let mu=clamp(dot(frame.sun.xyz,ray),-1.,1.);
  let phase=(1.-g*g)/(12.56637*pow(1.+g*g-2.*g*mu,1.5));
  let power=lit*(phase/(1.+phase/.95))*frame.coverage.w*frame.sun.w*select(5.1,.78,dist>frame.lens.w*.93);
  return vec4f(light+vec3f(1.,.567,.247)*power/(1.+power/.62),z);
}

@group(0) @binding(31) var volumeImage:texture_2d<f32>;
