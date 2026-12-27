// Screen-space contact shadows and Ground-Truth Ambient Occlusion (GTAO).
fn aoPosition(pixel:vec2i,size:vec2i)->vec3f {
  let p=clamp(pixel,vec2i(0),size-1);
  let xy=(vec2f(p)+.5-.5*vec2f(size))*frame.eye.w;
  return vec3f(xy,-1.)*linearDepth(p,size);
}

fn aoTangent(pixel:vec2i,size:vec2i,center:vec3f,step:vec2i)->vec3f {
  let a=aoPosition(pixel+step,size)-center;
  let b=center-aoPosition(pixel-step,size);
  return select(a,b,(abs(b.z)<abs(a.z)&&any(b!=vec3f(0.)))||all(a==vec3f(0.)));
}

fn contactVisibility(center:vec3f,normal:vec3f,size:vec2i)->f32 {
  let light=contactLight(center);
  if(dot(light,light)<.5){return 1.;}
  let ray=vec3f(dot(light,frame.right.xyz),-dot(light,frame.up.xyz),-dot(light,frame.forward.xyz));
  let facing=smoothstep(.03,.35,dot(normal,ray));
  if(facing==0.){return 1.;}
  let pixel=-center.z*frame.eye.w;
  let bias=max(.005,pixel*.65);
  var blocked=0.;
  for(var i=1;i<=12;i++){
    let t=f32(i)/12.;
    let point=center+ray*(.36*t*(.5+.5*t));
    if(-point.z<=frame.lens.z){break;}
    let uv=.5*vec2f(size)+point.xy/(-point.z*frame.eye.w);
    if(any(uv<vec2f(0.))||any(uv>=vec2f(size))){break;}
    let q=vec2i(uv);
    if(worldDepthLimit<1.&&textureLoad(depth,q,0)>worldDepthLimit){continue;}
    let hit=aoPosition(q,size);
    let gap=hit.z-point.z;
    let above=dot(normal,hit-center);
    let contact=smoothstep(bias,2.*bias,min(gap,above))*(1.-smoothstep(.065,.16,gap));
    blocked=max(blocked,contact*(1.-smoothstep(.25,1.,t)));
  }
  return 1.-.42*facing*blocked;
}

fn gtaoIntegral(h:f32,n:f32)->f32 {
  return .25*(cos(n)+2.*h*sin(n)-cos(2.*h-n));
}

fn ambientVisibility(p:vec2i,size:vec2i,center:vec3f,normal:vec3f,pixels:f32,radius:f32)->f32 {
  let view=normalize(-center);
  let pixel=-center.z*frame.eye.w;
  let phase=fract(52.982*fract(dot(vec2f(p)+.5,vec2f(.06711,.00584))));
  let jitter=fract(dot(vec2f(p),vec2f(.75487766,.5698403)));
  var visible=0.;
  var open=0.;
  for(var i=0;i<4;i++){
    let phi=(f32(i)+phase)*.78539816;
    let axis=vec2f(cos(phi),sin(phi));
    let tangent=normalize(vec3f(axis,0.)-view*dot(view.xy,axis));
    let projected=vec2f(max(.00001,dot(normal,view)),dot(normal,tangent));
    let n=atan2(projected.y,projected.x);
    open+=projected.x+n*projected.y;
    for(var side=0;side<2;side++){
      let s=f32(2*side-1);
      let limit=-s*sin(n);
      var horizon=limit;
      for(var j=0;j<4;j++){
        let t=(f32(j)+jitter)*.25;
        let q=p+vec2i(round(axis*s*(1.25+t*t*pixels)));
        if(any(q<vec2i(0))||any(q>=size)){continue;}
        let raw=textureLoad(depth,q,0);
        if(raw==0.||raw>worldDepthLimit){continue;}
        let delta=aoPosition(q,size)-center;
        if(dot(delta,normal)<=.012*pixel){continue;}
        let distance=max(.0001,length(delta));
        horizon=max(horizon,mix(dot(delta,view)/distance,limit,smoothstep(0.,radius,distance)));
      }
      visible+=length(projected)*gtaoIntegral(s*acos(clamp(horizon,-1.,1.)),n);
    }
  }
  return mix(1.,clamp(visible/open,0.,1.),.25*smoothstep(2.,6.,pixels));
}

@fragment fn screenOcclusion(@builtin(position) pos:vec4f)->@location(0) vec4f {
  let p=vec2i(pos.xy);
  let size=vec2i(textureDimensions(depth));
  let raw=textureLoad(depth,p,0);
  if(raw==0.||raw>worldDepthLimit){return vec4f(1.);}
  let center=aoPosition(p,size);
  let radius=.55;
  let pixels=min(64.,radius/(-center.z*frame.eye.w));
  if(pixels<2.){return vec4f(1.);}
  let n=cross(aoTangent(p,size,center,vec2i(1,0)),aoTangent(p,size,center,vec2i(0,1)));
  let normal=n*inverseSqrt(max(1e-24,dot(n,n)));

  var shade=contactVisibility(center,normal,size);
  if(frame.contact.w>0.){shade*=ambientVisibility(p,size,center,normal,pixels,radius);}
  return vec4f(vec3f(shade),1.);
}
