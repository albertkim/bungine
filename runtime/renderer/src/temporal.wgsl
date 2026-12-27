@group(0) @binding(33) var velocityTex: texture_2d<f32>;

fn projectUnjittered(worldPos:vec3f,eye:vec3f,right:vec3f,up:vec3f,forward:vec3f,lensXY:vec2f)->vec4f {
  let delta=worldPos-eye;
  let q=vec3f(dot(delta,right),dot(delta,up),dot(delta,forward));
  let z=frame.lens.z*((frame.lens.w-q.z)/(frame.lens.w-frame.lens.z));
  return vec4f(q.xy/lensXY,z,q.z);
}

fn screenVelocity(currClip:vec4f,prevClip:vec4f)->vec2f {
  if(prevClip.w<=.001||currClip.w<=.001){return vec2f(10.,10.);}
  let currNDC=currClip.xy/currClip.w;
  let prevNDC=prevClip.xy/prevClip.w;
  let currUV=.5+vec2f(.5,-.5)*currNDC;
  let prevUV=.5+vec2f(.5,-.5)*prevNDC;
  return prevUV-currUV;
}

fn applyWind(pIn:vec3f,localY:f32,bendAmp:f32,clock:f32)->vec3f {
  var p=pIn;
  if(bendAmp>0.){
    let tip=smoothstep(.21,1.,localY+.5);
    let gust=sin(dot(p.xz,vec2f(.49,.31))-clock*1.72)+.55*sin(dot(p.xz,vec2f(.83,-.35))-clock*2.36);
    let flutter=sin(dot(p,vec3f(3.7,1.2,4.1))-clock*5.4);
    let bend=bendAmp*tip*tip;
    p.x+=bend*(.28+gust*.63+flutter*.18);
    p.z+=bend*(.32*gust+.26*flutter);
  }
  return p;
}

// Reversible Karis tonemap + YCoCg conversion for artifact-free HDR TAA clipping.
fn hdrCompress(c:vec3f)->vec3f {
  let x=max(c,vec3f(0.));
  return x/(1.+luminance(x));
}
fn hdrExpand(c:vec3f)->vec3f {
  let x=max(c,vec3f(0.));
  return x/max(.001,1.-luminance(x));
}
fn rgbToYCoCg(c:vec3f)->vec3f {
  return vec3f(
    .25*c.r+.5*c.g+.25*c.b,
    .5*c.r-.5*c.b,
    -.25*c.r+.5*c.g-.25*c.b
  );
}
fn yCoCgToRgb(c:vec3f)->vec3f {
  let tmp=c.x-c.z;
  return vec3f(tmp+c.y,c.x+c.z,tmp-c.y);
}

// Ray-box intersection clipping preserves chroma along the vector from history
// toward the neighborhood mean instead of independently clamping each axis.
fn clipAABB(aabbMin:vec3f,aabbMax:vec3f,center:vec3f,prev:vec3f)->vec3f {
  let ext=max(.5*(aabbMax-aabbMin),vec3f(.0001));
  let offset=prev-center;
  let units=abs(offset/ext);
  let maxUnit=max(units.x,max(units.y,units.z));
  if(maxUnit>1.){return center+offset/maxUnit;}
  return prev;
}

// Five-tap Catmull-Rom reconstruction preserves crisp subpixel detail in motion.
fn reconstruct(uv:vec2f,sz:vec2f)->vec4f {
  let origin=floor(uv*sz-.5)+.5;
  let f=uv*sz-origin;
  let left=-.5*f*(1.-f)*(1.-f);
  let right=-.5*f*f*(1.-f);
  let middle=1.-left-right;
  let center=(origin+f*f*(2.-1.5*f)/middle+.5*f/middle)/sz;
  let w=vec2f(left.x*middle.y,left.y*middle.x);
  let v=vec2f(right.x*middle.y,right.y*middle.x);
  let c=textureSampleLevel(history,linearFilter,center,0.);
  let result=c.rgb*middle.x*middle.y+
    textureSampleLevel(history,linearFilter,vec2f((origin.x-1.)/sz.x,center.y),0.).rgb*w.x+
    textureSampleLevel(history,linearFilter,vec2f(center.x,(origin.y-1.)/sz.y),0.).rgb*w.y+
    textureSampleLevel(history,linearFilter,vec2f((origin.x+2.)/sz.x,center.y),0.).rgb*v.x+
    textureSampleLevel(history,linearFilter,vec2f(center.x,(origin.y+2.)/sz.y),0.).rgb*v.y;
  return vec4f(max(vec3f(0.),result/(middle.x*middle.y+w.x+w.y+v.x+v.y)),c.a);
}

// Select velocity from the closest depth sample in a 3x3 neighborhood so moving
// foreground silhouettes properly reproject anti-aliased edge pixels.
fn dilatedVelocity(pixel:vec2i,sz:vec2i)->vec2f {
  var bestZ=-1.;
  var bestPos=pixel;
  for(var dy=-1;dy<=1;dy++){
    for(var dx=-1;dx<=1;dx++){
      let q=clamp(pixel+vec2i(dx,dy),vec2i(0),sz-1);
      let d=textureLoad(depth,q,0);
      if(d<=worldDepthLimit&&d>bestZ){bestZ=d;bestPos=q;}
    }
  }
  return textureLoad(velocityTex,bestPos,0).xy;
}

fn temporalResolve(pixel:vec2i,sz:vec2i,uv:vec2f,ray:vec3f,z:f32,now:vec3f,neighborhoodOffset:vec3f,wet:bool)->vec4f {
  if(frame.options.w<.5){return vec4f(now,z);}

  // Reproject using per-pixel dilated motion vectors (or water plane reprojection).
  var oldUV:vec2f;
  if(wet){
    let delta=ray*z+(frame.eye.xyz-frame.oldEye.xyz);
    let priorZ=dot(delta,frame.oldForward.xyz);
    if(priorZ<.01){return vec4f(now,z);}
    let prevNDC=vec2f(dot(delta,frame.oldRight.xyz),dot(delta,frame.oldUp.xyz))/
      (vec2f(frame.oldRight.w,frame.oldUp.w)*priorZ);
    oldUV=.5+vec2f(.5,-.5)*prevNDC;
  }else{
    let vel=dilatedVelocity(pixel,sz);
    oldUV=uv+vel;
  }

  if(any(oldUV<=vec2f(0.))||any(oldUV>=vec2f(1.))){return vec4f(now,z);}
  let old=reconstruct(oldUV,vec2f(sz));

  if(old.a<0.){return vec4f(now,z);}
  // Reject background disocclusions where a nearer foreground object occupied
  // this UV on the previous frame.
  let skyNow=z>frame.lens.w*.999;
  let skyOld=old.a>frame.lens.w*.999;
  if(!skyNow&&!skyOld&&(z-old.a)>max(.25,.08*z)){return vec4f(now,z);}
  if(skyNow!=skyOld){return vec4f(now,z);}

  if(wet){
    let band=.02+.35*now;
    return vec4f(mix(now,clamp(old.rgb,now-band,now+band),.42),z);
  }

  // Gather 3x3 neighborhood moments in Karis-compressed YCoCg space.
  var m1=vec3f(0.);
  var m2=vec3f(0.);
  var boxMin=vec3f(1e9);
  var boxMax=vec3f(-1e9);
  for(var dy=-1;dy<=1;dy++){
    for(var dx=-1;dx<=1;dx++){
      let q=clamp(pixel+vec2i(dx,dy),vec2i(0),sz-1);
      let s=rgbToYCoCg(hdrCompress(textureLoad(image,q,0).rgb+neighborhoodOffset));
      m1+=s;
      m2+=s*s;
      boxMin=min(boxMin,s);
      boxMax=max(boxMax,s);
    }
  }
  let mean=m1/9.;
  let sigma=sqrt(max(vec3f(0.),m2/9.-mean*mean));
  let speedPx=length((oldUV-uv)*vec2f(sz));
  // Tighten variance envelope slightly during fast motion to eliminate ghosting.
  let gamma=mix(1.15,.85,smoothstep(.5,6.,speedPx));
  let varMin=max(boxMin,mean-gamma*sigma);
  let varMax=min(boxMax,mean+gamma*sigma);

  let nowY=rgbToYCoCg(hdrCompress(now));
  let oldY=rgbToYCoCg(hdrCompress(old.rgb));
  let clippedY=clipAABB(varMin,varMax,mean,oldY);

  // Stronger temporal accumulation on static/smoothly tracked surfaces, gently
  // reduced under fast subpixel velocity to keep moving details crisp.
  let lumaDiff=abs(clippedY.x-nowY.x)/max(.05,max(clippedY.x,nowY.x));
  let baseWeight=mix(.88,.76,smoothstep(.25,4.,speedPx));
  let movingWeight=baseWeight*(1.-.35*smoothstep(.15,.75,lumaDiff));
  // Stationary subpixel detail alternates between foreground and background
  // as the sample moves. Keep its average unless history leaves the local range.
  let correction=abs(oldY.x-clippedY.x)/max(.01,boxMax.x-boxMin.x);
  let stable=(1.-smoothstep(.01,.04,speedPx))*(1.-smoothstep(.02,.15,correction));
  let weight=mix(movingWeight,.96,stable);
  let blended=hdrExpand(yCoCgToRgb(mix(nowY,clippedY,weight)));
  return vec4f(blended,z);
}
