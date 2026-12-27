import {daylightAir,type Atmosphere} from '@bungine/renderer'

// Example scene-owned procedural shading for Grasslands, supplied through the
// renderer's public `surfaceShader` and `atmosphere` configuration rather than
// hardcoding biome logic inside the engine.
export const meadowAtmosphere:Atmosphere={
  ...daylightAir,
  fogStart:5,
  fogDensity:.0011,
  fogQuadratic:.000016,
  skyStyle:{
    zenith:[.113,.198,.336],
    horizon:[.57,.619,.676],
    sunHalo:[.31,.226,.128],
    cloudLit:[.93,.918,.87],
    cloudShade:[.145,.191,.239],
    cloudScale:[1.8,2.5],
    cloudWind:[-.005,.001],
    sunDisc:3,
    horizonHeight:.185,
    ground:{
      nearColor:[.076,.099,.036],
      farColor:[.183,.134,.059],
    }
  }
}

export const meadowSurfaceShader=`
fn meadowNoise(uv:vec2f)->f32 {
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

fn meadowDry(p:vec2f)->f32 {
  return smoothstep(.19,.86,.66*meadowNoise(p*vec2f(.033,.087)+3.2)+.34*meadowNoise(p*.218));
}

fn bungineSurface(m:SurfaceInput,ctx:SurfaceContext)->SurfaceInput {
  var result=m;
  if(ctx.isBlade){
    var color=vec3f(.145,.21,.045);
    if(ctx.uv.x>.32){color=vec3f(.49,.338,.107);}
    if(ctx.uv.x>.55){color=vec3f(.146,.225,.144);}
    if(ctx.uv.x>.73){color=vec3f(.373,.217,.084);}
    if(ctx.uv.x>.87){color=vec3f(.073,.138,.034);}
    if(ctx.uv.x>.96){color=vec3f(.39,.326,.134);}
    if(ctx.uv.x>1.){color=vec3f(.433,.338,.159);}
    let dry=meadowDry(ctx.position.xz);
    let light=mix(vec3f(.64,.9,.79),vec3f(1.32,1.06,.94),dry);
    let blade=color*light*(.78+.18*ctx.uv.y)*(.84+.26*fract(ctx.uv.x*32.71))+m.color*.06;
    let tip=smoothstep(0.,.56,ctx.uv.y);
    result.color=blade*mix(vec3f(.48,.44,.31),vec3f(1.04,1.16,.99),tip);
    result.normal=normalize(vec3f(ctx.normal.x*.45,.78,ctx.normal.z*.45));
    return result;
  }
  if(ctx.isTerrain&&ctx.coverWeight>0.){
    let p=ctx.position.xz;
    let wave=sin(dot(p,vec2f(.49,.31))-ctx.time*1.72)+.55*sin(dot(p,vec2f(.83,-.35))-ctx.time*2.36);
    let dry=meadowDry(p);
    let color=mix(vec3f(.105,.15,.042),vec3f(.301,.223,.075),dry);
    let flecks=meadowNoise(p*vec2f(1.72,4.1));
    let surface=color*(.79+.32*flecks+.09*wave);
    let canopy=smoothstep(7.,68.,ctx.distance);
    let meadow=mix(m.color*.53+surface*.13,surface+m.color*.09,canopy);
    result.color=mix(m.color,meadow,ctx.coverWeight);
    result.lightScale=1.-ctx.coverWeight*(1.-smoothstep(10.,61.,ctx.distance))*(.84+.13*meadowNoise(p*6.5));
    result.specScale=mix(1.,.035,ctx.coverWeight);
  }
  return result;
}
`
