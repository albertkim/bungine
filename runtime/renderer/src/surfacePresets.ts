import type {SurfaceEffect,SurfaceEffectDefinition} from './surfaceEffects'

function validate([strength,scale]:SurfaceEffect['params']){
  if(strength<0||strength>1)throw Error('Expected surface effect strength between 0 and 1')
  if(scale<.001)throw Error('Expected surface effect scale of at least 0.001 metres')
}

const coordinates=`
  let p=local/params.y+vec3f(3.71,8.29,1.53)*params.z;
  let range=ctx.distance/params.y;
  var result=m;
`

export const weathering:SurfaceEffectDefinition={
  id:'weathering',
  validate,
  body:`${coordinates}
  let exposure=smoothstep(-.85,.65,ctx.normal.y);
  let patches=effectNoise(p*1.6);
  let flakes=effectNoise(p.zxy*9.7+vec3f(patches));
  var grit=0.;
  if(range<15.){
    grit=(effectNoise(p*62.)-.5)*(1.-smoothstep(4.,15.,range));
  }
  let erosion=.64*patches+.36*flakes+.29*grit+.12*exposure;
  let crust=params.x*smoothstep(.48,.72,erosion);
  let rim=params.x*(1.-smoothstep(.01,.07,abs(erosion-.52)));
  let chalk=m.color*vec3f(.57,.56,.55)+vec3f(.26,.23,.18);
  result.color=mix(m.color, chalk*(1.+.42*grit), crust)*(1.-.26*rim);
  result.roughness=mix(m.roughness,max(.87,m.roughness),crust);
  result.metallic=m.metallic*(1.-crust);
  return result;
`,
}

export const waterStains:SurfaceEffectDefinition={
  id:'water-stains',
  validate,
  body:`${coordinates}
  let wall=1.-smoothstep(.28,.86,abs(ctx.normal.y));
  if(wall<=0.){return m;}
  let seep=effectNoise(p*vec3f(3.2,1.1,3.2));
  let flow=p+vec3f(.056,0.,-.043)*(seep-.5);
  let trails=effectNoise(flow*vec3f(16.,.95,16.));
  var threads=0.;
  if(range<18.){
    threads=(effectNoise(flow*vec3f(57.,2.8,57.))-.5)*(1.-smoothstep(5.,18.,range));
  }
  let runoff=.38*seep+.62*trails+.24*threads;
  let damp=params.x*wall*smoothstep(.4,.69,runoff);
  let iron=smoothstep(.53,.68,runoff);
  let stain=m.color*vec3f(.53,.49,.44);
  result.color=mix(m.color,mix(stain,stain*vec3f(1.1,.56,.32)+vec3f(.075,.021,.005),iron),damp);
  result.roughness=mix(m.roughness,min(m.roughness,.32),damp);
  return result;
`,
}

export const sandDeposits:SurfaceEffectDefinition={
  id:'sand-deposits',
  validate,
  body:`${coordinates}
  let ledge=smoothstep(.28,.94,ctx.normal.y);
  if(ledge<=0.){return m;}
  let drift=effectNoise(p*vec3f(1.8,3.,2.7));
  let scatter=effectNoise(p.yzx*13.+vec3f(drift));
  var grain=0.;
  if(range<8.){
    grain=(effectNoise(p*135.)-.5)*(1.-smoothstep(2.,8.,range));
  }
  let depth=.62*drift+.38*scatter+.23*grain+.16*(1.-m.cavity);
  let cover=params.x*ledge*smoothstep(.23,.59,depth-.28*(1.-ledge));
  let sand=mix(vec3f(.37,.235,.11),vec3f(.76,.58,.32),scatter)*(1.+.65*grain);
  result.color=mix(m.color,sand,cover);
  result.roughness=mix(m.roughness,.91,cover);
  result.metallic=m.metallic*(1.-cover);
  return result;
`,
}
