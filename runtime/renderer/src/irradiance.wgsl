@group(0) @binding(6) var probeField: texture_3d<f32>;
@group(0) @binding(7) var<uniform> probeOrigin: vec4f;
@group(0) @binding(8) var probeSampler: sampler;

fn irradiance(p:vec3f,n:vec3f,directionalSky:bool) -> vec4f {
  let size = vec3f(textureDimensions(probeField));
  let surface = (p-probeOrigin.xyz)/probeOrigin.w;
  let q = surface+n*1.03;
  let edge = min(q,size-q);
  let weight = smoothstep(0.,3.,min(edge.x,min(edge.y,edge.z)));
  if(weight==0.){return vec4f(0.,0.,0.,1.);}
  let result = textureSampleLevel(probeField,probeSampler,q/size,0.);
  // A full-cell normal offset can step past a low obstacle. Resolved solids
  // have zero sky access. Compare against the first half-cell and reject
  // distant light only where access drops sharply. Allow some self-coverage
  // from trilinear filtering at walls and keep the field's ambient floor.
  let closeAccess = textureSampleLevel(probeField,probeSampler,(surface+n*.55)/size,0.).a;
  let accessRatio = closeAccess/max(.001,result.a);
  let visibility = mix(.32,1.,smoothstep(.0,.78,accessRatio));
  var lit = result*visibility;
  if(directionalSky&&weight>0.&&dot(n,n)>.1){
    // Look toward openings on either side of the sample. A normal facing
    // an open bank receives more sky than its reverse in the same cell.
    let offset=n*1.65;
    let toward=textureSampleLevel(probeField,probeSampler,(q+offset)/size,0.).a;
    let away=textureSampleLevel(probeField,probeSampler,(q-offset)/size,0.).a;
    lit.a=clamp(lit.a+.38*(toward-away),.0,1.);
  }
  return mix(vec4f(0.,0.,0.,1.),vec4f(lit.rgb,max(.10,lit.a)),weight);
}
