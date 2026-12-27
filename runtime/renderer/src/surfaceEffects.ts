import type {MaterialRegistry} from './materialRegistry'

export type SurfaceEffect={
  readonly id:string
  readonly params:readonly [number,number,number,number]
}
/** Trusted WGSL function body with m, ctx, local and params in scope. */
export type SurfaceEffectDefinition={
  readonly id:string
  readonly body:string
  readonly validate?:(params:SurfaceEffect['params'])=>void
}

const maxEffects=8
export function snapshotEffects(stack:readonly SurfaceEffect[]|undefined,id:string){
  if(!stack)return
  if(!Array.isArray(stack)||stack.length>maxEffects)throw Error('Expected at most eight surface effects on '+id)
  return Object.freeze(Array.from(stack,({id:name,params}:SurfaceEffect)=>{
    if(!name||!Array.isArray(params)||params.length!==4||![...params].every(n=>Number.isFinite(n)&&Number.isFinite(Math.fround(n))))
      throw Error('Invalid surface effect on '+id)
    return Object.freeze({id:name,params:Object.freeze([params[0],params[1],params[2],params[3]] as const)})
  }))
}

/** Emit named WGSL functions for a programmable surface without a stack buffer. */
export function surfaceEffectFunctions(definitions:Readonly<Record<string,SurfaceEffectDefinition>>){
  const functions=Object.entries(definitions).map(([name,{body}])=>{
    if(!/^[a-zA-Z][a-zA-Z0-9_]*$/.test(name)||!body?.trim())throw Error('Invalid surface function '+name)
    return `fn ${name}(m:SurfaceInput,ctx:SurfaceContext,local:vec3f,params:vec4f)->SurfaceInput {
${body}
}`
  })
  return functions.length?`
fn effectHash(p:vec3u)->f32 {
  var h=(p.x*1597334677u) ^ (p.y*3812015801u) ^ (p.z*2798796415u);
  h=(h^(h>>16u))*2246822519u;
  return f32(h^(h>>13u))*(1./4294967296.);
}
fn effectNoise(p:vec3f)->f32 {
  let cell=bitcast<vec3u>(vec3i(floor(p)));
  let f=fract(p);
  let t=f*f*(3.-2.*f);
  let x=vec3u(1,0,0); let y=vec3u(0,1,0); let z=vec3u(0,0,1);
  let a=mix(effectHash(cell),effectHash(cell+x),t.x);
  let b=mix(effectHash(cell+y),effectHash(cell+y+x),t.x);
  let c=mix(effectHash(cell+z),effectHash(cell+z+x),t.x);
  let d=mix(effectHash(cell+z+y),effectHash(cell+z+y+x),t.x);
  return mix(mix(a,b,t.y),mix(c,d,t.y),t.z);
}
${functions.join('\n')}
`:''
}

// Compile once per renderer. Stack order and parameters are data, even when edited.
export function effectLibrary(definitions:readonly SurfaceEffectDefinition[],terrainIds?:readonly string[]){
  const ids=new Map<string,number>()
  const functions:Record<string,SurfaceEffectDefinition>={},cases:string[]=[]
  const checks=definitions.map(({id,body,validate},i)=>{
    if(!id?.trim()||ids.has(id)||!body?.trim())throw Error('Invalid or duplicate surface effect '+id)
    ids.set(id,i+1)
    functions[`bungineEffect${i}`]=definitions[i]
    cases.push(`case ${i+1}u:{result=bungineEffect${i}(result,ctx,local,params);}`)
    return validate
  })
  function plan(registry:MaterialRegistry){
    // Row zero holds terrain stack offsets. A stack has two ID rows and one parameter row per effect.
    const rows=[0,0,0,0],cache=new Map<string,number>()
    const offsets=registry.materials.map(m=>{
      if(!m.effects?.length)return 0
      const key=JSON.stringify(m.effects)
      const existing=cache.get(key)
      if(existing!==undefined)return existing
      const start=rows.length
      rows.push(0,0,0,0,0,0,0,0)
      m.effects.forEach(({id,params},i)=>{
        const code=ids.get(id)
        if(!code)throw Error('Register surface effect '+id+' at renderer creation for '+m.id)
        checks[code-1]?.(params)
        rows[start+i]=code
        rows.push(...params)
      })
      cache.set(key,start/4)
      return start/4
    })
    terrainIds?.forEach((id,i)=>{rows[i]=offsets[registry.resolve(registry.handle(id))]})
    if(rows.length/4>=2**24)throw Error('Too many surface effect parameters')
    return {offsets,data:ids.size?new Float32Array(rows):undefined}
  }
  const shader=ids.size?`
@group(0) @binding(52) var<storage,read> effectRows:array<vec4f>;

${surfaceEffectFunctions(functions)}
fn applyEffects(m:SurfaceInput,ctx:SurfaceContext,local:vec3f,start:u32)->SurfaceInput {
  if(start==0u){return m;}
  var result=m;
  for(var i=0u;i<${maxEffects}u;i++){
    let id=u32(effectRows[start+i/4u][i%4u]);
    if(id==0u){break;}
    let params=effectRows[start+2u+i];
    switch id {
      ${cases.join('\n')}
      default:{}
    }
  }
  return result;
}

// Evaluate each textured tap before blending so the effect cannot tint its neighbours.
struct GroundExtras { emission:vec3f, light:f32, spec:f32 }
fn effectTap(tap:Scan,i:i32,weight:f32,ctx:SurfaceContext,basis:mat3x3f,extra:ptr<function,GroundExtras>)->Scan {
  let start=u32(effectRows[0][i]);
  if(weight<=0.||start==0u){return tap;}
  var site=ctx;
  site.layer=i32(groundData.layers[i].map.x);
  let n=basis*tap.normal;
  let initial=SurfaceInput(tap.color,normalize(n),tap.orm.g,tap.orm.b,vec3f(0.),tap.orm.r,1.,1.);
  let layer=applyEffects(initial,site,ctx.position,start);
  (*extra).emission+=weight*layer.emission;
  (*extra).light+=weight*(layer.lightScale-1.);
  (*extra).spec+=weight*(layer.specScale-1.);
  let normal=transpose(basis)*layer.normal*length(n);
  return Scan(layer.color,normal,vec4f(layer.cavity,layer.roughness,layer.metallic,tap.orm.a));
}
fn composeSurface(m:SurfaceInput,ctx:SurfaceContext,obj:Instance,extra:GroundExtras)->SurfaceInput {
  if(ctx.isTerrain){
    var result=m;
    result.emission=extra.emission;
    result.lightScale+=extra.light;
    result.specScale+=extra.spec;
    return result;
  }
  if(obj.prevCenter.w==0.){return m;}
  let local=rotate(ctx.position-obj.center.xyz,vec4f(-obj.orientation.xyz,obj.orientation.w));
  return applyEffects(m,ctx,local,u32(obj.prevCenter.w));
}
`:''
  return {plan,shader}
}

export function uploadEffects(device:GPUDevice,data:Float32Array<ArrayBuffer>|undefined){
  if(!data)return
  if(data.byteLength>device.limits.maxStorageBufferBindingSize)throw Error('Surface effect buffer exceeds device limit')
  const buffer=device.createBuffer({label:'Surface effects',size:data.byteLength,usage:GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_DST,mappedAtCreation:true})
  new Float32Array(buffer.getMappedRange()).set(data)
  buffer.unmap()
  return {entry:{binding:52,resource:{buffer}},bytes:buffer.size,
    update:(values:Float32Array<ArrayBuffer>)=>device.queue.writeBuffer(buffer,0,values),dispose:()=>buffer.destroy()}
}
