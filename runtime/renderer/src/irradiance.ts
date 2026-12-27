import {vertexFloats,type Draw,type Lighting,type V} from './api'
import {lightBasis} from './light'
import type {Mesh,MeshLibrary} from './mesh'

const grid:V=[128,40,128]
const [nx,ny,nz]=grid
const iterations=16

function basis(b:Draw):V[]{
  if(b.rotation){
    const [x,y,z,w]=b.rotation
    return [[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
            [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
            [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]
  }
  const c=Math.cos(b.yaw??0),s=Math.sin(b.yaw??0)
  return [[c,0,-s],[0,1,0],[s,0,c]]
}
function footprint(b:Draw):V {
  if(b.rotation)return basis(b).map(row=>Math.abs(row[0])*b.s[0]+Math.abs(row[1])*b.s[1]+Math.abs(row[2])*b.s[2]) as V
  const c=Math.abs(Math.cos(b.yaw??0)),s=Math.abs(Math.sin(b.yaw??0))
  return [c*b.s[0]+s*b.s[2],b.s[1],s*b.s[0]+c*b.s[2]]
}

type Volume={cellUnit?:number,maxCell?:number,fullSphere?:boolean}
function placement(boxes:Draw[],{cellUnit:metre=1,maxCell=2}:Volume){
  const lo:V=[Infinity,Infinity,Infinity],hi:V=[-Infinity,-Infinity,-Infinity]
  for(const b of boxes){
    const span=footprint(b)
    for(let i=0;i<3;i++){
      lo[i]=Math.min(lo[i],b.p[i]-span[i]/2)
      hi[i]=Math.max(hi[i],b.p[i]+span[i]/2)
    }
  }
  if(!Number.isFinite(lo[0]))return {origin:[0,0,0] as V,step:metre,clipped:[false,false,false]}
  const fit=Math.max(...grid.map((n,i)=>(hi[i]-lo[i])/(n-8)))
  const step=Math.min(maxCell,Math.max(.5*metre,Math.ceil(fit*8/metre)*metre/8))
  const origin=grid.map((n,i)=>Math.round((lo[i]+hi[i])*.5/step-n*.5)*step) as V
  const clipped=grid.map((n,i)=>Number.isFinite(maxCell)&&hi[i]-lo[i]>(n-8)*step)
  return {origin,step,clipped}
}

type Placement=ReturnType<typeof placement>&{fullDetail?:boolean}
const firstCell=(mid:number,radius:number)=>Math.max(0,Math.min(Math.floor(mid),Math.round(mid-radius)))
const endCell=(mid:number,radius:number,count:number)=>Math.min(count,Math.max(Math.floor(mid)+1,Math.round(mid+radius)))
const strides=[4,nx*4,nx*ny*4]

function rasterMesh(b:Draw,mesh:Mesh,{origin,step,fullDetail}:Placement,write:(offset:number)=>void){
  const rows=basis(b),vertices=mesh.vertices
  const points=new Float64Array(vertices.length/vertexFloats*3)
  for(let i=0,j=0;i<vertices.length;i+=vertexFloats){
    const x=vertices[i]*b.s[0],y=vertices[i+1]*b.s[1],z=vertices[i+2]*b.s[2]
    for(let k=0;k<3;k++){
      const m=rows[k]
      points[j++]=(x*m[0]+y*m[1]+z*m[2]+b.p[k]-origin[k])/step
    }
  }
  const scale=Math.max(...b.s)
  let lod=mesh.lods[0]
  if(!fullDetail)for(const level of mesh.lods)if(level.error*scale<step*.1)lod=level
  const triangles=lod.indices
  const du=.500013,dv=.500037
  for(let axis=0;axis<3;axis++){
    const u=(axis+1)%3,v=(axis+2)%3
    const lines=new Map<number,number[]>()
    for(let i=0;i<triangles.length;i+=3){
      const a=triangles[i]*3,bIdx=triangles[i+1]*3,c=triangles[i+2]*3
      const x=points[a+u],y=points[a+v]
      const bx=points[bIdx+u]-x,by=points[bIdx+v]-y,cx=points[c+u]-x,cy=points[c+v]-y
      const det=bx*cy-by*cx
      if(Math.abs(det)<1e-10)continue
      const x0=Math.max(0,Math.ceil(x+Math.min(0,bx,cx)-du))
      const y0=Math.max(0,Math.ceil(y+Math.min(0,by,cy)-dv))
      const x1=Math.min(grid[u]-1,x+Math.max(0,bx,cx)-du)
      const y1=Math.min(grid[v]-1,y+Math.max(0,by,cy)-dv)
      for(let j=y0;j<=y1;j++)for(let k=x0;k<=x1;k++){
        const dx=k+du-x,dy=j+dv-y
        const s=(dx*cy-dy*cx)/det,t=(dy*bx-dx*by)/det
        if(s<0||t<0||s+t>1)continue
        const depth=(1-s-t)*points[a+axis]+s*points[bIdx+axis]+t*points[c+axis]
        const offset=k*strides[u]+j*strides[v]
        const hits=lines.get(offset)
        if(hits)hits.push(depth)
        else lines.set(offset,[depth])
      }
    }
    for(const [offset,hits] of lines){
      const jump=hits.length%2?1:2
      if(jump===2)hits.sort((a,b)=>a-b)
      for(let i=0;i<hits.length;i+=jump){
        const lo=hits[i],hi=hits[i+jump-1],mid=(lo+hi)*.5,radius=(hi-lo)*.5
        const end=endCell(mid,radius,grid[axis])
        for(let j=firstCell(mid,radius);j<end;j++)write(offset+j*strides[axis])
      }
    }
  }
}

function outsideField(b:Draw,size:V,{origin,step}:Placement){
  for(let i=0;i<3;i++)if(b.p[i]+size[i]*.5<origin[i]||b.p[i]-size[i]*.5>origin[i]+grid[i]*step)return true
  return false
}

function raster(boxes:Draw[],pixels:Uint8Array,layout:Placement,meshes:MeshLibrary,structural=false){
  const {origin,step}=layout
  const min=[0,0,0],max=[0,0,0]
  for(const b of boxes){
    const size=footprint(b)
    if(outsideField(b,size,layout))continue
    if(b.surface?.alphaCutoff){
      // Leaf cards are porous. Store projected leaf area in R of empty cells (alpha=0).
      const mesh=b.mesh&&meshes[b.mesh]
      if(!mesh||Math.max(...b.s)<step)continue
      const axes=basis(b),v=mesh.vertices,indices=mesh.lods[0].indices
      for(let j=0;j<indices.length;j+=3){
        const a=indices[j]*vertexFloats,d=indices[j+1]*vertexFloats,e=indices[j+2]*vertexFloats
        const x=(v[a]+v[d]+v[e])*b.s[0]/3,y=(v[a+1]+v[d+1]+v[e+1])*b.s[1]/3,z=(v[a+2]+v[d+2]+v[e+2])*b.s[2]/3
        const cell=(k:number)=>Math.floor((b.p[k]+x*axes[k][0]+y*axes[k][1]+z*axes[k][2]-origin[k])/step)
        const ix=cell(0),iy=cell(1),iz=cell(2)
        if(ix<0||ix>=nx||iy<0||iy>=ny||iz<0||iz>=nz)continue
        const offset=((iz*ny+iy)*nx+ix)*4
        if(pixels[offset+3])continue
        const ux=(v[d]-v[a])*b.s[0],uy=(v[d+1]-v[a+1])*b.s[1],uz=(v[d+2]-v[a+2])*b.s[2]
        const vx=(v[e]-v[a])*b.s[0],vy=(v[e+1]-v[a+1])*b.s[1],vz=(v[e+2]-v[a+2])*b.s[2]
        const area=Math.hypot(uy*vz-uz*vy,uz*vx-ux*vz,ux*vy-uy*vx)*.5
        pixels[offset]=Math.min(210,pixels[offset]+Math.round(31*area/(step*step)))
      }
      continue
    }
    const glow=b.glow??0
    const [x,y,z]=b.s
    // Prevent thin trim strips from turning into large light blockers.
    if(!structural&&!b.occluder&&!glow&&(Math.min(x,y,z)<step*.22||x*y*z<step**3*.26))continue
    const c=Math.cos(b.yaw??0),s=Math.sin(b.yaw??0)
    for(let i=0;i<3;i++){
      const mid=(b.p[i]-origin[i])/step,radius=size[i]/step*.5
      min[i]=firstCell(mid,radius)
      max[i]=endCell(mid,radius,grid[i])
    }
    const color=Number.parseInt(b.color.slice(1),16)
    const area=Math.max(x*y,y*z,z*x)
    const power=1+Math.min(254,Math.round(112*glow*Math.min(1,area/(Math.max(step,x,y,z)*step))))
    const diffuse=glow?1:Math.sqrt(1-(b.metallic??0))
    const r=Math.round((color>>16)*diffuse),g=Math.round(((color>>8)&255)*diffuse),blue=Math.round((color&255)*diffuse)
    function write(i:number){
      if(pixels[i+3]>power)return
      pixels[i]=r;pixels[i+1]=g;pixels[i+2]=blue;pixels[i+3]=power
    }
    if(b.mesh&&meshes[b.mesh]){
      rasterMesh(b,meshes[b.mesh],layout,write)
      continue
    }
    const margin=.5*step*(Math.abs(c)+Math.abs(s))
    for(let zIdx=min[2];zIdx<max[2];zIdx++)for(let yIdx=min[1];yIdx<max[1];yIdx++){
      let i=((zIdx*ny+yIdx)*nx+min[0])*4
      for(let xIdx=min[0];xIdx<max[0];xIdx++,i+=4){
        if(Math.abs(c*s)>.00001){
          const dx=origin[0]+(xIdx+.5)*step-b.p[0],dz=origin[2]+(zIdx+.5)*step-b.p[2]
          if(Math.abs(c*dx+s*dz)>b.s[0]*.5+margin||Math.abs(c*dz-s*dx)>b.s[2]*.5+margin)continue
        }
        write(i)
      }
    }
  }
}

export function occlusionGrid(meshes:MeshLibrary={}){
  const cells=new Uint8Array(nx*ny*nz*4)
  let base:Uint8Array=new Uint8Array(cells.length)
  let previous:{origin:V,base:Uint8Array}|undefined
  let layout:Placement
  let limits:Int32Array
  function refresh(geometry:Draw[],blockers:Draw[],rebuild:boolean,focus?:number[],fullDetail=false,volume:Volume={}){
    if(rebuild){
      layout={...placement([...geometry,...blockers],volume),fullDetail}
      previous=undefined
      limits=new Int32Array(blockers.length*6)
    }
    const {origin,step,clipped}=layout
    let next:V|undefined
    if(focus)for(let a=0;a<3;a++){
      if(!clipped[a])continue
      const half=grid[a]*step*.5
      if(!rebuild&&Math.abs(focus[a]-origin[a]-half)<half*.65)continue
      next??=[...origin]
      next[a]=(Math.round(focus[a]/half)-1)*half
    }
    let dirty=rebuild||!!next
    if(dirty){
      if(next)layout.origin=next
      const reuse=previous&&previous.origin.every((p,i)=>p===layout.origin[i])
      if(!rebuild){
        const old=base
        base=previous?.base??new Uint8Array(cells.length)
        previous={origin,base:old}
      }
      if(!reuse){
        base.fill(0)
        raster(geometry,base,layout,meshes)
      }
    }
    for(let i=0;i<blockers.length;i++){
      const b=blockers[i],span=footprint(b)
      const outside=outsideField(b,span,layout)
      for(let a=0;a<3;a++){
        const mid=(b.p[a]-layout.origin[a])/step,radius=span[a]/step*.5
        const lo=outside?0:firstCell(mid,radius),hi=outside?0:endCell(mid,radius,grid[a]),j=i*6+a*2
        if(limits[j]!==lo||limits[j+1]!==hi)dirty=true
        limits[j]=lo
        limits[j+1]=hi
      }
    }
    if(!dirty)return
    cells.set(base)
    raster(blockers,cells,layout,{},true)
    return layout
  }
  return {refresh,cells}
}

const compute=`
struct Config { origin:vec4f,sun:vec4f,sky:vec4f }
@group(0) @binding(0) var matter:texture_3d<f32>;
@group(0) @binding(1) var previous:texture_3d<f32>;
@group(0) @binding(2) var field:texture_storage_3d<rgba16float,write>;
@group(0) @binding(3) var<uniform> config:Config;

fn blocker(p:vec3i)->bool{
  if(any(p<vec3i(0))||any(p>=vec3i(textureDimensions(matter)))){return false;}
  return textureLoad(matter,p,0).w>0.;
}
fn unblocked(origin:vec3f,direction:vec3f,steps:i32)->f32{
  var transmission=1.;
  for(var i=1;i<=steps;i++){
    let p=vec3i(floor(origin+direction*f32(i)));
    if(any(p<vec3i(0))||any(p>=vec3i(textureDimensions(matter)))){break;}
    let cell=textureLoad(matter,p,0);
    if(cell.w>0.){return 0.;}
    transmission*=1.-cell.r;
  }
  return transmission;
}
@compute @workgroup_size(4,4,4)
fn seed(@builtin(global_invocation_id) id:vec3u){
  let p=vec3i(id);
  let center=vec3f(p)+.5;
  let m=textureLoad(matter,p,0);
  if(m.w>0.){
    let sun=config.sun.xyz;
    let toward=vec3i(sign(sun));
    var weight=0.;
    var offset=vec3f(0.);
    for(var i=0;i<3;i++){
      var axis=vec3i(0);
      axis[i]=toward[i];
      if(!blocker(p+axis)&&abs(sun[i])>weight){
        weight=abs(sun[i]);
        offset=vec3f(axis)*.49;
      }
    }
    var direct=0.;
    if(weight>0.){direct=unblocked(center+offset,sun,28)*config.sun.w;}
    let glow=max(0.,(m.w*255.-1.)/112.);
    let diffuse=m.rgb*m.rgb;
    textureStore(field,p,select(vec4f(diffuse,-1.-direct),vec4f(diffuse*4.15*glow,0.),glow>0.));
  }else{
    let worldCell=center+config.origin.xyz*config.sky.w;
    let angle=6.283185*fract(dot(worldCell,vec3f(.75487767,.56984029,.43857)));
    var sky=2.*unblocked(center,vec3f(0,1,0),24);
    for(var j=0;j<8;j++){
      let a=angle+f32(j)*.785398;
      let slope=select(.47,1.,j%2==0)*select(1.,-1.,config.sky.z>0.&&j%4>=2);
      sky+=unblocked(center,vec3f(cos(a),slope,sin(a)),20);
    }
    textureStore(field,p,vec4f(0.,0.,0.,.108+.0892*sky));
  }
}
fn neighbor(p:vec3i,incident:f32,ambient:vec3f)->vec4f{
  let size=vec3i(textureDimensions(previous));
  let v=textureLoad(previous,clamp(p,vec3i(0),size-1),0);
  if(v.w>=0.){return v;}
  let sun=vec3f(.67,.551,.437)*(-1.-v.w)*max(0.,incident);
  return vec4f(v.rgb*(sun+ambient),0.);
}
override resolve:bool=false;
@compute @workgroup_size(4,4,4)
fn scatter(@builtin(global_invocation_id) id:vec3u){
  let p=vec3i(id);
  let v=textureLoad(previous,p,0);
  if(v.w<=0.){
    textureStore(field,p,select(v,vec4f(0.),resolve));return;
  }
  let x=vec3i(1,0,0);let y=vec3i(0,1,0);let z=vec3i(0,0,1);
  let sun=config.sun.xyz;
  let ambient=.81*v.rgb+vec3f(.052+.082*v.w)*config.sky.x;
  let mean=(neighbor(p-x,sun.x,ambient)+neighbor(p+x,-sun.x,ambient)
    +neighbor(p-y,sun.y,ambient)+neighbor(p+y,-sun.y,ambient)
    +neighbor(p-z,sun.z,ambient)+neighbor(p+z,-sun.z,ambient))/6.;
  textureStore(field,p,vec4f(mean.xyz*config.sky.y,mix(v.w,mean.w,.25)));
}
`

export function createIrradiance(device:GPUDevice,meshes:MeshLibrary={}){
  const {cells,refresh}=occlusionGrid(meshes)
  const volume=(format:GPUTextureFormat,usage:number)=>device.createTexture({
    label:'Irradiance '+format,dimension:'3d',size:grid,format,usage:GPUTextureUsage.TEXTURE_BINDING|usage
  })
  const matter=volume('rgba8unorm',GPUTextureUsage.COPY_DST)
  const fields=[0,1].map(()=>volume('rgba16float',GPUTextureUsage.STORAGE_BINDING))
  const views=fields.map(t=>t.createView())
  const config=device.createBuffer({size:48,usage:GPUBufferUsage.UNIFORM|GPUBufferUsage.COPY_DST})
  const module=device.createShaderModule({label:'Irradiance bake',code:compute})
  const pipeline=(entryPoint:string,resolve=false)=>device.createComputePipeline({
    label:'Irradiance '+entryPoint,layout:'auto',compute:{module,entryPoint,constants:resolve?{resolve:1}:{}}
  })
  const seed=pipeline('seed'),scatter=pipeline('scatter'),last=pipeline('scatter',true)
  const init=device.createBindGroup({layout:seed.getBindGroupLayout(0),entries:[
    {binding:0,resource:matter.createView()},{binding:2,resource:views[0]},{binding:3,resource:{buffer:config}}
  ]})
  const bindings=(pass:GPUComputePipeline,i:number)=>device.createBindGroup({
    layout:pass.getBindGroupLayout(0),entries:[{binding:1,resource:views[i]},{binding:2,resource:views[1-i]},{binding:3,resource:{buffer:config}}]
  })
  const pingPong=[bindings(scatter,0),bindings(scatter,1)],final=bindings(last,(iterations-1)%2)
  function update(encoder:GPUCommandEncoder,boxes:Draw[],blockers:Draw[],light:Lighting,rebuild:boolean,timestampWrites?:GPUComputePassTimestampWrites,focus?:number[],fullDetail=false,volume:Volume={}){
    const layout=refresh(boxes,blockers,rebuild,focus,fullDetail,volume)
    if(!layout)return false
    const {origin,step}=layout
    const sun=lightBasis(light).sun
    device.queue.writeTexture({texture:matter},cells,{bytesPerRow:nx*4,rowsPerImage:ny},grid)
    device.queue.writeBuffer(config,0,new Float32Array([...origin,step,...sun,light.intensity,light.fill,Math.exp(-.052*step/(volume.cellUnit??1)),Number(!!volume.fullSphere),layout.clipped.some(Boolean)?1/step:0]))
    const pass=encoder.beginComputePass({timestampWrites})
    pass.setPipeline(seed)
    pass.setBindGroup(0,init)
    pass.dispatchWorkgroups(nx/4,ny/4,nz/4)
    pass.setPipeline(scatter)
    for(let i=0;i<iterations;i++){
      const finish=i===iterations-1
      if(finish)pass.setPipeline(last)
      pass.setBindGroup(0,finish?final:pingPong[i%2])
      pass.dispatchWorkgroups(nx/4,ny/4,nz/4)
    }
    pass.end()
    return true
  }
  const entries:GPUBindGroupEntry[]=[
    {binding:6,resource:views[iterations%2]},
    {binding:7,resource:{buffer:config}},
    {binding:8,resource:device.createSampler({minFilter:'linear',magFilter:'linear'})}
  ]
  const bytes=nx*ny*nz*(4+2*8)+48
  return {update,entries,bytes,dispose(){matter.destroy();config.destroy();for(const v of fields)v.destroy()}}
}
