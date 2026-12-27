import {vertexFloats,type Draw,type V} from '../../../runtime/renderer/src/api.ts'
import type {Mesh} from '../../../runtime/renderer/src/mesh.ts'
import {triangles,type Sample} from './solver.ts'

type UV=[number,number]
type Patch={uv:UV[],area:number}
function edge([x,y]:UV,[u,v]:UV,a:number,b:number){
  return (u-x)*(b-y)-(v-y)*(a-x)
}

// Separating axes are the three edge normals of each triangle. A shared
// boundary has zero overlap and is valid, including opposite UV windings.
function separates(a:Patch,b:Patch){
  for(let i=0;i<3;i++){
    const p=a.uv[i],q=a.uv[(i+1)%3]
    if(b.uv.every(([x,y])=>edge(p,q,x,y)/a.area<=1e-10))return true
  }
  return false
}

function interpolate([a,b,c]:[V,V,V],s:number,t:number,u:number):V{
  return [a[0]*s+b[0]*t+c[0]*u,a[1]*s+b[1]*t+c[1]*u,a[2]*s+b[2]*t+c[2]*u]
}

export function meshPainter(d:Draw,mesh:Mesh,uv2:number[],size:number,solve:(p:V,n:V)=>Sample){
  if(uv2.length!==2*mesh.vertices.length/vertexFloats||uv2.some(x=>!Number.isFinite(x)||x<0||x>1))
    throw Error('Expected one UV2 pair in [0,1] per vertex for '+d.id)
  const faces=triangles(d,mesh)
  const bins=new Map<number,Patch[]>(),grid=Math.ceil(Math.sqrt(faces.length))
  // Group triangles by shared edges. Small triangles can share their
  // neighbours' texels, but an entire island must hit at least one sample.
  const edges=new Map<string,number>(),parent=faces.map((_,i)=>i)
  function root(i:number){
    while(parent[i]!==i){
      parent[i]=parent[parent[i]]
      i=parent[i]
    }
    return i
  }
  const patches=faces.map((face,i)=>{
    const uv=face.indices.map((j):UV=>[uv2[2*j]*(size-1),uv2[2*j+1]*(size-1)])
    const area=edge(uv[0],uv[1],...uv[2])
    if(!area)throw Error('Degenerate UV2 triangle '+i+' on '+d.id)
    const patch={uv,area}
    const x=uv.map(p=>p[0]),y=uv.map(p=>p[1])
    const left=Math.min(...x),right=Math.max(...x),top=Math.min(...y),bottom=Math.max(...y)
    const bin=(v:number)=>Math.min(grid-1,Math.floor(v*grid/(size-1)))
    const checked=new Set<Patch>()
    for(let row=bin(top);row<=bin(bottom);row++)for(let col=bin(left);col<=bin(right);col++){
      const key=row*grid+col
      const entries=bins.get(key)??[]
      for(const other of entries){
        if(checked.has(other))continue
        if(!separates(patch,other)&&!separates(other,patch))throw Error('Overlapping UV2 triangles on '+d.id)
        checked.add(other)
      }
      entries.push(patch)
      bins.set(key,entries)
    }
    for(let j=0;j<3;j++){
      const key=[uv[j].join(','),uv[(j+1)%3].join(',')].sort().join('/')
      const adjacent=edges.get(key)
      if(adjacent===undefined)edges.set(key,i)
      else parent[root(i)]=root(adjacent)
    }
    return {uv,area,face,left:Math.ceil(left),right:Math.floor(right),top:Math.ceil(top),bottom:Math.floor(bottom)}
  })

  type Pixel=(x:number,y:number,s:number,t:number,u:number)=>void
  function raster(patch:typeof patches[number],paint?:Pixel){
    const {uv:[a,b,c],area,left,right,top,bottom}=patch
    for(let y=top;y<=bottom;y++)for(let x=left;x<=right;x++){
      const s=edge(b,c,x,y)/area,t=edge(c,a,x,y)/area,u=edge(a,b,x,y)/area
      if(Math.min(s,t,u)<-1e-10)continue
      if(!paint)return true
      paint(x,y,s,t,u)
    }
    return false
  }
  const covered=new Set<number>()
  patches.forEach((patch,i)=>{
    const island=root(i)
    if(!covered.has(island)&&raster(patch))covered.add(island)
  })
  if(parent.some((_,i)=>!covered.has(root(i))))
    throw Error('UV2 island misses every texel on '+d.id+'. Increase texel density or enlarge the island.')

  return (put:(x:number,y:number,c:Sample)=>void)=>{
    for(const patch of patches)raster(patch,(x,y,s,t,u)=>{
      const p=interpolate(patch.face.p,s,t,u),n=interpolate(patch.face.n,s,t,u)
      const length=Math.hypot(...n)
      if(!length)throw Error('Invalid interpolated normal on '+d.id)
      put(x,y,solve(p,[n[0]/length,n[1]/length,n[2]/length]))
    })
  }
}
