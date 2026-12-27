import {vertexFloats,type Mesh} from './mesh'

export type Aperture={min:[number,number],max:[number,number]}
type Grid={
 apertures?:readonly Aperture[]
 minX:number,minZ:number,width:number,depth:number,
 // Samples, including both edges. Rows run from minZ to minZ + depth.
 columns:number,rows:number
}
export type TerrainSource=Grid & {
 id:string
 height:(x:number,z:number)=>number
 weights:(x:number,z:number,y:number,normalY:number)=>readonly [number,number,number,number]
}
export type Terrain=Grid & {
 mesh:Omit<Mesh,'skin'|'slotColors'>
 contactShade?:Float32Array
 coverShade?:Float32Array
 heights:Float32Array<ArrayBuffer>
 weights:Uint8Array<ArrayBuffer>
 heightAt:(x:number,z:number)=>number
}

// Quantize cumulative weights so the four UNORM channels sum to exactly 255
// without introducing a layer where its authored weight was zero.
function encode(out:Uint8Array,i:number,w:readonly number[]){
 const total=w[0]+w[1]+w[2]+w[3]
 if(w.length!==4||!Number.isFinite(total)||w[0]<0||w[1]<0||w[2]<0||w[3]<0)
  throw Error('Invalid terrain weights')
 if(!total){out[i]=255;return}
 const a=Math.round(w[0]/total*255)
 const b=Math.round((w[0]+w[1])/total*255)
 const c=Math.round((w[0]+w[1]+w[2])/total*255)
 out[i]=a;out[i+1]=b-a;out[i+2]=c-b;out[i+3]=255-c
}

// The authoring sampler remains continuous. Render and collision both
// omit the same snapped rectangle, including rays arriving from below.
export function opening(field:Grid,x:number,z:number){
 return field.apertures?.some(a=>x>=a.min[0]&&x<a.max[0]&&z>=a.min[1]&&z<a.max[1])
}
export function createTerrain(source:TerrainSource):Terrain{
 const {id,minX,minZ,width,depth,columns,rows}=source
 if(!/^[a-z][a-z0-9]*(?:-[a-z0-9]+)*$/.test(id))throw Error('Invalid terrain ID')
 if(!Number.isInteger(columns)||!Number.isInteger(rows)||columns<2||rows<2||
    ![minX,minZ,minX+width,minZ+depth].every(Number.isFinite)||!(width>0&&depth>0))
  throw Error('Invalid terrain grid')
 const count=columns*rows,dx=width/(columns-1),dz=depth/(rows-1)
 const apertures=source.apertures?.map(({min,max}):Aperture=>({
  min:[minX+dx*Math.floor((min[0]-minX)/dx),minZ+dz*Math.floor((min[1]-minZ)/dz)],
  max:[minX+dx*Math.ceil((max[0]-minX)/dx),minZ+dz*Math.ceil((max[1]-minZ)/dz)]
 }))
 const grid={minX,minZ,width,depth,columns,rows,apertures}
 const heights=new Float32Array(count),weights=new Uint8Array(4*count)
 let lo=Infinity,hi=-Infinity
 for(let j=0;j<rows;j++)for(let i=0;i<columns;i++){
  const h=Math.fround(source.height(minX+dx*i,minZ+dz*j))
  if(!Number.isFinite(h))throw Error('Invalid terrain height')
  heights[j*columns+i]=h
  lo=Math.min(lo,h);hi=Math.max(hi,h)
 }

 // A regular grid already has unique vertices, known tangents and a fixed
 // diagonal. Preserve that topology for walking, GI and shadows at all distances.
 const vertices=new Float32Array(count*vertexFloats)
 let used=0
 const buffer=new Uint32Array((columns-1)*(rows-1)*6)
 const middle=(lo+hi)*.5,rise=hi-lo||1
 for(let j=0;j<rows;j++)for(let i=0;i<columns;i++){
  const k=j*columns+i,h=heights[k]
  const left=+(i>0),right=+(i<columns-1),back=+(j>0),front=+(j<rows-1)
  const gx=(heights[k+right]-heights[k-left])/((left+right)*dx)
  const gz=(heights[k+front*columns]-heights[k-back*columns])/((front+back)*dz)
  encode(weights,4*k,source.weights(minX+i*dx,minZ+j*dz,h,1/Math.hypot(gx,1,gz)))
  // Mesh vertices are stored in unit-box space. Normals and tangents
  // transform inversely under the instance scale.
  const nx=-gx*width,nz=-gz*depth,length=Math.hypot(nx,rise,nz)
  const ty=gx*width,tLength=Math.hypot(rise,ty)
  const u=i/(columns-1),v=j/(rows-1)
  vertices.set([u-.5,(h-middle)/rise,v-.5,nx/length,rise/length,nz/length,
    u,v,rise/tLength,ty/tLength,0,-1],k*vertexFloats)
  if(right&&front&&!opening(grid,minX+(i+.5)*dx,minZ+(j+.5)*dz)){
   buffer.set([k,k+columns,k+1,k+1,k+columns,k+columns+1],used)
   used+=6
  }
 }
 const indices=buffer.subarray(0,used)
 const mesh:Omit<Mesh,'skin'|'slotColors'>={
  id,vertices,center:[minX+width/2,middle,minZ+depth/2],size:[width,rise,depth],
  slots:['base'],lods:[{indices,error:0,ranges:[{slot:'base',firstIndex:0,indexCount:indices.length}]}]
 }
 function heightAt(x:number,z:number){
  const col=Math.max(0,Math.min(columns-1,(x-minX)/dx))
  const row=Math.max(0,Math.min(rows-1,(z-minZ)/dz))
  const i=Math.min(columns-2,Math.floor(col)),j=Math.min(rows-2,Math.floor(row))
  const a=col-i,b=row-j,k=j*columns+i
  // Interpolate on the rendered triangle, including at the outermost edges.
  return a+b<=1
   ? heights[k]*(1-a-b)+heights[k+1]*a+heights[k+columns]*b
   : heights[k+columns+1]*(a+b-1)+heights[k+1]*(1-b)+heights[k+columns]*(1-a)
 }
 return {mesh,...grid,heights,weights,heightAt}
}
