import {assetBytes} from './assetBytes'
import {validateMeshPlacement,type Mesh,type MeshLOD} from './mesh'

export type Descriptor=Omit<Mesh,'vertices'|'lods'|'skin'>&{
 vertices:number,lods:(Omit<MeshLOD,'indices'>&{indices:number})[]
}
type Decoded<D extends Descriptor>=Omit<D,'vertices'|'lods'>&Pick<Mesh,'vertices'|'lods'>
export async function openMeshes<D extends Descriptor>(url:string,descriptor:D[]):Promise<Readonly<Record<string,Decoded<D>>>>{
 const response=await fetch(url)
 if(!response.ok)throw Error('Unable to load the geometry pack '+response.status)
 const bytes=await assetBytes(response)
 let offset=0
 function read<T extends Float32Array<ArrayBuffer>|Uint32Array<ArrayBuffer>>(
  Type:new(buffer:ArrayBuffer,offset:number,count:number)=>T,count:number
 ){
  const view=new Type(bytes,offset,count)
  offset+=view.byteLength
  return view
 }
 const meshes:Record<string,Decoded<D>>=Object.create(null)
 for(const {vertices,lods,...mesh} of descriptor){
  validateMeshPlacement(mesh)
  meshes[mesh.id]={...mesh,vertices:read(Float32Array,vertices),
   lods:lods.map(({indices,...lod})=>({...lod,indices:read(Uint32Array,indices)}))}
 }
 if(offset!==bytes.byteLength)throw Error('Geometry pack length mismatch')
 return Object.freeze(meshes)
}
