// Static hosts may serve gzip bytes directly or decode them via Content-Encoding.
// Peek across chunk boundaries, then replay those chunks without buffering the pack.
export async function assetBytes(response:Response):Promise<ArrayBuffer>{
 const body=response.body
 if(!body)return response.arrayBuffer()
 const reader=body.getReader()
 const prefix:Uint8Array<ArrayBuffer>[]=[]
 const header=new Uint8Array(3)
 let count=0
 try{
  while(count<header.length){
   const {done,value}=await reader.read()
   if(done)break
   prefix.push(value)
   const part=value.subarray(0,header.length-count)
   header.set(part,count)
   count+=part.length
  }
 }finally{
  reader.releaseLock()
 }
 const stream=body.pipeThrough(new TransformStream<Uint8Array,Uint8Array<ArrayBuffer>>({
  start(controller){
   for(const chunk of prefix)controller.enqueue(chunk)
  }
 }))
 const gzip=header[0]===0x1f&&header[1]===0x8b&&header[2]===0x08
 return new Response(gzip?stream.pipeThrough(new DecompressionStream('gzip')):stream).arrayBuffer()
}
