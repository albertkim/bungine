// Read the previous GPU sample without ever stalling the render thread.
export function createTimer(device:GPUDevice){
  if(!device.features.has('timestamp-query'))return
  const querySet=device.createQuerySet({type:'timestamp',count:2})
  const resolve=device.createBuffer({size:16,usage:GPUBufferUsage.QUERY_RESOLVE|GPUBufferUsage.COPY_SRC})
  const read=device.createBuffer({size:16,usage:GPUBufferUsage.MAP_READ|GPUBufferUsage.COPY_DST})
  let pending=false,elapsed=0,serial=0,counter=0,record=false,disposed=false
  return {
    begin(enabled:boolean){
      // Sample more often during an overload, when even six frames can take
      // hundreds of milliseconds. Never wait on a pending readback.
      record=!disposed&&enabled&&!pending&&++counter>=(elapsed>20?2:6)
      if(record)counter=0
      return record?{querySet,beginningOfPassWriteIndex:0}:undefined
    },
    end(){return record?{querySet,endOfPassWriteIndex:1}:undefined},
    encode(encoder:GPUCommandEncoder){
      if(!record)return
      encoder.resolveQuerySet(querySet,0,2,resolve,0)
      encoder.copyBufferToBuffer(resolve,0,read,0,16)
    },
    submit(){
      if(!record)return
      pending=true
      read.mapAsync(GPUMapMode.READ).then(()=>{
        if(disposed)return
        const data=new BigUint64Array(read.getMappedRange())
        elapsed=Number(data[1]-data[0])/1e6;serial++
        read.unmap()
      }).catch(()=>{elapsed=0}).finally(()=>pending=false)
    },
    get serial(){return serial},
    get milliseconds(){return elapsed},
    dispose(){
      disposed=true
      querySet.destroy()
      resolve.destroy()
      read.destroy()
    }
  }
}
