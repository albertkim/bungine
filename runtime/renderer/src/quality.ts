// Consume each asynchronous timestamp once. Windowed votes reject occasional
// probe updates and shader warm-up. Wall-clock frame cadence is never a proxy
// for GPU cost, including when a background tab is throttled.
export function createQuality(targetFps:number){
 const minStep=11
 if(!(targetFps>0&&Number.isFinite(targetFps)))throw Error('Invalid frame target')
 const budget=1000/targetFps
 let last:number|undefined,step=16,high=0,low=0,settle=0
 function update(milliseconds:number|undefined,serial:number|undefined,playing:boolean){
  if(!playing||serial===undefined){
   step=16;high=low=settle=0;last=serial
   return 1
  }
  if(serial===last)return step/16
  last=serial
  if(!milliseconds||!Number.isFinite(milliseconds)||milliseconds<0)return step/16
  if(settle>0){settle--;return step/16}
  // Keep ~10% scheduling headroom. The wider restoration threshold covers
  // the additional work of growing both dimensions by one step.
  // Two severe samples can shed load before a long frame queue builds.
  // A single shader compilation spike still cannot trigger a resize.
  high=milliseconds>2*budget?high+3:milliseconds>.92*budget?high+1:Math.max(0,high-2)
  low=milliseconds<.66*budget?low+1:Math.max(0,low-3)
  if(step>minStep&&high>=5){
   step=Math.max(minStep,step-(milliseconds>1.3*budget?2:1))
  }else if(step<16&&low>=20){
   step++
  }else{
   if(step===minStep)high=0
   if(step===16)low=0
   return step/16
  }
  high=low=0
  settle=4
  return step/16
 }
 return {update,get scale(){return step/16}}
}
