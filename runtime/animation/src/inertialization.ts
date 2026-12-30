import {checkOutput,copyPose,createPose,type Pose,type Skeleton} from './core.ts'
import {multiply} from './math.ts'
import {validateScale} from './rig.ts'

export type InertializationOptions = {duration?:number,maxAngularSpeed?:number,maxLinearSpeed?:number}

const minScale=2**-149, maxScale=(2-2**-23)*2**127 // Positive finite Float32 range

function checkSeconds(seconds:number){
  if(!Number.isFinite(seconds) || seconds<0) throw new RangeError('Expected finite nonnegative seconds')
}

/** Keep one per character. Feed ordinary playback through update to record the displayed velocity. */
export function createInertializer(skeleton:Skeleton, {duration=0.2,maxAngularSpeed=10,maxLinearSpeed=5}:InertializationOptions={}){
  checkSeconds(duration)
  const output=createPose(skeleton), first=createPose(skeleton)
  let previous=createPose(skeleton), current=createPose(skeleton)
  let initialized=false, interval=0, elapsed=0, length=0
  const count=skeleton.names.length, q=new Float32Array(4)
  const maxHalfRate=maxAngularSpeed*.5
  function channels(){
    return {
      translations:new Float64Array(3*count), rotations:new Float64Array(3*count),
      scales:new Float64Array(count), curves:new Float64Array(skeleton.curves.length)
    }
  }
  type Channels=ReturnType<typeof channels>
  const offset=channels(), outgoing=channels(), incoming=channels()

  function clampVelocity(ch:Channels){
    for(let b=0;b<count;b++){
      const i=3*b
      const lv=Math.hypot(ch.translations[i],ch.translations[i+1],ch.translations[i+2])
      if(lv>maxLinearSpeed){
        const s=maxLinearSpeed/lv
        ch.translations[i]*=s; ch.translations[i+1]*=s; ch.translations[i+2]*=s
      }
      const av=Math.hypot(ch.rotations[i],ch.rotations[i+1],ch.rotations[i+2])
      if(av>maxHalfRate){
        const s=maxHalfRate/av
        ch.rotations[i]*=s; ch.rotations[i+1]*=s; ch.rotations[i+2]*=s
      }
    }
    for(let i=0;i<ch.curves.length;i++){
      if(ch.curves[i]>20)ch.curves[i]=20
      else if(ch.curves[i]<-20)ch.curves[i]=-20
    }
  }

  function difference(from:Pose,to:Pose,seconds:number,result:Channels){
    for(let i=0;i<result.translations.length;i++) result.translations[i]=(to.translations[i]-from.translations[i])/seconds
    for(let i=0;i<result.curves.length;i++) result.curves[i]=(to.curves[i]-from.curves[i])/seconds
    for(let b=0;b<count;b++){
      const i=3*b, j=4*b
      result.scales[b]=Math.log(to.scales[i]/from.scales[i])/seconds
      // Quaternion logarithm in the starting joint's frame, taking the shorter arc.
      multiply(q,0,from.rotations,j,to.rotations,j,true)
      const s=Math.hypot(q[0],q[1],q[2])
      const sign=Math.sign(q[3] || q[0] || q[1] || q[2])
      const factor=s ? sign*Math.atan2(s,Math.abs(q[3]))/(s*seconds) : 0
      for(let k=0;k<3;k++) result.rotations[i+k]=q[k]*factor
    }
  }

  function appendRotation(out:Float32Array,b:number,delta:Float64Array,weight:number){
    const i=3*b, j=4*b
    const angle=Math.hypot(delta[i],delta[i+1],delta[i+2])
    if(!angle || !weight) return
    const factor=Math.sin(angle*weight)/angle
    for(let k=0;k<3;k++) q[k]=delta[i+k]*factor
    q[3]=Math.cos(angle*weight)
    multiply(out,j,out,j,q,0)
  }

  function apply(out:Pose){
    // Cubic Hermite residual with zero value and slope at the end.
    const u=elapsed/length, tail=(1-u)**2, a=(1+2*u)*tail, v=elapsed*tail
    for(let i=0;i<out.translations.length;i++){
      out.translations[i]+=a*offset.translations[i]+v*(outgoing.translations[i]-incoming.translations[i])
    }
    for(let i=0;i<out.curves.length;i++){
      out.curves[i]+=a*offset.curves[i]+v*(outgoing.curves[i]-incoming.curves[i])
    }
    for(let b=0;b<count;b++){
      const i=3*b
      const scale=out.scales[i]*Math.exp(a*offset.scales[b]+v*(outgoing.scales[b]-incoming.scales[b]))
      out.scales[i]=out.scales[i+1]=out.scales[i+2]=Math.max(minScale,Math.min(scale,maxScale))
      // Cancel incoming spin before the offset, then restore spin in the displayed frame.
      appendRotation(out.rotations,b,incoming.rotations,-v)
      appendRotation(out.rotations,b,offset.rotations,a)
      appendRotation(out.rotations,b,outgoing.rotations,v)
    }
  }

  return {
    /** Capture the incoming sample at the cut. The next positive step estimates its velocity. */
    transition(firstTarget:Pose,seconds=duration){
      checkSeconds(seconds)
      validateScale(firstTarget)
      copyPose(firstTarget,first)
      elapsed=0
      length=initialized ? seconds : 0
      if(!length){
        copyPose(first,current)
        initialized=true
        interval=0
        return
      }
      difference(first,current,1,offset)
      if(interval){difference(previous,current,interval,outgoing); clampVelocity(outgoing)}
      else difference(current,current,1,outgoing)
    },
    /** Advance by dt seconds. The default output is reused and may be edited after sampling. */
    update(target:Pose,dt:number,out=output):Pose{
      checkSeconds(dt)
      checkOutput(skeleton,out)
      if(target.skeleton!==skeleton) throw Error('Mismatched skeleton')
      validateScale(target)
      if(initialized && dt>0){
        const buffer=previous
        previous=current
        current=buffer
        interval=dt
      }
      if(length && !elapsed && !dt) return copyPose(current,out)
      copyPose(target,current)
      if(length){
        if(!elapsed && dt<length){difference(first,target,dt,incoming); clampVelocity(incoming)}
        elapsed+=dt
        if(elapsed>=length) length=0
        else apply(current)
      }
      initialized=true
      return copyPose(current,out)
    },
    reset(){
      initialized=false
      interval=length=elapsed=0
    }
  }
}
