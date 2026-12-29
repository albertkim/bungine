import {createAnimator,type Skeleton} from '@bungine/renderer/animation'
import {loadClipPack} from '@bungine/renderer/animation/clips'
import {loadMotionDatabase} from '@bungine/renderer/animation/matching'

export type Stance='standing'|'backpedal'|'crouch'
export type Role='idle'|'move'|'arc'|'shift'|'start'|'stop'|'cut'|'slope'|'transition'|'combo'
export type SpeedTier='idle'|'walk'|'jog'|'run'|'fast'|'any'
export const horizons=[.2,.4,.6]

const quatYaw=(q:readonly number[]|Float32Array)=>Math.atan2(2*(q[3]*q[1]+q[0]*q[2]),1-2*(q[0]*q[0]+q[1]*q[1]))

export function loadLibrary(skeleton:Skeleton,bytes:Uint8Array,table:Uint8Array){
  const entries=loadClipPack(bytes,skeleton)
  const db=loadMotionDatabase(table,skeleton,entries.map(e=>e.clip),{indexed:true})
  const animator=createAnimator(skeleton)
  const clips=new Map(entries.map(({clip,metadata})=>{
    const m=(metadata??{}) as Record<string,unknown>
    const stance=m.stance
    const tag:Stance|undefined=stance==='standing'||stance==='crouch'||stance==='backpedal'?stance:undefined
    const family=m.family as string|undefined
    if(!tag&&family!=='combat'&&family!=='traversal')throw Error('Invalid take '+clip.name)
    const loop=Boolean(m.loop)
    const role=(m.role as Role|undefined)??'move'
    const speedTier=(m.speedTier as SpeedTier|undefined)??'any'
    const fromTier=m.fromTier as SpeedTier|undefined
    const turnAngle=typeof m.turnAngle==='number'?m.turnAngle:0
    const travelAngle=typeof m.travelAngle==='number'?m.travelAngle:undefined
    const entryStart=typeof m.entryStart==='number'?m.entryStart:0
    const entryEnd=typeof m.entryEnd==='number'?m.entryEnd:clip.duration
    const bound=animator.bind(clip)

    const path=clip.tracks.find(t=>t.name==='root'&&t.path==='translation')
    const speeds=tag&&path?Float32Array.from(path.times,(_,i)=>{
      const j=Math.min(path.times.length-1,i+3),k=Math.min(i,j-1)
      return Math.hypot(path.values[j*3]-path.values[k*3],path.values[j*3+2]-path.values[k*3+2])/
        (path.times[j]-path.times[k])
    }):undefined

    // Per-frame smoothed segment speed (eliminates within-stride plant/push pumping
    // while accurately tracking multi-speed takes like hub_crouch and hub_aim_fwd).
    let loopSpeed=0
    let segmentSpeeds:Float32Array|undefined
    if(speeds&&speeds.length){
      if(loop&&path){
        // Sum true path arc length so curved arc loops get their exact ground speed, not chord length.
        let dist=0
        for(let i=1;i<path.times.length;i++){
          dist+=Math.hypot(path.values[i*3]-path.values[(i-1)*3],path.values[i*3+2]-path.values[(i-1)*3+2])
        }
        loopSpeed=dist/clip.duration
      }else{
        const n=speeds.length,win=15
        segmentSpeeds=new Float32Array(n)
        for(let i=0;i<n;i++){
          const a=Math.max(0,i-win),b=Math.min(n-1,i+win)
          let sum=0
          for(let k=a;k<=b;k++)sum+=speeds[k]
          segmentSpeeds[i]=sum/(b-a+1)
        }
      }
    }

    function segmentSpeed(time:number){
      if(loop)return loopSpeed
      if(!segmentSpeeds||!segmentSpeeds.length)return 0
      const idx=Math.max(0,Math.min(segmentSpeeds.length-1,Math.round(time*30)))
      return segmentSpeeds[idx]
    }

    function remainingYaw(time:number){
      if(loop||time>=clip.duration)return 0
      return quatYaw(bound.rootMotion('root',time,clip.duration,false).rotation)
    }

    // For cut clips, derive the exact plant-entry window directly from the clip's own root yaw
    // curve so cuts with longer braking gathers (like cut_fast) always match right before the plant.
    let effEntryStart=entryStart,effEntryEnd=entryEnd
    if(role==='cut'&&!loop){
      const totalTurn=Math.abs(remainingYaw(0))
      if(totalTurn>.6){
        let tTurn=entryEnd
        for(let t=.2;t<clip.duration-.4;t+=.05){
          if(Math.abs(remainingYaw(t))<totalTurn*.75){tTurn=t;break}
        }
        effEntryStart=Math.max(.25,tTurn-.60)
        effEntryEnd=Math.max(effEntryStart+.35,tTurn-.05)
      }
    }

    const rm=bound.rootMotion('root',0,clip.duration,false).translation
    const clipGrade=rm[2]>.15?Math.max(-.6,Math.min(.6,rm[1]/rm[2])):0

    return [clip.name,{
      clip,stance:tag,family,role,speedTier,fromTier,loop,turnAngle,travelAngle,clipGrade,
      entryStart:effEntryStart,entryEnd:effEntryEnd,
      bound,speeds,segmentSpeed,remainingYaw,ticks:Math.round(60*clip.duration)
    }]
  }))

  function required(name:string){
    const take=clips.get(name)
    if(!take)throw Error('Missing take '+name)
    return take
  }
  const idleTake=required('hub_idle')
  return {db,clips,required,idleTake}
}
export type Library=ReturnType<typeof loadLibrary>
export type Take=ReturnType<Library['required']>
