import {createAnimator,type Skeleton} from '@bungine/renderer/animation'
import {loadClipPack} from '@bungine/renderer/animation/clips'
import {loadMotionDatabase} from '@bungine/renderer/animation/matching'

export type Stance='standing'|'backpedal'|'crouch'
export type Role='idle'|'move'|'arc'|'shift'|'start'|'stop'|'cut'|'slope'|'transition'|'combo'
export type SpeedTier='idle'|'walk'|'jog'|'run'|'fast'|'any'
export type ClipEvents={
  actionKind?:'jump'|'drop'|'vault'|'clamber'
  handSide?:'left'|'right'
  launch?:number
  touchdown?:number
  impulse?:number
  trimScale?:number
  airStart?:number
  plant?:number
  release?:number
  leftRelease?:number
  rightRelease?:number
  supportStart?:number
  supportEnd?:number
  cancel?:number
  equip?:number
  reachEnd?:number
  end?:number
}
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
    const events=((m.events??{}) as ClipEvents)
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
      if(!segmentSpeeds||!segmentSpeeds.length||clip.duration<=0)return 0
      const u=Math.max(0,Math.min(1,time/clip.duration))
      const idx=Math.round(u*(segmentSpeeds.length-1))
      return segmentSpeeds[idx]
    }

    function remainingYaw(time:number){
      if(loop||time>=clip.duration)return 0
      return quatYaw(bound.rootMotion('root',time,clip.duration,false).rotation)
    }

    const rm=bound.rootMotion('root',0,clip.duration,false).translation
    const clipGrade=rm[2]>.15?Math.max(-.6,Math.min(.6,rm[1]/rm[2])):0

    // Automatically detect single-frame root-spin glitches in cut clips (e.g. >12 rad/s spike)
    // so motion matching skips corrupt cuts without hardcoding clip names.
    let maxSpinRate=0
    if(role==='cut'&&clip.duration>1/30){
      const steps=Math.floor(clip.duration*30)
      for(let f=0;f<steps;f++){
        const q=bound.rootMotion('root',f/30,(f+1)/30,false).rotation
        const spin=Math.abs(2*Math.atan2(q[1],q[3]))*30
        if(spin>maxSpinRate)maxSpinRate=spin
      }
    }

    return [clip.name,{
      clip,stance:tag,family,role,speedTier,fromTier,loop,turnAngle,travelAngle,clipGrade,maxSpinRate,
      entryStart,entryEnd,events,
      bound,speeds,segmentSpeed,remainingYaw,ticks:Math.round(60*clip.duration)
    }]
  }))

  // Derive standing idle take, hub speed thresholds, and top hub speed dynamically from the
  // loaded library so regenerated packs with different clip speeds adapt automatically.
  const hubSpeeds=new Map<SpeedTier,number>()
  let idleTake:ReturnType<typeof clips.get>|undefined
  for(const take of clips.values()){
    if(!idleTake&&take.stance==='standing'&&take.role==='idle'&&take.loop)idleTake=take
    if(take.stance==='standing'&&take.role==='move'&&take.loop&&take.travelAngle===undefined){
      const spd=take.segmentSpeed(0)
      if(spd>0)hubSpeeds.set(take.speedTier,spd)
    }
  }
  const walkSpd=hubSpeeds.get('walk')??1.45
  const jogSpd=hubSpeeds.get('jog')??2.30
  const runSpd=hubSpeeds.get('run')??3.40
  const fastSpd=hubSpeeds.get('fast')??4.80
  const walkCut=(walkSpd+jogSpd)*.5
  const jogCut=(jogSpd+runSpd)*.5
  const runCut=(runSpd+fastSpd)*.5
  const maxHubSpeed=Math.max(runSpd,fastSpd)
  const tierOf=(speed:number):SpeedTier=>speed<walkCut?'walk':speed<jogCut?'jog':speed<runCut?'run':'fast'
  const transitionTier=(goal:number):SpeedTier=>!goal?'idle':goal<walkCut?'walk':'jog'
  const aimTier=(goal:number):SpeedTier=>goal<(walkSpd+jogSpd)*.45?'walk':'run'

  function required(name:string){
    const take=clips.get(name)
    if(!take)throw Error('Missing take '+name)
    return take
  }
  if(!idleTake)throw Error('Missing standing idle loop take')
  return {db,clips,required,idleTake,maxHubSpeed,tierOf,transitionTier,aimTier}
}
export type Library=ReturnType<typeof loadLibrary>
export type Take=ReturnType<Library['required']>
