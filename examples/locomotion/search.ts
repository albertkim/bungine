import {deckStrike} from './clamber.ts'
import {copyPose,createAnimator,createPose,layer,type Pose} from '@bungine/renderer/animation'
import {loadMotionDatabase} from '@bungine/renderer/animation/matching'
import {createContactPhase,createCrossfade,inPhaseWindow} from '@bungine/renderer/animation/transitions'
import {rig,horizons} from './rig.ts'
import {dt,forecast,stairs,walkSpeed,type Motor,type MotorInput} from './motor.ts'
import {isLoop,type Stride} from './library.ts'

const forward=(s:Stride)=>s.z>0&&Math.abs(s.x)<.001
function motions(library:Stride[],table:Uint8Array){
  const loops=library.filter(isLoop)
  const clips=loops.map(s=>s.clip)
  const byClip=new Map(loops.map(s=>[s.clip,s]))
  const linear=loadMotionDatabase(table,rig,clips)
  let indexed:typeof linear|undefined
  const idle=loops.filter(s=>s.role==='idle'),ready=idle[0]
  if(idle.length!==1)throw Error('Expected one idle loop')
  const straight=loops.filter(forward)
  if(!straight.length)throw Error('Expected a forward gait')
  const closest=(speed:number)=>straight.reduce((a,b)=>Math.abs(a.z-speed)<=Math.abs(b.z-speed)?a:b)
  return {library,ready,closest,byClip,linear,get indexed(){return indexed??=loadMotionDatabase(table,rig,clips,{indexed:true})}}
}

export function createSearch(library:Stride[],table:Uint8Array){
  let set=motions(library,table)
  const sets=new Map([[library,set]])
  const player=createAnimator(rig),candidate=createPose(rig)
  const contactPhase=createContactPhase(rig,[{curve:'leftPlant',phase:0},{curve:'rightPlant',phase:.5}])
  const cycling=(s:Stride)=>s.role==='gait'
  // Moving loops share a left strike at phase zero.
  const fade=createCrossfade(player,set.ready,{loop:isLoop,synchronized:cycling})
  const {current}=fade
  const previous=copyPose(current,createPose(rig))
  const outgoing=createPose(rig),incoming=createPose(rig)
  let change=0
  let lastSpeed=0,driving=false,ticks=0,score=0,searchMs=0,cuts=0
  const path:Motor[]=[]
  function reset(){
    ticks=score=searchMs=cuts=lastSpeed=change=0
    path.length=0
    driving=false
    fade.cut(set.ready,0,true)
    fade.sample(0,0)
    copyPose(current,previous)
  }
  function switchTo(next:Stride[],table:Uint8Array,adapt:(p:Pose)=>void){
    set=sets.get(next)??motions(next,table)
    sets.set(next,set)
    const stride=next.find(s=>s.clip.name===fade.entry.clip.name)!
    // Refit both velocity samples to avoid reading the higher sole as a step.
    adapt(current)
    adapt(previous)
    fade.cut(stride,fade.time/fade.entry.clip.duration*stride.clip.duration,true)
    // Decay the pose difference while the new stride moves immediately.
    copyPose(current,outgoing)
    player.sample(stride.clip,fade.time,incoming,{loop:isLoop(stride)})
    change=1
  }

  // Match both sides within the part of each take that fits the motor's
  // acceleration. Penalize skipping ahead into a planted braking foot.
  function transfer(name:string,frame:number){
    const {ready,library}=set
    let best=Infinity,winner=ready,at=0
    for(const s of library){
      if(isLoop(s)||!s.clip.name.startsWith(name+' '))continue
      for(let i=frame-3;i<=frame+3;i++){
        player.sample(s.clip,i/30,candidate,{loop:false})
        let cost=.018*(i-frame)**2
        for(const foot of [0,1])cost+=.18*(current.curves[foot]-candidate.curves[foot])**2
        for(const bone of [11,17,22,23,24,26,27,28]){
          let dot=0
          for(let k=bone*4;k<bone*4+4;k++)dot+=current.rotations[k]*candidate.rotations[k]
          cost+=1-dot*dot
        }
        if(cost<best){best=cost;winner=s;at=i/30}
      }
    }
    if(winner!==ready){
      fade.cut(winner,at)
      cuts++
    }
  }

  function advance(m:Motor,input:MotorInput,index:boolean,resume=false,walkLanding=false,vaultSide=0){
    const {ready,closest,byClip}=set
    const speed=Math.hypot(m.vx,m.vz)
    const strafe=input.strafe||m.shuffle||m.diagonal
    const drive=!!(input.x||input.z)
    const free=m.grounded&&!m.windup&&m.runningJump<0&&!m.handling&&!m.carrying&&!m.crouched
    function rate(gait:Stride){
      if(m.clamber&&gait===closest(3.15))return .46
      if(m.clamber||!cycling(gait)||input.walk&&stairs(m.x,m.z))return 1
      const travel=m.vault===null?speed:m.vaultSpeed
      return Math.max(.42,Math.min(1.18,travel/Math.hypot(gait.x,gait.z)))
    }
    fade.advance(dt,rate)
    // The right heel takes the first step beyond the ledge.
    if(m.clamber?.tick===deckStrike){
      const exit=drive?closest(input.walk?walkSpeed[m.style]:3.15):ready
      fade.cut(exit,drive?exit.clip.duration*.5:0,true)
      cuts++
    }
    // Begin unwinding into the landing stride before the feet descend.
    if(m.vault!==null&&m.vaultTick===Math.floor(m.vaultTicks*.6)&&m.vaultSpeed>.65){
      const gait=closest(m.vaultSpeed)
      const duration=gait.clip.duration
      const strike=vaultSide===1?.52:0
      const remaining=(m.vaultTicks-m.vaultTick)*dt
      fade.cut(gait,(duration*(1+strike)-remaining*rate(gait))%duration)
      cuts++
    }
    const active=fade.entry
    if(free&&!drive&&driving&&lastSpeed>1.9&&(forward(active)||!isLoop(active)&&active.clip.name.startsWith('Start')))
      transfer(lastSpeed>4.25?'Sprint stop':'Jog stop',10)
    else if(free&&drive&&!driving&&!input.walk&&!strafe&&lastSpeed<.1&&active===ready&&
      input.x*Math.sin(m.yaw)+input.z*Math.cos(m.yaw)>.7)
      transfer('Start',12)
    lastSpeed=speed
    driving=drive
    const {entry:stride,time}=fade
    const once=!isLoop(stride)
    const starting=once&&stride.clip.name.startsWith('Start')
    const handoff=once&&(starting&&(strafe||input.walk||speed<.03)||starting!==drive||!free||time>=stride.clip.duration-.19)
    if(((ticks++%4===0&&!once&&(fade.progress===1||stride===ready&&drive))||resume||handoff)&&m.grounded&&!m.windup){
      // Predict held controls with the actual collision and acceleration rules.
      const held={...input,jump:false,interact:false,vault:false,cover:false}
      const c=Math.cos(m.yaw),s=Math.sin(m.yaw)
      const trajectory=horizons.map((horizon,i)=>{
        const f=path[i]=forecast(m,held,Math.round(horizon/dt))
        const x=f.x-m.x,z=f.z-m.z,turn=f.yaw-m.yaw
        return {horizon,position:[c*x-s*z,0,s*x+c*z],facing:[Math.sin(turn),Math.cos(turn)]}
      })
      const db=index?set.indexed:set.linear
      const start=performance.now()
      const blocked=speed<.03&&path[0].x===m.x&&path[0].z===m.z
      const rest=!!m.exchange&&speed<.36&&Math.hypot(input.x,input.z)<.32||!drive&&speed<(stride.style&&cycling(stride)?.93:.4)*walkSpeed[m.style]||!!m.handling&&speed<.1||blocked
      const coast=!drive&&!m.handling&&cycling(stride)
      // A side tap can reverse again before the longest prediction. Use
      // near-term displacement to reject clips that move the wrong way.
      const [across,,ahead]=trajectory[0].position
      const lateral=m.shuffle||input.strafe&&Math.abs(across)>1.25*Math.abs(ahead)&&Math.abs(m.yawRate)<3
      const shifting=lateral&&Math.abs(across)<.08
      // A wall in the forecast should not trigger a walk while still sprinting.
      // A sprint reversal briefly crosses zero. Keep the running cadence
      // if the motor is already accelerating out of the turn.
      const relaunch=input.sprint&&Math.abs(m.yawRate)>3&&Math.hypot(path[0].vx,path[0].vz)>3.15
      const minimum=m.diagonal&&!input.walk&&speed>1.8?2:strafe?0:speed>4.8?4:speed>2.7||relaunch?2:0
      // A landing is already a strike. Resume on that side of the cycle,
      // so the other leg swings through instead of repeating the step.
      const strike=contactPhase(current)
      const matchPhase=!resume&&cycling(stride)
      const phase=time/stride.clip.duration
      const result=db.search({pose:current,previous,dt,trajectory},{
        continuation:resume||once?undefined:{clipId:stride.clip.name,time},transitionCost:.15,
        weights:{positions:.32,velocities:.16,curves:.12,trajectory:2.6,facing:0},
        eligible:(clip,at)=>{
          if(rest||clip===ready.clip)return rest&&clip===ready.clip
          if(coast&&clip!==stride.clip)return false
          const gait=byClip.get(clip)!
          const candidatePhase=at/clip.duration
          if(walkLanding&&forward(gait)){
            if(input.walk&&!coast&&gait.z>2)return false
            if(!inPhaseWindow(candidatePhase,strike,.001,.07))return false
          }
          if(coast)return true
          if(matchPhase&&!inPhaseWindow(candidatePhase,phase,.08))return false
          // Diagonals compete with the cardinal loops only in the matching quadrant.
          if(Math.abs(gait.x)>.001&&Math.abs(gait.z)>.001){
            return strafe&&gait.x*across>0&&gait.z*ahead>0
          }
          if(lateral)return shifting?Math.abs(gait.x)>.1:gait.x*across>0
          if(strafe&&ahead<0&&Math.abs(m.yawRate)<3)return gait.z<0
          if(resume&&m.runningJump>=0&&speed<4.35&&gait.z>4)return false
          if(input.walk&&speed<1.85&&!m.carrying&&forward(gait))return !!gait.style
          return forward(gait)&&gait.z>minimum
        }
      })
      searchMs+=.2*(performance.now()-start-searchMs)
      if(result){
        score=result.cost
        if(resume||result.clip!==stride.clip){
          fade.cut(byClip.get(result.clip)!,result.time,resume)
          cuts++
        }
      }
    }
    copyPose(current,previous)
    // Keep the outgoing swing through the first braking contact.
    const settling=fade.entry===ready&&free&&!m.weapon&&!m.cover&&input.walk
    fade.sample(dt,settling?.46:once&&!starting?.21:.16)
    if(change){
      change=Math.max(0,change-dt/.16)
      layer(current,outgoing,{curves:false,weight:change*change*(3-2*change),additiveFrom:incoming},current)
    }
  }
  function seed(pose:typeof current,prior=current){
    copyPose(prior,previous)
    copyPose(pose,current)
  }
  return {current,path,advance,reset,seed,switchTo,
    // Inspect the incoming sample only on demand. The search scratch pose is free after advance.
    sampleIncoming(){return player.sample(fade.entry.clip,fade.time,candidate,{loop:isLoop(fade.entry)})},
    get stride(){return fade.entry},
    status(){
      const {entry:stride,time}=fade
      const phase=time/stride.clip.duration
      return {clip:stride.clip.name,phase,frame:Math.floor(phase*(stride.frames-1))}
    },
    stats:()=>({'Poses':set.linear.size,'Search ms':searchMs.toFixed(3),'Match cost':score.toFixed(2),'Cuts':cuts})}
}
