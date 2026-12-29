import {Quaternion,Vector3} from 'three'
import {createAnimator,type Clip} from '../../../runtime/animation/src/clip.ts'
import {createPose,type Skeleton} from '../../../runtime/animation/src/core.ts'
import {createMotionAnalysis} from '../../../runtime/animation/src/analysis.ts'
import {inspectJointLimits} from '../../../runtime/animation/src/limits.ts'
import type {Vec3} from '../../../runtime/animation/src/rig.ts'

export type ClipAuditContact={
  name:string,curve:string,probes:readonly {bone:string,offset:Vec3,label?:string}[]
}
export type ClipAuditOptions={
  skeleton:Skeleton,root:string,fps?:number,contacts:readonly ClipAuditContact[]
  torso?:{pelvis:string,neck:string}
  posture?:{pelvis:string,knees:readonly string[]}
  floor?:number|((x:number,z:number)=>number),plantBand?:number
}
export type ClipAuditTake={clip:Clip,loop:boolean}
export type ClipPeak={value:number,bone:string,frame:number}
export type ClipAuditReport={
  name:string,frames:number,airborneFrames:number,dutyFactor:number,dutyByCurve:Record<string,number>
  driftMm:ClipPeak,plantedHeightMm:ClipPeak,penetrationMm:ClipPeak
  violations:number,worstLimitDeg:ClipPeak,angularAcceleration:ClipPeak,rootAcceleration:ClipPeak
  cadence:number,strideM:number,meanLeanDeg?:number
  posture?:{meanPelvisHeightM:number,medianKneeFlexionDeg:number}
  seam?:{angleDeg:ClipPeak,distanceMm:ClipPeak,spin:ClipPeak,speed:ClipPeak,duplicate30:boolean,duplicate60:boolean}
}
export type ClipAuditThresholds=Partial<Record<
  'driftMm'|'plantedHeightMm'|'penetrationMm'|'violations'|'worstLimitDeg'|'angularAcceleration'|'rootAcceleration'|
  'seamAngleDeg'|'seamDistanceMm'|'seamSpin'|'seamSpeed'|'maxAirborneFrames'|'minAirborneFrames',number>
> & {rejectDuplicates?:boolean}

const degrees=180/Math.PI
const vec=(v:Vec3)=>new Vector3(...v)
const peak=():ClipPeak=>({value:0,bone:'',frame:0})
function measure(p:ClipPeak,value:number,bone:string,frame:number){
  if(!Number.isFinite(value))throw Error('Invalid measurement at '+bone+'@'+frame)
  if(value>p.value)Object.assign(p,{value,bone,frame})
}

/** Measure decoded playback. Loop endpoints close the curve and are not counted twice. */
export function auditClips(options:ClipAuditOptions,takes:readonly ClipAuditTake[]):ClipAuditReport[]{
  const {skeleton,root,contacts,fps=30,torso,posture,floor=0,plantBand=.005}=options
  const heightAt=typeof floor==='function'?floor:()=>floor
  if(!(fps>0&&Number.isFinite(fps))||!contacts.length||!(plantBand>=0))throw Error('Invalid clip audit settings')
  const animator=createAnimator(skeleton)
  const channels=contacts.map(({curve})=>{
    const i=skeleton.curves.indexOf(curve)
    if(i<0)throw Error('Unknown contact curve '+curve)
    return i
  })
  if(torso){skeleton.index(torso.pelvis);skeleton.index(torso.neck)}
  if(posture){
    skeleton.index(posture.pelvis)
    if(!posture.knees.length)throw Error('Expected at least one knee')
    for(const name of posture.knees)skeleton.index(name)
  }
  return takes.map(({clip,loop})=>{
    const bound=animator.bind(clip),count=Math.max(1,Math.round(clip.duration*fps)),dt=clip.duration/count
    const frames=loop?count:count+1
    const analysis=createMotionAnalysis(skeleton,{root,bones:skeleton.names,contacts,floor})
    const driftMm=peak(),plantedHeightMm=peak(),penetrationMm=peak(),worstLimitDeg=peak()
    const angularAcceleration=peak(),rootAcceleration=peak()
    let airborneFrames=0,violations=0,steps=0,travel=0,lean=0,pelvisHeight=0
    const knees:number[]=[],support=contacts.map(()=>0)
    const pose=createPose(skeleton)
    const samples=Array.from({length:count+1},(_,i)=>{
      bound.sample(i===count?clip.duration:i*dt,pose)
      const stage=analysis.sample(pose,dt).stages.final
      const planted=channels.map(c=>pose.curves[c]>.5)
      inspectJointLimits(pose,(bone,value,limit,axis)=>{
        violations++
        measure(worstLimitDeg,Math.abs(value-limit)*degrees,bone+'.'+axis,i)
      })
      for(const [name,j] of Object.entries(stage.joints)){
        if(j.angularAcceleration)measure(angularAcceleration,Math.hypot(...j.angularAcceleration),name,i-1)
      }
      if(stage.rootAcceleration)measure(rootAcceleration,Math.hypot(...stage.rootAcceleration),root,i-1)
      if(i<frames){
        if(!planted.some(Boolean))airborneFrames++
        planted.forEach((on,j)=>{if(on)support[j]++})
        const joints=stage.joints
        if(torso){
          const up=vec(joints[torso.neck].position).sub(vec(joints[torso.pelvis].position))
            .applyQuaternion(new Quaternion(...joints[root].worldRotation).normalize().invert())
          lean+=Math.atan2(up.z,up.y)*degrees
        }
        if(posture){
          const [x,y,z]=joints[posture.pelvis].position
          pelvisHeight+=y-heightAt(x,z)
          for(const knee of posture.knees){
            const q=new Quaternion(...joints[knee].rotation).normalize()
            knees.push(2*Math.acos(Math.min(1,Math.abs(q.w)))*degrees)
          }
        }
      }
      return {joints:stage.joints,feet:stage.contacts,planted}
    })
    const joint=(i:number,name:string)=>samples[i].joints[name]
    const position=(i:number,name:string)=>vec(joint(i,name).position)
    const rotation=(i:number,name:string)=>new Quaternion(...joint(i,name).worldRotation).normalize()
    // Compose end * inverse(start) once for every probe and joint on lap two.
    const turn=rotation(count,root).multiply(rotation(0,root).invert())
    const shift=position(count,root).sub(position(0,root).applyQuaternion(turn))
    const nextLap=(p:Vector3)=>p.applyQuaternion(turn).add(shift)
    for(let i=1;i<=count;i++)travel+=position(i,root).distanceTo(position(i-1,root))
    for(const [side,{name,probes}] of contacts.entries()){
      const anchors=new Map<number,Vector3>()
      for(let i=0;i<frames;i++){
        const prev=i?i-1:loop?count-1:null
        if(prev!==null&&samples[i].planted[side]&&!samples[prev].planted[side])steps++
      }
      // Include the actual closing key even if playback wraps over a broken seam.
      for(let i=0;i<(loop?2:1)*samples.length;i++){
        const f=i%samples.length,sample=samples[f]
        const planted=sample.planted[side]
        let clearance=Infinity
        sample.feet[side].probes.forEach(({position},j)=>{
          const key=name+'.'+(probes[j].label??j)
          const p=vec(position)
          if(i>count)nextLap(p)
          const height=p.y-heightAt(p.x,p.z)
          measure(penetrationMm,-height*1000,key,f)
          clearance=Math.min(clearance,height)
          if(!planted||Math.abs(height)>plantBand){anchors.delete(j);return}
          p.y=0
          const anchor=anchors.get(j)
          if(anchor)measure(driftMm,p.distanceTo(anchor)*1000,key,f)
          else anchors.set(j,p)
        })
        if(planted)measure(plantedHeightMm,Math.abs(clearance)*1000,name,f)
      }
    }
    const dutyByCurve=Object.fromEntries(contacts.map(({curve},i)=>[curve,support[i]/frames]))
    const report:ClipAuditReport={name:clip.name,frames,airborneFrames,dutyByCurve,
      dutyFactor:support.reduce((a,b)=>a+b,0)/(frames*channels.length),
      driftMm,plantedHeightMm,penetrationMm,violations,worstLimitDeg,angularAcceleration,rootAcceleration,
      cadence:60*steps/clip.duration,strideM:steps?2*travel/steps:0}
    if(torso)report.meanLeanDeg=lean/frames
    if(posture){
      knees.sort((a,b)=>a-b)
      const mid=Math.floor(knees.length/2)
      report.posture={meanPelvisHeightM:pelvisHeight/frames,medianKneeFlexionDeg:(knees[mid]+knees[knees.length-1-mid])/2}
    }
    if(loop){
      const angleDeg=peak(),distanceMm=peak(),spin=peak(),speed=peak()
      for(const name of skeleton.names){
        measure(angleDeg,rotation(0,name).premultiply(turn).angleTo(rotation(count,name))*degrees,name,count)
        measure(distanceMm,position(count,name).distanceTo(nextLap(position(0,name)))*1000,name,count)
        // Local angular rates already share a basis. World linear rates need the lap rotation.
        const angular=vec(joint(count,name).angularVelocity!).distanceTo(vec(joint(1,name).angularVelocity!))
        const outgoing=position(1,name).sub(position(0,name)).applyQuaternion(turn)
        const linear=position(count,name).sub(position(count-1,name)).distanceTo(outgoing)/dt
        measure(spin,angular,name,count)
        measure(speed,linear,name,count)
        measure(angularAcceleration,angular/dt,name,0)
        if(name===root)measure(rootAcceleration,linear/dt,root,0)
      }
      const duplicate=(rate:number)=>{
        if(clip.duration<=1/rate)return false
        const start=bound.sample(0,createPose(skeleton),{inPlace:root})
        const prior=bound.sample(clip.duration-1/rate,createPose(skeleton),{inPlace:root})
        for(let i=0;i<prior.rotations.length;i+=4){
          const a=new Quaternion().fromArray(prior.rotations,i).normalize()
          const b=new Quaternion().fromArray(start.rotations,i).normalize()
          if(a.angleTo(b)>1e-6)return false
        }
        return prior.translations.every((v,i)=>Math.abs(v-start.translations[i])<=1e-6)
          &&prior.scales.every((v,i)=>Math.abs(v-start.scales[i])<=1e-6)
      }
      report.seam={angleDeg,distanceMm,spin,speed,duplicate30:duplicate(30),duplicate60:duplicate(60)}
    }
    return report
  })
}

export function formatClipAudit(reports:readonly ClipAuditReport[]){
  const show=(p:ClipPeak,unit:string)=>p.value.toFixed(3)+unit+(p.bone?' '+p.bone+'@'+p.frame:'')
  return reports.map(r=>{
    const fields=[r.name,'drift '+show(r.driftMm,'mm'),'plant height '+show(r.plantedHeightMm,'mm'),
      'penetration '+show(r.penetrationMm,'mm'),'flight '+r.airborneFrames+'/'+r.frames,
      'duty '+(100*r.dutyFactor).toFixed(1)+'%','limits '+r.violations+' worst '+show(r.worstLimitDeg,'°'),
      show(r.angularAcceleration,'rad/s²'),show(r.rootAcceleration,'m/s²'),
      r.cadence.toFixed(1)+' steps/min',r.strideM.toFixed(2)+'m/stride']
    if(r.meanLeanDeg!==undefined)fields.push(r.meanLeanDeg.toFixed(1)+'° lean')
    if(r.posture)fields.push(r.posture.meanPelvisHeightM.toFixed(4)+'m pelvis',r.posture.medianKneeFlexionDeg.toFixed(2)+'° knee')
    if(r.seam){
      const s=r.seam
      fields.push('seam '+[show(s.angleDeg,'°'),show(s.distanceMm,'mm'),show(s.spin,'rad/s'),show(s.speed,'m/s')].join(', '),
        'duplicate 30/60 Hz '+s.duplicate30+'/'+s.duplicate60)
    }
    return fields.join(' | ')
  }).join('\n')
}

export function assertClipAudit(reports:readonly ClipAuditReport[],thresholds:ClipAuditThresholds){
  const failures:string[]=[]
  for(const r of reports){
    const check=(key:Exclude<keyof ClipAuditThresholds,'rejectDuplicates'>,value:number)=>{
      const limit=thresholds[key]
      if(limit!==undefined&&(key==='minAirborneFrames'?value<limit:value>limit))
        failures.push(r.name+' '+key+' measured '+value+', limit '+limit)
    }
    for(const key of ['driftMm','plantedHeightMm','penetrationMm','worstLimitDeg','angularAcceleration','rootAcceleration'] as const)
      check(key,r[key].value)
    check('violations',r.violations)
    check('maxAirborneFrames',r.airborneFrames)
    check('minAirborneFrames',r.airborneFrames)
    if(r.seam){
      check('seamAngleDeg',r.seam.angleDeg.value)
      check('seamDistanceMm',r.seam.distanceMm.value)
      check('seamSpin',r.seam.spin.value)
      check('seamSpeed',r.seam.speed.value)
      if(thresholds.rejectDuplicates&&(r.seam.duplicate30||r.seam.duplicate60))failures.push(r.name+' duplicate seam pose')
    }
  }
  if(failures.length)throw Error(failures.join('\n'))
}
