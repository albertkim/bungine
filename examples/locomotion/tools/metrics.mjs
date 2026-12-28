import {equipmentSources} from '../equipment-models.ts'
import {weapons,racks,wall} from '../equipment.ts'
import {Line3,MathUtils,Quaternion,Vector3} from 'three'
import {rig,sides} from '../rig.ts'
import {crateSize,dt} from '../motor.ts'

const body=rig.names.slice(0,30)
const up=new Vector3(0,1,0)
const {radToDeg}=MathUtils

// Approximate segment mass fractions, with the trunk and head counting for 58%.
function bodyCentre(p){
  const centre=p.Head.clone().multiplyScalar(.08)
  function segment(a,b,mass,fraction){
    centre.addScaledVector(p[a],mass*(1-fraction)).addScaledVector(p[b],mass*fraction)
  }
  segment('Hips','Neck1',.50,.46)
  for(const s of sides){
    segment(s+'Leg',s+'Shin',.10,.43)
    segment(s+'Shin',s+'Foot',.046,.43)
    segment(s+'Foot',s+'ToeBase',.014,.5)
    segment(s+'Arm',s+'ForeArm',.028,.44)
    segment(s+'ForeArm',s+'Hand',.016,.43)
    segment(s+'Hand',s+'HandMiddleEnd',.006,.5)
  }
  return centre
}

// Signed distance inside the convex hull of sole contacts padded by a 4 cm half-width.
// A single sample supports a disc, two samples support a rounded strip.
function supportMargin(points,centre){
  const turn=(a,b,c)=>(b.x-a.x)*(c.z-a.z)-(b.z-a.z)*(c.x-a.x)
  function half(points){
    const chain=[]
    for(const p of points){
      while(chain.length>1&&turn(chain.at(-2),chain.at(-1),p)<=0)chain.pop()
      chain.push(p)
    }
    return chain.slice(0,-1)
  }
  points.sort((a,b)=>a.x-b.x||a.z-b.z)
  const hull=points.length===1?points:half(points).concat(half(points.reverse()))
  const point=new Vector3(centre.x,0,centre.z),nearest=new Vector3()
  let distance=Infinity,inside=hull.length>=3
  for(const [i,a] of hull.entries()){
    const b=hull[(i+1)%hull.length]
    if(turn(a,b,point)<0)inside=false
    new Line3(a,b).closestPointToPoint(point,true,nearest)
    distance=Math.min(distance,point.distanceTo(nearest))
  }
  return .04+(inside?distance:-distance)
}

// Illustrative masses in kg. Local centres (metres) sit near each receiver or above the guard.
const weaponLoads={
  rifle:{kg:3.5,centre:[0,.075,.11]},
  pistol:{kg:.9,centre:[0,.045,.035]},
  sabre:{kg:1,centre:[0,.16,0]},
  longsword:{kg:1.5,centre:[0,.19,0]}
}
function loadedCentre(body,m,crate,prop){
  // Transfer weight around the grip-to-lift transition in playback, reversed on release.
  const lift=m.handling>0?1-m.handling:m.handling<0?-m.handling:Number(m.carrying)
  let mass=12*MathUtils.smoothstep(lift,.38,.52)
  const moment=new Vector3(crate.x,crate.y+crateSize/2,crate.z).multiplyScalar(mass)
  if(prop){
    const {kg,centre}=weaponLoads[prop.kind]
    const grip=m.exchange==='take'?m.progress:m.exchange==='return'?1-m.progress:1
    const load=kg*MathUtils.smoothstep(grip,.32,.46)
    const position=new Vector3().fromArray(centre).applyQuaternion(new Quaternion().fromArray(prop.rotation))
    moment.addScaledVector(position.add(new Vector3().fromArray(prop.position)),load)
    mass+=load
  }
  return {mass,centre:moment.addScaledVector(body,75).divideScalar(75+mass)}
}

// Quasi-static estimate along the line between sole centroids. No contact force data is available.
function leftLoad({Left,Right},centre){
  if(!Left)return Right?0:null
  if(!Right)return 100
  const span=Left.clone().sub(Right)
  if(span.lengthSq()<1e-6)return null
  return 100*MathUtils.clamp(centre.clone().sub(Right).dot(span)/span.lengthSq(),0,1)
}

// Inset centre lines and approximate radii from the runner's lofts, in metres.
// Only check selected pairs that do not share a joint.
function overlaps(out,p,offset,runway){
  function capsule(a,b,r,inset=.15){
    return {line:new Line3(a.clone().lerp(b,inset),b.clone().lerp(a,inset)),r}
  }
  const parts={Torso:capsule(p.Spine1,p.Neck1,runway?.097:.115,.22)}
  function check(a,b){
    const first=parts[a],second=parts[b]
    const distance=Math.sqrt(first.line.distanceSqToLine3(second.line))
    out[`Estimated overlap / ${a} vs ${b} (m)`]=Math.max(0,first.r+second.r-distance)
  }
  for(const s of sides){
    parts[s+'Thigh']=capsule(p[s+'Leg'],p[s+'Shin'],runway?.068:.078,.19)
    parts[s+'Shin']=capsule(p[s+'Shin'],p[s+'Foot'],runway?.041:.052,.12)
    parts[s+'Knee']=capsule(p[s+'Shin'],p[s+'Shin'],runway?.045:.058)
    parts[s+'Boot']=runway?capsule(offset(s+'Foot',-.09,0),offset(s+'ToeBase',0,.069),.038):capsule(offset(s+'Foot',-.034,-.069),offset(s+'ToeBase',0,.069),.045)
    parts[s+'Arm']=capsule(p[s+'Arm'],p[s+'ForeArm'],runway?.041:.055)
    parts[s+'ForeArm']=capsule(p[s+'ForeArm'],p[s+'Hand'],runway?.033:.044)
  }
  for(const part of ['Thigh','Shin','Knee','Boot'])check('Left'+part,'Right'+part)
  for(const [i,s] of sides.entries()){
    const other=sides[1-i]
    check(s+'Shin',other+'Thigh')
    check(s+'Boot',other+'Shin')
    check(s+'Boot',other+'Thigh')
    check(s+'Knee','Torso')
    for(const arm of sides){
      check(s+'Knee',arm+'Arm')
      check(s+'Knee',arm+'ForeArm')
    }
  }
}

// Sample the viewer’s prop vertices against obstacle bounds and a spherical helmet proxy.
const props=new Map(weapons.map(kind=>[kind,equipmentSources.filter(s=>s.id.startsWith('training-'+kind+'-'))]))
function propClearance(out,prop,head){
  const position=new Vector3().fromArray(prop.position),rotation=new Quaternion().fromArray(prop.rotation)
  const point=new Vector3()
  let inside=0,barrier=0,distance=Infinity
  const nearby=racks.filter(r=>Math.abs(r.x-position.x)<1.7&&Math.abs(r.z-position.z)<1.2)
  for(const {positions} of props.get(prop.kind)){
    for(let j=0;j<positions.length;j+=3){
      point.fromArray(positions,j).applyQuaternion(rotation).add(position)
      distance=Math.min(distance,point.distanceToSquared(head))
      barrier=Math.max(barrier,Math.min(wall.width/2-Math.abs(point.x-wall.x),
        wall.depth/2-Math.abs(point.z-wall.z),wall.height-point.y,point.y))
      if(point.y<.863||point.y>.94)continue
      for(const {x,z} of nearby){
        const depth=Math.min(.65-Math.abs(point.x-x),.16-Math.abs(point.z-z),.0385-Math.abs(point.y-.9015))
        inside=Math.max(inside,depth)
      }
    }
  }
  out['Estimated overlap / Prop vs wall (m)']=barrier
  out['Estimated overlap / Prop vs shelf (m)']=inside
  out['Estimated overlap / Prop vs helmet (m)']=Math.max(0,.115-Math.sqrt(distance))
}

export function createMetrics(onIssue){
  const previous={},local={},lastSole={}
  let velocity,unbalanced=0
  return (pose,motor,sample,prop,crate)=>{
    const out={},p={}, {joints,rootAcceleration}=sample.stages.final
    const magnitude=v=>v?Math.hypot(...v):null
    out['Motion / Hips acceleration (m/s²)']=magnitude(rootAcceleration)
    out['Motion / Speed (m/s)']=Math.hypot(motor.vx,motor.vz)
    out['Motion / Turn rate (rad/s)']=motor.yawRate
    function offset(name,y,z){
      const rotation=new Quaternion().fromArray(joints[name].worldRotation)
      return new Vector3(0,y,z).applyQuaternion(rotation).add(p[name])
    }
    for(const [i,name] of body.entries()){
      const world=new Vector3().fromArray(joints[name].position)
      p[name]=world
      out[name+' / Angular speed (rad/s)']=magnitude(joints[name].angularVelocity)
      out[name+' / Angular acceleration (rad/s²)']=magnitude(joints[name].angularAcceleration)
      // Local rotation vector in parent axes. Keep the same quaternion hemisphere between ticks.
      const q=new Quaternion().fromArray(pose.rotations,4*i)
      if((local[name]?local[name].dot(q):q.w)<0)q.set(-q.x,-q.y,-q.z,-q.w)
      local[name]=q
      const sin=Math.hypot(q.x,q.y,q.z)
      const scale=sin?radToDeg(2*Math.atan2(sin,q.w))/sin:0
      for(const axis of ['x','y','z']){
        const label=axis.toUpperCase()
        out[`${name} / World ${label} (m)`]=world[axis]
        out[`${name} / Velocity ${label} (m/s)`]=previous[name]?(world[axis]-previous[name][axis])/dt:null
        out[`${name} / Local ${label} (°)`]=q[axis]*scale
      }
      previous[name]=world
    }
    const spine=local.Spine1.clone().multiply(local.Spine2).multiply(local.Chest)
    out['Hips to chest / Bend (°)']=radToDeg(up.angleTo(up.clone().applyQuaternion(spine)))
    out['Hips to chest / Twist (°)']=radToDeg(Math.atan2(2*spine.y*spine.w,spine.w**2-spine.y**2))

    const centre=bodyCentre(p),contacts=[],soles={}
    let floorSum=0
    for(const axis of ['x','y','z'])out[`Estimated body centre / World ${axis.toUpperCase()} (m)`]=centre[axis]
    out['Support / Time without expected support (s)']=sample.stages.final.unsupported
    for(const {name,probes,clearance,speed,skim,supported,planted} of sample.contacts){
      const lowest=probes.reduce((a,b)=>a.clearance<=b.clearance?a:b)
      out[name+' / Probe height (m)']=lowest.position[1]
      out[name+' / Ground under probe (m)']=lowest.position[1]-clearance
      out[name+' / Clearance (m)']=clearance
      out[name+' / Ground speed (m/s)']=speed
      out[name+' / Skim distance (m)']=skim
      // Require continuous near-contact on one probe. A stationary heel or toe at
      // either end of a roll can explain rapid motion elsewhere on the sole.
      const prior=lastSole[name]
      lastSole[name]=motor.grounded?probes:null
      const near=p=>Math.abs(p.clearance)<.012
      let scrub=null
      if(motor.grounded&&prior&&probes.some((p,i)=>near(p)&&near(prior[i]))){
        scrub=Math.min(...probes.filter((p,i)=>near(p)||near(prior[i])).map(p=>p.speed))
        if(scrub>1.5)onIssue({kind:'rapid foot scrub',bone:name,value:scrub,limit:1.5,unit:'m/s'})
      }
      out[name+' / Sole scrub speed (m/s)']=scrub
      out['Support / '+name+' planted']=Number(planted)
      out['Support / '+name+' observed']=Number(supported)
      if(motor.grounded&&supported){
        const sole=new Vector3(),start=contacts.length
        for(const probe of probes){
          if(Math.abs(probe.clearance)>.04)continue
          const point=new Vector3().fromArray(probe.position)
          floorSum+=point.y-probe.clearance
          contacts.push(point.setY(0))
          sole.add(point)
        }
        if(contacts.length>start)soles[name]=sole.divideScalar(contacts.length-start)
      }
    }
    out['Support / Estimated centre margin (m)']=contacts.length?supportMargin(contacts,centre):null
    const {mass,centre:combined}=loadedCentre(centre,motor,crate,prop)
    if(previous.combined){
      const raw=combined.clone().sub(previous.combined).divideScalar(dt)
      velocity=velocity?velocity.lerp(raw,1-Math.exp(-dt/.05)):raw
    }
    previous.combined=combined
    const floor=contacts.length?floorSum/contacts.length:null
    // Human inverted pendulum reference on a horizontal plane at mean contact elevation.
    const projected=velocity&&floor!==null&&combined.y>floor?
      combined.clone().addScaledVector(velocity,Math.sqrt((combined.y-floor)/9.81)):null
    const margin=contacts.length?supportMargin(contacts,combined):null
    const predicted=projected?supportMargin(contacts,projected):null
    for(const axis of ['x','y','z']){
      const label=axis.toUpperCase()
      out[`Balance / Estimated centre ${label} (m)`]=combined[axis]
      out[`Balance / Filtered velocity ${label} (m/s)`]=velocity?.[axis]??null
      if(axis!=='y')out[`Balance / Extrapolated centre ${label} (m)`]=projected?.[axis]??null
    }
    out['Balance / Estimated carried mass (kg)']=mass
    out['Balance / Support height (m)']=floor
    out['Balance / Centre margin (m)']=margin
    out['Balance / Extrapolated margin (m)']=predicted
    out['Balance / Estimated left load (%)']=leftLoad(soles,combined)

    // A moving character can recover by stepping. Only flag persistent misses at rest.
    const quiet=projected&&velocity.length()<.2&&Math.hypot(motor.vx,motor.vz)<.1&&Math.abs(motor.yawRate)<.2&&
      !motor.handling&&!motor.exchange&&!motor.windup&&!motor.clamber&&motor.vault===null&&motor.runningJump<0
    const limit=.08
    unbalanced=quiet&&margin< -limit&&predicted< -limit?unbalanced+1:0
    if(unbalanced*dt>=.3)onIssue({kind:'estimated imbalance',bone:'Balance',value:-Math.max(margin,predicted),limit})
    overlaps(out,p,offset,motor.style==='heels')
    if(prop)propClearance(out,prop,p.Head)
    return out
  }
}
