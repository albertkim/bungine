import {Line3,MathUtils,Quaternion,Vector3} from 'three'
import {rig,sides} from '../rig.ts'
import {dt} from '../motor.ts'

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

// Inset centre lines and approximate radii from the runner's lofts, in metres.
// Only check selected pairs that do not share a joint.
function overlaps(out,p,offset){
  function capsule(a,b,r,inset=.15){
    return {line:new Line3(a.clone().lerp(b,inset),b.clone().lerp(a,inset)),r}
  }
  const parts={Torso:capsule(p.Spine1,p.Neck1,.115,.22)}
  function check(a,b){
    const first=parts[a],second=parts[b]
    const distance=Math.sqrt(first.line.distanceSqToLine3(second.line))
    out[`Estimated overlap / ${a} vs ${b} (m)`]=Math.max(0,first.r+second.r-distance)
  }
  for(const s of sides){
    parts[s+'Thigh']=capsule(p[s+'Leg'],p[s+'Shin'],.078,.19)
    parts[s+'Shin']=capsule(p[s+'Shin'],p[s+'Foot'],.052,.12)
    parts[s+'Knee']=capsule(p[s+'Shin'],p[s+'Shin'],.058)
    parts[s+'Boot']=capsule(offset(s+'Foot',-.034,-.069),offset(s+'ToeBase',0,.069),.045)
    parts[s+'Arm']=capsule(p[s+'Arm'],p[s+'ForeArm'],.055)
    parts[s+'ForeArm']=capsule(p[s+'ForeArm'],p[s+'Hand'],.044)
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

export function createMetrics(){
  const previous={},local={}
  return (pose,motor,sample)=>{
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

    const centre=bodyCentre(p),contacts=[]
    for(const axis of ['x','y','z'])out[`Estimated body centre / World ${axis.toUpperCase()} (m)`]=centre[axis]
    out['Support / Time without expected support (s)']=sample.stages.final.unsupported
    for(const {name,probes,clearance,speed,skim,supported,planted} of sample.contacts){
      const lowest=probes.reduce((a,b)=>a.clearance<=b.clearance?a:b)
      out[name+' / Probe height (m)']=lowest.position[1]
      out[name+' / Ground under probe (m)']=lowest.position[1]-clearance
      out[name+' / Clearance (m)']=clearance
      out[name+' / Ground speed (m/s)']=speed
      out[name+' / Skim distance (m)']=skim
      out['Support / '+name+' planted']=Number(planted)
      out['Support / '+name+' observed']=Number(supported)
      if(motor.grounded&&supported)for(const probe of probes){
        if(Math.abs(probe.clearance)<=.04)contacts.push(new Vector3().fromArray(probe.position).setY(0))
      }
    }
    out['Support / Estimated centre margin (m)']=contacts.length?supportMargin(contacts,centre):null
    overlaps(out,p,offset)
    return out
  }
}
