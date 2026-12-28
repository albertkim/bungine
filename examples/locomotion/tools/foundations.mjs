import {createAnimator,createPose,forwardKinematics} from '@bungine/renderer/animation'
import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {rig,sides} from '../rig.ts'
import {placeFoot} from '../posture.ts'
import {supportContact,transportPole} from '@bungine/renderer/animation/ik'
import {createFeet,footwear,shoeProbes} from '../feet.ts'

const {sin,cos,acos,atan2,PI,hypot,sqrt,exp}=Math,rad=PI/180
const ease=MathUtils.smoothstep
const rotation=(x,y=0,z=0)=>new Quaternion().setFromEuler(new Euler(x*rad,y*rad,z*rad,'YXZ'))

// Root shift in cm, rotations in degrees. Ankle positions are relative to
// the travel line. Solve root height from the available reach of both legs.
function standingPose({shift,pelvis,chest,gaze,arms,feet,soft},shoe){
  const pose=createPose(rig)
  const set=(bone,q)=>q.toArray(pose.rotations,4*rig.index(bone))
  pose.translations.set([shift/100,0,0])
  const base=rotation(...pelvis),upper=rotation(...chest)
  set('Hips',base)
  function distribute(chain,from,to){
    const delta=from.clone().invert().multiply(to)
    for(const [bone,weight] of chain)set(bone,new Quaternion().slerp(delta,weight))
  }
  distribute([['Spine1',.24],['Spine2',.33],['Chest',.43]],base,upper)
  distribute([['Neck1',.37],['Neck2',.31],['Head',.32]],upper,rotation(...gaze))
  for(const [i,side] of sides.entries()){
    const s=i?-1:1
    const [swing,elbow,spread,forward,drop]=arms[i]
    const shoulder=rotation(0,-s*forward,-s*drop)
    set(side+'Shoulder',shoulder)
    // Keep the elbow hinge pointing forward as the arm falls beside the ribs.
    set(side+'Arm',shoulder.clone().invert().multiply(rotation(-swing,0,-s*(90-spread))))
    set(side+'ForeArm',rotation(0,-s*elbow))
    set(side+'Hand',rotation(-s*10,s*(shoe.pitch?11:4),s*2))
  }
  const model=forwardKinematics(pose)
  const point=j=>new Vector3().fromArray(model.translations,3*j)
  let height=Infinity
  const targets=feet.map(([x,z,yaw],i)=>{
    const foot=rig.index(sides[i]+'Foot')
    const q=rotation(shoe.pitch,yaw)
    const toe=rotation(-shoe.pitch)
    set(sides[i]+'ToeBase',toe)
    // Measure the sole at the requested orientation with the ankle at the origin.
    model.translations.fill(0,foot*3,foot*3+3)
    q.toArray(model.rotations,foot*4)
    new Vector3().fromArray(pose.translations,3*(foot+1)).applyQuaternion(q).toArray(model.translations,3*(foot+1))
    q.clone().multiply(toe).toArray(model.rotations,4*(foot+1))
    const probes=shoeProbes(sides[i],shoe.shape)
    const low=supportContact(model,probes).distance
    const target=new Vector3(x/100,-low,z/100)
    const hip=point(foot-2)
    const length=hip.distanceTo(point(foot-1))+new Vector3().fromArray(pose.translations,3*foot).length()
    const span=(target.x-hip.x)**2+(target.z-hip.z)**2
    const reach=target.y-hip.y+Math.sqrt(length**2-span)
    height=Math.min(height,reach)
    return {q,target,yaw}
  })
  pose.translations[1]=height-soft/1000
  for(const [i,{q,target,yaw}] of targets.entries()){
    const s=i?-1:1
    placeFoot(pose,s,target.toArray(),q,1,[s*.115+Math.sin(yaw*rad),.48,1])
  }
  return pose
}

const standing={
  athletic:{shift:5,pelvis:[5,-5,3],chest:[5,4,-3],gaze:[0,0,0],soft:3,
    arms:[[-13,22,11,-1,2],[1,26,11,4,6]],feet:[[11,-3,9],[-11,7,-12]]},
  heels:{shift:5,pelvis:[7,-7,4],chest:[-3,6,-4],gaze:[-3,0,0],soft:4,
    arms:[[-8,13,11,1,2],[2,13,12,4,5]],feet:[[6,-6,9],[-5,8,-10]]},
}

// A rising curve marks heel strike. Release the ankle lock as weight rolls
// onto the toes, before the trailing shoe leaves the ground.
function plant(t,roll,release){
  return .75*ease(t,.95,1)+(.75+.25*ease(t,0,.05))*(1-ease(t,roll,release))
}

const ease01=t=>ease(t,0,1)
// Fixed heel, flat stance, then a flexible sole rolling over the ball and toes.
// Add forward translation only after toe release.
function trainer(t,s,stride){
  const up=56*ease01((t-.392)/.263)
  const down=56*ease01((t-.655)/.19)
  const heel=-18*(1-ease01(t/.089)+ease01((t-.81)/.16))
  const angle=up-down+heel
  const toe=36*ease01((t-.537)/.131)*(1-ease01((t-.668)/.17))
  const p=(up-down)*rad,q=toe*rad,h=heel*rad
  const rollZ=.133*(1-cos(p))+.051*sin(p)+.03*sin(q)+.038*(1-cos(q))-.048*(1-cos(h))+.081*sin(h)
  const rollY=.03*cos(q)+.032*sin(q)+.023*sin(q)**2+.051*cos(p)+.133*sin(p)+.081*(cos(h)-1)-.048*sin(h)
  const u=Math.max(0,(t-.606)/.394)
  const lift=.014*sin(PI*u)**2+.023*sin(PI*u)+.115*sin(PI*u)*u**6*(1-u**7)+.012*sin(2*PI*u)*sin(PI*u)
  const yaw=s*(4.4+2*sin(PI*u)**2)
  const pass=ease01(u+.24*u*(1-u)**2)-.05*sin(PI*u)**2*u**2*(1-u**4)
  const pos=new Vector3(.076*s+.031*s*sin(PI*u)**2+rollZ*sin(yaw*rad),rollY+lift,
    .376+stride*(pass-t)+rollZ*cos(yaw*rad))
  return {pos,rot:rotation(angle,yaw),toe:rotation(toe-angle),plant:plant(t,.392,.56)}
}

// Hip to knee and knee to ankle lengths on the runner rig, in metres.
const thighLength=hypot(.433,.008),shinLength=hypot(.422,.035)
function athletic(phase,stride){
  // The take begins with the right heel. All search clips lead with the left.
  const t=(phase+.5)%1,w=t*2*PI
  const pose=createPose(rig)
  function set(j,q){q.toArray(pose.rotations,j*4)}
  const root=new Vector3(-.034*sin(w-.26),.987-.022*cos(2*w-1.05),.006+.012*cos(2*w+.09))
  const pelvis=rotation(5.6+.8*sin(2*w-.6),7.3*cos(w+.20),-3.2*sin(w+.05))
  set(0,pelvis)
  const legs=[-1,1].map(s=>{
    const j=s===1?22:26,phase=(t+(s===1?.5:0))%1
    const foot=trainer(phase,s,stride)
    const base=new Vector3().fromArray(pose.translations,3*j).applyQuaternion(pelvis)
    const x=foot.pos.x-base.x-root.x,z=foot.pos.z-base.z-root.z
    const ceiling=foot.pos.y-base.y+Math.sqrt((thighLength+shinLength-.002)**2-x*x-z*z)
    // Soften the top of the vault while retaining a small bend in the knee.
    root.y-=.006*Math.log1p(Math.exp((root.y-ceiling)/.006))
    return {s,j,base,foot}
  })
  root.toArray(pose.translations)
  for(const {s,j,base,foot} of legs){
    const delta=foot.pos.sub(root).sub(base)
    const len=delta.length()
    const knee=acos((len*len-thighLength*thighLength-shinLength*shinLength)/(2*thighLength*shinLength))
    const bend=atan2(shinLength*sin(knee),thighLength+shinLength*cos(knee))
    const down=delta.normalize(),axis=new Vector3(0,-1,0)
    const plane=new Quaternion().setFromUnitVectors(axis,down).multiply(rotation(0,s*4))
    const thigh=plane.multiply(rotation((-bend-atan2(.008,.433))/rad))
    const shin=rotation((knee+atan2(.008,.433)-atan2(.035,.422))/rad)
    set(j,pelvis.clone().invert().multiply(thigh))
    set(j+1,shin)
    set(j+2,thigh.multiply(shin).invert().multiply(foot.rot))
    set(j+3,foot.toe)
    pose.curves[s===1?0:1]=foot.plant
  }
  const chest=rotation(6+.65*sin(2*w-.85),-8.8*cos(w-.19),1.9*sin(w+.18))
  const head=rotation(-1+.55*sin(2*w-1.3),-1.3*cos(w-.54),.65*sin(w-.31))
  let prev=pelvis
  for(const [j,f] of [[1,.28],[2,.63],[3,1],[4,.52],[5,.79],[6,1]]){
    const next=j<=3?pelvis.clone().slerp(chest,f):chest.clone().slerp(head,f)
    set(j,prev.clone().invert().multiply(next))
    prev=next
  }
  for(const s of [-1,1]){
    const j=s===1?10:16
    const swing=s*cos(w+.23),lag=s*cos(w-1.06)
    const scap=rotation(0,-2.8*cos(w-.07),s*(-2+1.25*sin(2*w-.76))-1.3*sin(w-.48))
    set(j,scap)
    const arm=rotation(16-24*swing+1.3*sin(2*w-.28),-s*(6+2*swing),-s*(76+swing-3.2*sin(w-.1)**2))
    set(j+1,chest.clone().multiply(scap).invert().multiply(arm))
    set(j+2,rotation(s*6,-s*(33+10*lag+5.4*sin(2*w-1.0)), -s*(8-4*Math.max(0,s*sin(w-.1))**3)))
    set(j+3,rotation(-s*15,-s*(-2+4*s*cos(w-1.5)),-s*(1+2*lag)))
  }
  return pose
}

// The runway take applies roll before pitch to keep the chest above the stance leg.
const runwayRotation=(x=0,y=0,z=0)=>new Quaternion().setFromEuler(new Euler(x*rad,y*rad,z*rad,'YZX'))
const bell=(t,c,w)=>exp(-(((t-c)/w)**2))

function pump(t,s,stride){
  const u=MathUtils.clamp((t-.57)/.43,0,1)
  const pass=ease01(u)+.010*sin(2*PI*u)*sin(PI*u)+.058*sin(PI*u)**2
  const trail=40*ease01((t-.394)/.293)
  const strike=-7*(1-ease01(t/.063))
  const pitch=trail+strike-47*ease01((u-.14)/.70)
  const a=pitch*rad
  const pivot=MathUtils.lerp(.164,-.04,pass)
  const depth=.1244
  const roll=pivot*(1-cos(a))+depth*sin(a)
  const lift=Math.max(.1244*cos(a)-.04*sin(a),.123*cos(a)+.10*sin(a),.118*cos(a)+.175*sin(a))
  const ankle=new Vector3(s*(-.010+.144*sin(PI*u)**2),lift+.045*sin(PI*u)**2*(1.30-.68*u)+.010*bell(u,.84,.14)*sin(PI*u)**2,.365+stride*(pass-t)+roll)
  return {ankle,pitch}
}

function runway(t,stride){
  const a=2*PI*t
  const pose=createPose(rig),rot=[]
  const set=(i,q)=>{rot[i]=q;q.toArray(pose.rotations,4*i)}
  const world=(i,parent,q)=>{set(i,rot[parent].clone().invert().multiply(q));rot[i]=q}
  const sway=sin(a-.09)
  const rock=sin(a+.37)
  const hip=runwayRotation(5+1.6*cos(2*a-.5),-13*cos(a+.24),8.9*rock+1.25*sin(3*a-.5))
  set(0,hip)
  const root=new Vector3(.043*sway-.001*sin(3*a-.05),0,.009*sin(2*a+.68))
  const legs=[1,-1].map((s,i)=>{
    const p=(t+i*.5)%1,offset=new Vector3(.1*s,-.084,.026).applyQuaternion(hip)
    const {ankle,pitch}=pump(p,s,stride)
    return {p,s,offset,ankle,pitch}
  })
  // Follow the loaded leg's vault. Blend the limit on rise through double support.
  const ceilings=legs.map(({p,offset,ankle})=>{
    const d=ankle.clone().sub(root).sub(offset)
    return d.y+sqrt(.854**2-d.x**2-d.z**2)-.010*bell(p,.060,.058)*ease01(p/.052)
  })
  const [l,r]=ceilings
  const vault=(l+r-Math.hypot(l-r,.016))/2
  const dip=.990+.079*(1-cos(2*a-.25))
  root.y=(vault+dip-Math.hypot(vault-dip,.010))/2
  root.toArray(pose.translations)
  for(const [i,{p,s,offset,ankle,pitch}] of legs.entries()){
    const j=22+i*4
    const down=ankle.clone().sub(offset).sub(root),h=down.length()
    down.normalize()
    const plane=new Vector3((.12+.092*bell(p,.75,.11))*s,0,1),axis=plane.cross(down).normalize()
    const bend=acos((h*h-thighLength**2-shinLength**2)/(2*thighLength*shinLength))
    const lead=acos((h*h+thighLength**2-shinLength**2)/(2*h*thighLength))
    const orientation=new Quaternion().setFromUnitVectors(new Vector3(0,-1,0),down)
    const localAxis=axis.applyQuaternion(orientation.clone().invert())
    orientation.multiply(runwayRotation(0,Math.atan2(-localAxis.z,localAxis.x)/rad))
    world(j,0,orientation.multiply(runwayRotation(-lead/rad-1.0585)))
    world(j+1,j,rot[j].clone().multiply(runwayRotation(bend/rad-3.683)))
    world(j+2,j+1,runwayRotation(25+pitch,3*s))
    set(j+3,runwayRotation(-25))
    pose.curves[i]=plant(p,.394,.55)
  }
  const twist=9.4*cos(a-.16),tilt=-3.1*sin(a-.48)
  const chest=runwayRotation(-4+1.4*sin(2*a-.9),twist,tilt)
  for(const [j,f] of [[1,.35],[2,.73],[3,1]])world(j,j-1,hip.clone().slerp(chest,f).multiply(runwayRotation(0,0,(1-f)*19*sin(a-.53))))
  const head=runwayRotation(-3.6+.8*sin(2*a-1.41),1.5*cos(a-.9),-.98*sin(a-.98))
  world(4,3,chest.clone().slerp(head,.37).multiply(runwayRotation(6)))
  world(5,4,chest.clone().slerp(head,.76).multiply(runwayRotation(3)))
  world(6,5,head)
  for(const s of [1,-1]){
    const j=s===1?10:16
    const swing=s*cos(a-.21)
    set(j,runwayRotation(0,2*s+2*cos(a-.46),-2*s-1.5*sin(a-.24)))
    rot[j]=chest.clone().multiply(rot[j])
    const outer=12+1.2*sin(2*a-.32)+s*3.2*sin(a-.5)
    world(j+1,j,runwayRotation(6+18*swing).multiply(runwayRotation(0,0,s*(outer-90))).multiply(runwayRotation(12*s)))
    set(j+2,runwayRotation(0,-s*(13-4*s*cos(a-.63)),s*(-8+2*sin(2*a-1)+6.5*exp(4*(s*sin(a-.39)-1))+12*exp(3*(-s*sin(a-.22)-1)))))
    set(j+3,runwayRotation(-s*9,-s*(1+5*s*cos(a-.98)),s*(2+4*sin(2*a-1.7))))
  }
  return pose
}

function breathing(style,t,shoe){
  const rest=standing[style]
  const a=2*PI*t,breath=sin(a),lift=shoe.pitch?.8:1.1
  const pose=standingPose({...rest,
    shift:rest.shift+.56*sin(a-.75),
    soft:rest.soft+1.7*(1-breath),
    pelvis:[rest.pelvis[0]+.4*cos(a),rest.pelvis[1]+.6*sin(a+.5),rest.pelvis[2]+.4*sin(a-.75)],
    chest:[rest.chest[0]-lift*breath,rest.chest[1]-.7*cos(a),rest.chest[2]-.38*sin(a-.95)],
    gaze:[rest.gaze[0]-.7*lift*sin(a-.45),rest.gaze[1]+1.25*cos(a-.53),rest.gaze[2]+.36*sin(a)],
    arms:rest.arms.map(([swing,bend,spread,forward,drop],i)=>[
      swing+.85*lift*sin(a-.23),bend+.87*sin(a-.58+i*.5),spread+.38*breath,forward-.58*breath,drop-lift*sin(a-.18)])
  },shoe)
  pose.curves.fill(1)
  return pose
}

function tracksFor(times,poses){
  function track(name,path,key,start,width){
    const values=new Float32Array(times.length*width)
    poses.forEach((p,i)=>values.set(p[key].subarray(start,start+width),i*width))
    return {name,path,times,values}
  }
  return [track('Hips','translation','translations',0,3),
    ...rig.names.slice(0,30).map((bone,i)=>track(bone,'rotation','rotations',4*i,4)),
    ...rig.curves.map((curve,i)=>track(curve,'curve','curves',i,1))]
}

export function performanceLoops(style,speed){
  const shoe=style==='heels'?footwear.heels:footwear.trainers
  function loop(name,frames,rate,z,sample){
    const duration=frames/rate
    const times=Float64Array.from({length:frames+1},(_,i)=>i/rate)
    const poses=Array.from(times,(_,i)=>sample(i%frames/frames,duration*z))
    const tracks=tracksFor(times,poses)
    return {clip:{name,duration,tracks},metadata:{role:z?'gait':'idle',x:0,z,style}}
  }
  return [
    loop('Ready',shoe.pitch?119:111,30,0,t=>breathing(style,t,shoe)),
    loop('Walk',shoe.pitch?60:64,60,speed,shoe.pitch?runway:athletic)
  ]
}

// Keep the take's timing and contacts. Use the leg separation for rotation
// and the passing foot's height for weight transfer, including off-axis steps.
export function heelsTakes(entries){
  const {dress}=createFeet(footwear.heels)
  const animator=createAnimator(rig)
  return entries.map(({clip,metadata})=>{
    const {sample}=animator.bind(clip)
    const times=clip.tracks[0].times
    const loop=metadata.role==='gait'
    const poses=Array.from(times,t=>{
      const pose=sample(t,undefined,{loop})
      const source=forwardKinematics(pose)
      const point=j=>new Vector3().fromArray(source.translations,3*j)
      const ankles=[point(24),point(28)]
      const lead=Math.tanh((ankles[0].z-ankles[1].z)*2)
      const load=Math.tanh((ankles[1].y-ankles[0].y)*6)
      const strength=loop?1:.58
      const shift=strength*load
      const twist=strength*lead
      function turn(j,x,y,z){
        new Quaternion().fromArray(pose.rotations,4*j).premultiply(rotation(x,y,z)).toArray(pose.rotations,4*j)
      }
      // Let the pelvis lead into the step, with a lifted sternum and a
      // smaller delayed reaction in the shoulders and hands.
      pose.translations[0]+=.018*shift
      turn(0,0,-4*twist,5*shift)
      turn(1,-2*strength,2*twist,-shift)
      turn(2,-3*strength,3*twist,-3*shift)
      turn(3,-3*strength,3*twist,-3.5*shift)
      turn(4,3*strength,-2*twist,shift)
      turn(5,2*strength,-1.5*twist,shift)
      const lag=forwardKinematics(sample(t-.075,undefined,{loop}))
      const delay=Math.tanh((lag.translations[3*24+2]-lag.translations[3*28+2])*2)
      const hips=forwardKinematics(pose)
      for(const [i,target] of ankles.entries()){
        const s=i?-1:1,j=22+i*4,arm=10+i*6
        turn(arm,0,1.8*twist,-2*s)
        turn(arm+1,-3*twist,0,s*(5+2*shift)*strength)
        turn(arm+2,0,s*9*strength,0)
        turn(arm+3,-6*s,6*delay,4*s*strength)
        // Preserve the captured knee plane and ankle orientation. Sweep
        // the free foot outward only as it passes the supporting leg.
        target.x+=s*.032*strength*ease(target.y,.12,.31)*(1-lead**2)*(1-pose.curves[i])
        const origin=new Vector3().fromArray(hips.translations,j*3)
        const relative=target.clone().sub(origin).add(point(j))
        const pole=transportPole(point(j).toArray(),point(j+1).toArray(),point(j+2).toArray(),
          relative.toArray(),[s*.15,.48,1])
        const hint=new Vector3().fromArray(pole).add(origin).sub(point(j))
        placeFoot(pose,s,target.toArray(),new Quaternion().fromArray(source.rotations,4*(j+2)),1,hint.toArray())
      }
      return dress(pose)
    })
    return {metadata,clip:{...clip,tracks:tracksFor(times,poses)}}
  })
}
