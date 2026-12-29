import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {blend as blendPose,copyPose,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {createContactLock} from '@bungine/renderer/animation/contacts'
import {createLimbSolver,pelvisOffset,pivotContact,softenReach,transportPole} from '@bungine/renderer/animation/ik'
import {sampleFootSurface} from '../locomotion/course.ts'
import type {createRig} from '../locomotion/rig.ts'

type Rig=ReturnType<typeof createRig>
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)

// Keep the reach buffer below the extension reserve in the sampled gait.
const softZone=.0005
const up=new Vector3(0,1,0)
const pitchAxis=new Vector3(1,0,0)
const position=(pose:Pose,bone:number)=>new Vector3().fromArray(pose.translations,3*bone)

// In the shoe's sagittal plane, solve the hip-pivot-ankle triangle for
// the roll that preserves the sampled hip-to-ankle distance (knee bend).
function contactPitch(hip:Vector3,pivot:Vector3,arm:Vector3,reach:number){
  const x=hip.x-pivot.x,y=hip.y-pivot.y,z=hip.z-pivot.z
  const cosine=(x*x+y*y+z*z+arm.lengthSq()-reach*reach)/(2*Math.hypot(y,z)*arm.length())
  return Math.atan2(z,y)-Math.atan2(arm.z,arm.y)-Math.acos(Math.min(1,Math.max(-1,cosine)))
}

export function createGrounding({skeleton,heel,ball,toe,maxToeFlex,maxDorsiflexion}:Rig){
  const model=createPose(skeleton),ungrounded=createPose(skeleton),solve=createLimbSolver(skeleton)
  const toeTip=new Vector3(...toe),heelPoint=new Vector3(...heel)
  const pelvis=skeleton.index('pelvis')
  const feet=['left','right'].map(side=>{
    const hip=skeleton.index(side+'Hip'),knee=skeleton.index(side+'Knee')
    const ankle=skeleton.index(side+'Ankle'),tip=skeleton.index(side+'Toe')
    const hinge=position(skeleton.rest,tip)
    const length=position(skeleton.rest,knee).length()+position(skeleton.rest,ankle).length()
    const lock=createContactLock({confidence:[.5,.6],engageRate:60,releaseRate:10,
      reach:[.72,.87],turn:[.4,.7],compliance:{maxCorrection:.35,maxTwist:.32}})
    const forefoot=[ball,toe].map(offset=>new Vector3(...offset).sub(hinge))
    const release={offset:new Vector3(),turn:new Quaternion(),bend:new Quaternion(),weight:0}
    const support={hip:new Vector3().toArray(),target:new Vector3().toArray(),weight:0,reach:length-softZone}
    return {hip,knee,ankle,tip,hinge,length,lock,forefoot,release,support,chain:[hip,knee,ankle] as const,
      tilt:0,bank:0,step:0,stairPitch:0,stairs:false,pivots:[new Vector3(),new Vector3(),new Vector3()],probe:-1,
      options:{pole:new Vector3().toArray(),orientation:new Quaternion().toArray(),limits:true}}
  })
  const supports=feet.map(f=>f.support)
  type Foot=typeof feet[number]
  const root=new Vector3(),start=new Vector3(),mid=new Vector3(),end=new Vector3()
  const point=new Vector3(),origin=new Vector3(),target=new Vector3(),planted=new Vector3()
  const roll=new Vector3(),localHip=new Vector3(),arm=new Vector3(),v=new Vector3()
  const orientation=new Quaternion(),toeRotation=new Quaternion(),rotation=new Quaternion()
  const q=new Quaternion(),angles=new Euler()
  let drop=0,c=1,s=0
  function reset(){
    for(const foot of feet){
      foot.lock.reset()
      foot.release.weight=foot.tilt=foot.bank=foot.step=0
      foot.probe=-1
      foot.stairs=false
    }
    drop=0
  }

  // Sample under each articulated probe, including the free shoe. At the
  // probe's XZ the signed plane distance is dy * normal.y. Divide by
  // normal.y for the vertical ankle correction, never by the root normal.
  function gap(p:Vector3,offset:Vector3){
    const px=root.x+c*(p.x+offset.x)+s*(p.z+offset.z)
    const pz=root.z-s*(p.x+offset.x)+c*(p.z+offset.z)
    const surface=sampleFootSurface(px,pz,root.y)
    return p.y+offset.y-(surface.height-root.y)
  }
  function clearance(foot:Foot,p:Vector3){
    const {hinge,forefoot}=foot
    let low=gap(p,v.copy(heelPoint).applyQuaternion(orientation))
    for(const offset of forefoot){
      v.copy(offset).applyQuaternion(toeRotation).add(hinge).applyQuaternion(orientation)
      low=Math.min(low,gap(p,v))
    }
    return low
  }
  function solvedGap(pose:Pose,foot:Foot){
    end.fromArray(model.translations,3*foot.ankle)
    orientation.fromArray(model.rotations,4*foot.ankle)
    toeRotation.fromArray(pose.rotations,4*foot.tip)
    return clearance(foot,end)
  }

  function update(pose:Pose,x:number,y:number,z:number,yaw:number,seconds:number,weight:number,
    vx:number,vz:number,grade:number){
    if(!weight)reset()
    if(weight&&weight<1)copyPose(pose,ungrounded)
    forwardKinematics(pose,model)
    root.set(x,y,z)
    c=Math.cos(yaw);s=Math.sin(yaw)
    const distance=Math.hypot(vx,vz)
    const flight=pose.curves.every(v=>v<.5)
    if(weight)for(let i=0;i<feet.length;i++){
      const foot=feet[i]
      const {hip,knee,ankle,tip,hinge,lock,forefoot,release,support,options}=foot
      if(flight)lock.reset()
      start.fromArray(model.translations,3*hip)
      mid.fromArray(model.translations,3*knee)
      end.fromArray(model.translations,3*ankle)
      orientation.fromArray(model.rotations,4*ankle)
      const {x:angle,y:heading}=angles.setFromQuaternion(orientation,'YXZ')
      toeRotation.fromArray(pose.rotations,4*tip)
      const flex=-2*Math.atan(toeRotation.x/toeRotation.w)
      const pitch=Math.min(grade?Math.max(0,angle):angle,Math.max(0,flex))
      const margin=.0006+.0009*Math.min(1,Math.abs(pitch)/.13)
      // Preserve the swing height from the cooked gait. The lock owns
      // horizontal travel only, the surface solver owns vertical reach.
      const height=(p:Vector3)=>end.y+p.y-grade*(end.z+p.z)
      let lift=height(v.copy(heelPoint).applyQuaternion(orientation))
      for(const offset of forefoot){
        lift=Math.min(lift,height(v.copy(offset).applyQuaternion(toeRotation).add(hinge).applyQuaternion(orientation)))
      }
      const pivot=pitch<0?heelPoint:hinge
      roll.copy(pivot).applyAxisAngle(pitchAxis,pitch).sub(pivot).applyAxisAngle(up,heading)
      target.copy(end)
      const side=i===0?1:-1
      const marginX=.065*(1-MathUtils.smoothstep(Math.abs(end.z),.22,.48))
      target.x=side*Math.max(side*target.x,marginX)
      point.copy(target).add(roll).applyAxisAngle(up,yaw).add(root).setY(y)
      origin.copy(start).applyAxisAngle(up,yaw).add(root).setY(y)
      // A cut can replace a swing with a plant on the opposite side of the
      // hips. Let the shoe unload and travel through the new step rather
      // than dragging its old anchor through the other leg.
      if(lock.state.planted){
        const [px,,pz]=lock.state.anchor
        const lateral=side*((px-x)*c-(pz-z)*s)
        const stretch=Math.hypot(point.x-px,point.z-pz)
        const reach=Math.hypot(origin.x-px,origin.z-pz)
        // Let each foot find its new spot as the crouch settles. Release
        // turning feet before the lock runs out of twist compliance.
        const lowStance=pose.translations[3*pelvis+1]<skeleton.rest.translations[3*pelvis+1]-.16
        const strideLimit=distance<.055?(lowStance?.04:.12):.21
        if(lateral<.015||stretch>strideLimit||reach>.54||Math.abs(lock.state.headingDelta)>.30)foot.step=.12
      }
      foot.step=Math.max(0,foot.step-seconds)
      if(foot.step||!lock.state.planted&&lift>.06&&weight===1)pose.curves[i]=0
      const signal=pose.curves[i]>.5
      const {anchor,weight:lockWeight,swivelDelta,planted:active}=lock.update(point.toArray(),origin.toArray(),yaw+heading,
        signal,seconds,[0,0,ball[2]])
      const contact=active?lockWeight:0
      support.weight=contact
      if(contact){
        rotation.setFromAxisAngle(up,heading+swivelDelta)
        planted.fromArray(anchor).sub(root).applyAxisAngle(up,-yaw)
        const swivel=MathUtils.smoothstep(Math.abs(swivelDelta),.13,.29)
        const curl=Math.max(.13*swivel,pitch>0?MathUtils.clamp(flex-pitch,0,.08):0)
        planted.y=margin-heel[1]
        // Roll about the planted ball as the hip passes the footprint.
        // On uphill slopes and stairs, peel the trailing heel onto the
        // toes much sooner so the back leg pushes off instead of dragging flat.
        const footGround=sampleFootSurface(x+c*planted.x+s*planted.z,z-s*planted.x+c*planted.z,y)
        const uphill=distance?Math.max(0,-(footGround.normal[0]*vx+footGround.normal[2]*vz)/distance):0
        const stairUp=footGround.kind==='stairs'&&uphill>.2
        const early=uphill*(.42+Math.max(0,.3-maxDorsiflexion))
        localHip.copy(start).sub(planted).applyQuaternion(q.copy(rotation).invert())
        const shoeYaw=yaw+heading+swivelDelta
        const forward=vx*Math.sin(shoeYaw)+vz*Math.cos(shoeYaw)
        // Behind the hip is a landing, not a push-off, during a backpedal.
        const trail=forward<=.15||localHip.z<=0?0:stairUp
          ?MathUtils.smoothstep(localHip.z,.01,.16)
          :MathUtils.smoothstep(localHip.z,Math.max(.01,toe[2]-early),toe[2]+ball[2]-early)
        // A trailing uphill toe can peel off as the hip passes it. Let
        // leg reach lift the shoe instead of sinking into the front knee.
        support.weight*=1-trail*Math.min(1,uphill/.18)
        if(pitch>0||trail>0||swivel>0){
          const reach=start.distanceTo(end)
          arm.copy(hinge).negate()
          const push=trail*(stairUp?.52:uphill*1.35)
          const bend=Math.min(maxToeFlex,Math.max(.14*swivel,push,pitch+(contactPitch(localHip,hinge,arm,reach)-pitch)*trail))
          if(bend===maxToeFlex){
            support.weight=0
            arm.applyAxisAngle(pitchAxis,bend).sub(forefoot[1])
            const tipPitch=trail*Math.max(0,contactPitch(localHip,toeTip,arm,reach))
            planted.sub(v.copy(toeTip).applyAxisAngle(pitchAxis,tipPitch).sub(toeTip).applyQuaternion(rotation))
            rotation.multiply(q.setFromAxisAngle(pitchAxis,tipPitch))
          }
          const rolled=pivotContact(pose,ankle,tip,planted.toArray(),rotation.toArray(),[1,0,0],bend,{restWeight:1})
          if(curl>0)q.setFromAxisAngle(pitchAxis,-Math.min(maxToeFlex,bend+curl)).toArray(pose.rotations,4*tip)
          planted.fromArray(rolled.position)
          rotation.fromArray(rolled.rotation)
        }else{
          planted.sub(roll.applyAxisAngle(up,swivelDelta))
          rotation.multiply(q.setFromAxisAngle(pitchAxis,pitch))
          pose.rotations.set(skeleton.rest.rotations.subarray(4*tip,4*tip+4),4*tip)
        }
        q.fromArray(pose.rotations,4*tip)
        release.weight=contact
        release.offset.copy(planted).sub(target)
        release.turn.copy(orientation).invert().multiply(rotation)
        release.bend.copy(toeRotation).invert().multiply(q)
        toeRotation.slerp(q,contact).toArray(pose.rotations,4*tip)
        orientation.slerp(rotation,contact)
        target.lerp(planted,contact)
      }else if(release.weight){
        release.weight=Math.max(0,release.weight-10*seconds)
        const fade=MathUtils.smoothstep(release.weight,0,1)
        target.addScaledVector(release.offset,fade)
        orientation.multiply(q.identity().slerp(release.turn,fade))
        toeRotation.multiply(q.identity().slerp(release.bend,fade)).toArray(pose.rotations,4*tip)
        applyJointLimits(pose,{bones:[tip],soft:false})
        toeRotation.fromArray(pose.rotations,4*tip)
      }
      // Transform the slope into the shoe's heading frame. On visual stairs
      // the treads are horizontal, so keep shoes level on the treads instead
      // of tilting them parallel to the diagonal collision ramp.
      const surface=sampleFootSurface(x+c*target.x+s*target.z,z-s*target.x+c*target.z,y)
      const [nx,ny,nz]=surface.normal
      const a=yaw+angles.setFromQuaternion(orientation,'YXZ').y
      const k=1-Math.exp(-26*seconds)
      const stairFlat=surface.kind==='stairs'
      foot.tilt+=((stairFlat?0:Math.atan2(nx*Math.sin(a)+nz*Math.cos(a),ny))-foot.tilt)*k
      foot.bank+=((stairFlat?0:Math.asin(nz*Math.sin(a)-nx*Math.cos(a)))-foot.bank)*k
      if(Math.abs(foot.tilt)+Math.abs(foot.bank)>1e-5){
        angles.x+=foot.tilt
        if(contact&&angles.x<0&&foot.tilt<0){
          // Load the forefoot on the climb. Give the toe hinge the part
          // of the pitch that would otherwise bind a bent knee's ankle.
          const remaining=maxToeFlex+2*Math.atan2(toeRotation.x,toeRotation.w)
          const bend=Math.min(Math.max(0,-angles.x-.35*maxDorsiflexion),Math.max(0,remaining))
          angles.x+=bend
          toeRotation.multiply(q.setFromAxisAngle(pitchAxis,-bend)).toArray(pose.rotations,4*tip)
          release.turn.multiply(q.setFromAxisAngle(pitchAxis,bend))
          release.bend.multiply(q.setFromAxisAngle(pitchAxis,-bend))
        }
        angles.x=Math.max(-maxDorsiflexion,angles.x)
        angles.z=clamp(angles.z+foot.bank,.42)
        orientation.setFromEuler(angles)
      }
      // Both the last tread and the yard are level. The one-frame hitch
      // comes from the change in ankle roll as the contact is released.
      let easing=false
      if(foot.stairs&&!contact){
        const delta=angles.x-foot.stairPitch
        if(Math.abs(delta)>8*seconds){
          angles.x=foot.stairPitch+clamp(delta,8*seconds)
          orientation.setFromEuler(angles)
          easing=true
        }
      }
      foot.stairs=stairFlat||easing
      foot.stairPitch=angles.x
      if(!contact)target.x=side*Math.max(side*target.x,marginX)
      const surfaceGap=clearance(foot,target)
      const floor=target.y+margin-surfaceGap
      const swing=Math.max(0,lift-margin,target.y-end.y+lift-margin)
      const unload=foot.step/.12
      target.y=floor+(1-contact)*Math.max(swing,.15*unload*(1-unload))
      // A free shoe must not chase the bottom of a drop.
      if(surface.height<y-.45)target.y=Math.max(target.y,end.y)
      else if(surface.height<y&&vx*nx+vz*nz>0){
        // Start lowering during the approach to a downhill plant, while
        // the supporting knee can still absorb the change in height.
        support.weight=Math.max(support.weight,MathUtils.smoothstep(y-surface.height,0,.06)*
          (1-MathUtils.smoothstep(lift,.015,.15)))
      }
      start.toArray(support.hip)
      target.toArray(support.target)
      const pole=transportPole(support.hip,mid.toArray(),end.toArray(),support.target,[start.x,start.y,start.z+1])
      options.pole[0]=side*Math.max(side*pole[0],.095);options.pole[1]=pole[1];options.pole[2]=pole[2]
      orientation.toArray(options.orientation)
    }
    if(weight){
      const lower=pelvisOffset(supports,drop,seconds,{maxDrop:.115,response:48})
      drop=Math.min(lower,drop*Math.exp(-12*seconds))
      pose.translations[3*pelvis+1]+=drop
      for(const {support,length,chain,options} of feet){
        support.hip[1]+=drop
        solve(pose,chain,softenReach(support.hip,support.target,length,softZone),options)
      }
      if(weight<1)blendPose(ungrounded,pose,weight,pose)
    }
    applyJointLimits(pose,{soft:false})
    // Limit projection can change the support point. Correct the affected
    // leg first so the other foot stays down, including on a descent.
    forwardKinematics(pose,model)
    let low=0
    for(const foot of feet){
      let d=solvedGap(pose,foot)
      // Ankle limits can move a planted probe as pitch changes between
      // the authored ramp and the course. Refine full-weight locks only.
      // Yield to the reach limit as soon as a shoe starts releasing.
      const {lock,forefoot,hinge,release}=foot
      if(lock.state.planted&&lock.state.weight>.99){
        // Keep the loaded point in world space through a pivot, including
        // when the ankle swivels around the ball and rolls onto the toe.
        const probe=(index:number)=>index===0?v.copy(heelPoint):
          v.copy(forefoot[index-1]).applyQuaternion(toeRotation).add(hinge)
        const heelGap=gap(end,probe(0).applyQuaternion(orientation))
        const ballGap=gap(end,probe(1).applyQuaternion(orientation))
        const toeGap=gap(end,probe(2).applyQuaternion(orientation))
        let index=heelGap<=d+.002?0:toeGap<=ballGap+.001?2:1
        if(foot.probe!==-1){
          // Retain the old pivot while it is still loaded. Dropping the
          // heel onto the floor should never displace a planted forefoot.
          if(foot.probe===2&&toeGap<=d+.004)index=2
          else if(foot.probe===1&&ballGap<=d+.004)index=1
          else if(foot.probe===0&&heelGap<=d+.004)index=0
        }
        // If ankle twist saturates while the sole is loaded, share the
        // remaining rotation with the hip instead of skidding the toe.
        const desired=angles.setFromQuaternion(q.fromArray(foot.options.orientation),'YXZ').y
        // A stationary pivot can load the ball and toe with the heel up.
        const loaded=heelGap<=d+.005||distance<.15&&ballGap<=d+.005
        for(let pass=0;pass<6;pass++){
          const yawError=desired-angles.setFromQuaternion(orientation,'YXZ').y
          const twist=loaded&&toeGap<=d+.005?clamp(Math.atan2(Math.sin(yawError),Math.cos(yawError)),.10):0
          if(Math.abs(twist)>.002){
            start.fromArray(model.translations,3*foot.hip)
            localHip.copy(start).sub(end).normalize()
            mid.fromArray(foot.options.pole).sub(start).applyAxisAngle(localHip,twist).add(start).toArray(foot.options.pole)
          }
          probe(index).applyQuaternion(orientation).add(end).applyAxisAngle(up,yaw).add(root).setY(0)
          if(!pass&&foot.probe===-1)foot.pivots[index].copy(v)
          v.sub(foot.pivots[index]).applyAxisAngle(up,-yaw)
          if(v.lengthSq()<1e-8&&d>=0&&Math.abs(twist)<=.002)break
          end.sub(v)
          release.offset.sub(v)
          end.y+=.0008-clearance(foot,end)
          solve(pose,foot.chain,end.toArray(),foot.options)
          forwardKinematics(pose,model)
          d=solvedGap(pose,foot)
        }
        // Carry the previous *solved* location into a heel-to-ball or
        // ball-to-toe handoff. A freshly sampled ankle may be centimetres away.
        for(let j=0;j<3;j++)if(j!==index){
          foot.pivots[j].copy(probe(j)).applyQuaternion(orientation).add(end).applyAxisAngle(up,yaw).add(root).setY(0)
        }
        foot.probe=index
      }else foot.probe=-1
      if(d<-.001&&(!grade||!lock.state.planted)){
        end.y+=Math.max(0,.0006-d)
        if(weight<1)orientation.toArray(foot.options.orientation)
        solve(pose,foot.chain,end.toArray(),foot.options)
        forwardKinematics(pose,model)
        d=solvedGap(pose,foot)
      }
      low=Math.min(low,d)
    }
    if(low<0)pose.translations[3*pelvis+1]+=.00035-low
  }
  return {reset,update}
}
