import {Euler,MathUtils,Quaternion,Vector3} from 'three'
import {blend as blendPose,copyPose,createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import {createContactLock} from '@bungine/renderer/animation/contacts'
import {createLimbSolver,pelvisOffset,pivotContact,softenReach,transportPole} from '@bungine/renderer/animation/ik'
import type {WorldQuery} from './motor.ts'
import type {createRig} from './rig.ts'

type Rig=ReturnType<typeof createRig>
const clamp=(a:number,max:number)=>MathUtils.clamp(a,-max,max)

const softZone=.003,extensionMargin=.001
const up=new Vector3(0,1,0)
const pitchAxis=new Vector3(1,0,0)
const position=(pose:Pose,bone:number)=>new Vector3().fromArray(pose.translations,3*bone)

// In the shoe's sagittal plane, solve the hip-pivot-ankle triangle for
// the roll needed to keep the knee bent at the requested reach.
function contactPitch(hip:Vector3,pivot:Vector3,arm:Vector3,reach:number){
  const x=hip.x-pivot.x,y=hip.y-pivot.y,z=hip.z-pivot.z
  const cosine=(x*x+y*y+z*z+arm.lengthSq()-reach*reach)/(2*Math.hypot(y,z)*arm.length())
  return Math.atan2(z,y)-Math.atan2(arm.z,arm.y)-Math.acos(Math.min(1,Math.max(-1,cosine)))
}

export function createGrounding({skeleton,heel,ball,toe,maxToeFlex,maxDorsiflexion}:Rig,world:Pick<WorldQuery,'sampleFoot'>){
  const model=createPose(skeleton),ungrounded=createPose(skeleton),solve=createLimbSolver(skeleton)
  const toeTip=new Vector3(...toe),heelPoint=new Vector3(...heel)
  const pelvis=skeleton.index('pelvis')
  const feet=['left','right'].map(side=>{
    const hip=skeleton.index(side+'Hip'),knee=skeleton.index(side+'Knee')
    const ankle=skeleton.index(side+'Ankle'),tip=skeleton.index(side+'Toe')
    const hinge=position(skeleton.rest,tip)
    const length=position(skeleton.rest,knee).length()+position(skeleton.rest,ankle).length()
    const lock=createContactLock({confidence:[.5,.6],engageRate:60,releaseRate:10,
      reach:[.72,.87],turn:[.5,.7],compliance:{maxCorrection:.35,maxTwist:.39}})
    const forefoot=[ball,toe].map(offset=>new Vector3(...offset).sub(hinge))
    const release={offset:new Vector3(),turn:new Quaternion(),bend:new Quaternion(),weight:0}
    const support={hip:new Vector3().toArray(),target:new Vector3().toArray(),weight:0,reach:length-softZone}
    return {hip,knee,ankle,tip,hinge,length,lock,forefoot,release,support,chain:[hip,knee,ankle] as const,
      tilt:0,bank:0,unloaded:0,awaitSwing:false,peel:0,lastPitch:0,lastFlex:0,
      ankleY:0,floor:0,kneeAngle:0,maxReach:length,pivots:[new Vector3(),new Vector3(),new Vector3()],probe:-1,
      prevEndZ:NaN,arch:0,
      options:{pole:new Vector3().toArray(),orientation:new Quaternion().toArray(),limits:true}}
  })
  const supports=feet.map(f=>f.support)
  type Foot=typeof feet[number]
  const root=new Vector3(),start=new Vector3(),mid=new Vector3(),end=new Vector3()
  const point=new Vector3(),origin=new Vector3(),target=new Vector3(),planted=new Vector3()
  const roll=new Vector3(),localHip=new Vector3(),arm=new Vector3(),v=new Vector3()
  const orientation=new Quaternion(),toeRotation=new Quaternion(),rotation=new Quaternion()
  const q=new Quaternion(),angles=new Euler()
  let drop=0,grade=0,authoredGrade=0,c=1,s=0
  function reset(){
    for(const foot of feet){
      foot.lock.reset()
      foot.awaitSwing=false
      foot.release.weight=foot.tilt=foot.bank=foot.unloaded=foot.peel=0
      foot.probe=-1
      foot.lastPitch=foot.lastFlex=foot.arch=0
      foot.prevEndZ=NaN
    }
    drop=grade=authoredGrade=0
  }

  // Sample under each articulated probe, including the free shoe. On stairs (where shoes stay
  // horizontally level on treads), evaluate the stair plane at the shoe's anchor XZ instead of
  // letting the diagonal ramp at the 22cm toe tip demand +14cm of fake extra knee bend.
  function gap(p:Vector3,offset:Vector3,stairH?:number){
    if(stairH!==undefined)return p.y+offset.y-(stairH-root.y)
    const px=root.x+c*(p.x+offset.x)+s*(p.z+offset.z)
    const pz=root.z-s*(p.x+offset.x)+c*(p.z+offset.z)
    const surface=world.sampleFoot(px,pz,root.y)
    return p.y+offset.y-(surface.height-root.y)
  }
  function clearance(foot:Foot,p:Vector3){
    const {hinge,forefoot}=foot
    const surf=world.sampleFoot(root.x+c*p.x+s*p.z,root.z-s*p.x+c*p.z,root.y)
    const stairH=surf.kind==='stairs'?surf.height:undefined
    let low=gap(p,v.copy(heelPoint).applyQuaternion(orientation),stairH)
    for(const offset of forefoot){
      v.copy(offset).applyQuaternion(toeRotation).add(hinge).applyQuaternion(orientation)
      low=Math.min(low,gap(p,v,stairH))
    }
    return low
  }
  function solvedGap(pose:Pose,foot:Foot){
    end.fromArray(model.translations,3*foot.ankle)
    orientation.fromArray(model.rotations,4*foot.ankle)
    toeRotation.fromArray(pose.rotations,4*foot.tip)
    return clearance(foot,end)
  }

  // Both the approaching and supporting shoe reach from the same
  // flat footprint. Continue beyond the hinge around the end of the toe.
  function reachPitch(foot:Foot,base:Vector3,heading:Quaternion,allowFront=false){
    const {hinge,length,forefoot}=foot
    localHip.copy(start).sub(base).applyQuaternion(q.copy(heading).invert())
    // On flat/uphill ground, only roll onto the toe for a trailing (push-off) foot.
    // Front-foot reach-down is only for stepping onto a lower surface (stairs/downhill).
    if(!allowFront&&localHip.z<0)return 0
    const comfortable=length-extensionMargin-softZone
    const hipToBall=localHip.distanceTo(hinge)
    if(hipToBall<=comfortable||localHip.length()<=comfortable)return 0
    arm.copy(hinge).negate()
    const pitch=contactPitch(localHip,hinge,arm,comfortable)
    if(pitch<=maxToeFlex)return Math.max(0,pitch)
    arm.applyAxisAngle(pitchAxis,maxToeFlex).sub(forefoot[1])
    return maxToeFlex+Math.max(0,contactPitch(localHip,toeTip,arm,comfortable))
  }

  function update(pose:Pose,x:number,y:number,z:number,yaw:number,seconds:number,weight:number,
    vx:number,vz:number,sampledGrade:number,matched:boolean,clipGrade=0,strideCompress=1,narrowPole=0){
    if(!weight)reset()
    // The legs blend across a motion cut. Track both the course slope (grade) and the
    // clip's own cooked ground slope (authoredGrade) so steep ramps/stairs never wipe out swing lift.
    const kGrade=1-Math.exp(-seconds*18)
    grade+=(sampledGrade-grade)*kGrade
    authoredGrade+=(clipGrade-authoredGrade)*kGrade
    if(Math.abs(grade)<.0001)grade=0
    if(Math.abs(authoredGrade)<.0001)authoredGrade=0
    if(weight&&weight<1)copyPose(pose,ungrounded)
    forwardKinematics(pose,model)
    root.set(x,y,z)
    c=Math.cos(yaw);s=Math.sin(yaw)
    const distance=Math.hypot(vx,vz)
    if(weight)for(let i=0;i<feet.length;i++){
      const foot=feet[i]
      const {hip,knee,ankle,tip,hinge,length,lock,forefoot,release,support,options}=foot
      start.fromArray(model.translations,3*hip)
      mid.fromArray(model.translations,3*knee)
      end.fromArray(model.translations,3*ankle)
      orientation.fromArray(model.rotations,4*ankle)
      const {x:angle,y:heading}=angles.setFromQuaternion(orientation,'YXZ')
      toeRotation.fromArray(pose.rotations,4*tip)
      const flex=-2*Math.atan(toeRotation.x/toeRotation.w)
      const pitch=Math.min(grade?Math.max(0,angle):angle,Math.max(0,flex))
      const margin=.0006+.0009*Math.min(1,Math.abs(pitch)/.13)
      // Preserve the swing height from the cooked gait relative to the clip's own ground plane
      // (authoredGrade), not the steeper course slope, so forward swings keep their full lift.
      const height=(p:Vector3)=>end.y+p.y-authoredGrade*(end.z+p.z)
      let lift=height(v.copy(heelPoint).applyQuaternion(orientation))
      for(const offset of forefoot){
        lift=Math.min(lift,height(v.copy(offset).applyQuaternion(toeRotation).add(hinge).applyQuaternion(orientation)))
      }
      const pivot=pitch<0?heelPoint:hinge
      roll.copy(pivot).applyAxisAngle(pitchAxis,pitch).sub(pivot).applyAxisAngle(up,heading)
      target.copy(end)
      if(strideCompress<.999)target.z*=strideCompress
      const side=i===0?1:-1
      // Seed the first footprint under the already pitched forefoot.
      // A descending toe landing may be far ahead of the flat heel.
      const arriving=!lock.state.planted&&distance>.15&&foot.lastPitch>0&&pose.curves[i]>.5
      if(arriving&&world.sampleFoot(x+c*target.x+s*target.z,z-s*target.x+c*target.z,y).height<y-.005){
        const bend=MathUtils.clamp(foot.lastFlex,0,foot.lastPitch)
        roll.copy(forefoot[1]).applyAxisAngle(pitchAxis,-bend).add(hinge)
          .applyAxisAngle(pitchAxis,foot.lastPitch).sub(toeTip).applyAxisAngle(up,heading)
      }
      point.copy(target).add(roll).applyAxisAngle(up,yaw).add(root).setY(y)
      origin.copy(start).applyAxisAngle(up,yaw).add(root).setY(y)
      // A cut can replace a swing with a plant on the opposite side of the
      // hips. Let the shoe unload and travel through the new step rather
      // than dragging its old anchor through the other leg.
      const held=lock.state.planted,loaded=pose.curves[i]>.5
      if(!loaded||distance<.4)foot.awaitSwing=false
      if(held){
        const [px,,pz]=lock.state.anchor
        const lateral=side*((px-x)*c-(pz-z)*s)
        const stretch=Math.hypot(point.x-px,point.z-pz)
        const reach=Math.hypot(origin.x-px,origin.z-pz)
        // Let each foot find its new spot as the crouch settles. Allow real crossover
        // steps during lateral strafes instead of killing the lock at the centerline.
        const lowStance=pose.translations[3*pelvis+1]<skeleton.rest.translations[3*pelvis+1]-.16
        const strideLimit=distance<.055?(lowStance?.06:.14):.34
        const localSideSpeed=Math.abs(vx*c-vz*s)
        const minLateral=localSideSpeed>.35?-.65:-.14
        if(lateral<minLateral||stretch>strideLimit||reach>.68)pose.curves[i]=0
      }
      if(!held&&(foot.unloaded>0||foot.awaitSwing||weight===1&&(lift>.012||angle-pitch>.14)))pose.curves[i]=0
      const signal=pose.curves[i]>.5
      // Wait for a real swing after a forced release. A late catch on
      // the same support curve can produce a one-frame second plant.
      if(held&&loaded&&!signal)foot.awaitSwing=true
      foot.unloaded=held&&!signal?.14:Math.max(0,foot.unloaded-seconds)
      const {anchor,weight:lockWeight,swivelDelta,planted:active}=lock.update(point.toArray(),origin.toArray(),yaw+heading,
        signal,seconds,[0,0,ball[2]])
      const contact=active?lockWeight:0
      support.weight=contact
      if(contact){
        rotation.setFromAxisAngle(up,heading+swivelDelta)
        planted.fromArray(anchor).sub(root).applyAxisAngle(up,-yaw)
        const swivel=MathUtils.smoothstep(Math.abs(swivelDelta),.13,.29)
        const curl=Math.max(.13*swivel,pitch>0?MathUtils.clamp(flex-pitch,0,.08):0)
        // Measure from the actual support plane. The animation's ankle
        // can be well above a trailing footprint when the pelvis climbs.
        planted.y+=margin-Math.min(gap(planted,v.copy(heelPoint).applyQuaternion(rotation)),
          gap(planted,v.copy(toeTip).applyQuaternion(rotation)))
        const descending=gap(planted,v.copy(toeTip).applyQuaternion(rotation))-margin
        const base=point.copy(planted)
        base.y-=Math.max(0,descending)
        const lowerStep=descending>.015
        const peel=Math.max(.14*swivel,pitch,reachPitch(foot,base,rotation,lowerStep))
        if(!held)foot.peel=lowerStep?Math.max(0,foot.lastPitch):Math.max(0,pitch)
        foot.peel+=clamp(Math.min(peel,1.42)-foot.peel,seconds*7)
        if(foot.peel>0){
          const bend=Math.min(maxToeFlex,Math.max(0,foot.peel-Math.atan2(descending,toeTip.z-heelPoint.z)))
          if(foot.peel>bend){
            const tipPitch=foot.peel-bend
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
        // Keep the anchor through the roll. Only release the contact when the
        // foot is genuinely trailing past full leg extension (after pelvis drop slack),
        // never dropping a fresh or mid-stance plant early into a sideways slide.
        const reach=start.distanceTo(planted)/length
        const trailing=planted.z<-.08
        if(distance>.2&&trailing)support.weight*=1-MathUtils.smoothstep(reach,.985,1.02)
        if(!support.weight){
          // Finish this roll before carrying the solved offset into swing.
          lock.reset()
          foot.unloaded=.14
          foot.awaitSwing=true
          pose.curves[i]=0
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
      const surface=world.sampleFoot(x+c*target.x+s*target.z,z-s*target.x+c*target.z,y)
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
      // Active uphill swing dorsiflexion (pull toes slightly up while lifting the front foot
      // over a steep slope or stair riser so the toe clears cleanly instead of dangling down).
      if(!contact&&foot.arch>.005){
        const toeClear=Math.min(.22,foot.arch*1.8)
        angles.x=Math.max(-maxDorsiflexion,angles.x-toeClear)
        orientation.setFromEuler(angles)
      }
      // Begin a toe-first landing only when actively stepping down onto a lower surface
      // (stairs or downhill). Never force toe-pointing while standing stationary.
      if(!contact&&distance>.15&&surface.height<y-.015&&surface.height>y-.45&&lift<.12){
        rotation.setFromAxisAngle(up,angles.y)
        planted.copy(target)
        planted.y-=gap(planted,v.copy(toeTip).applyQuaternion(rotation))
        const demand=reachPitch(foot,planted,rotation,true)
        const approach=1-MathUtils.smoothstep(lift,.04,.12)
        angles.x=MathUtils.lerp(angles.x,Math.max(angles.x,Math.min(1.42,demand)),approach)
        orientation.setFromEuler(angles)
      }
      // A cut can change both the ankle and the toe on a single sample.
      // Land on the tip first and let the heel settle at a finite speed.
      if(seconds){
        const rate=5+Math.max(0,distance-2)*1.8
        angles.x=foot.lastPitch+clamp(angles.x-foot.lastPitch,rate*seconds)
        orientation.setFromEuler(angles)
        const bend=-2*Math.atan(toeRotation.x/toeRotation.w)
        foot.lastFlex+=clamp(bend-foot.lastFlex,rate*seconds)
        toeRotation.setFromAxisAngle(pitchAxis,-foot.lastFlex).toArray(pose.rotations,4*tip)
      }
      foot.lastPitch=angles.x
      const surfaceGap=clearance(foot,target)
      const floor=target.y+margin-surfaceGap
      foot.floor=floor
      // Preserve authored swing clearance above rising surfaces (stairs/ramps), while keeping
      // a trailing foot high in the pelvis frame on downhills so it never chases the slope down.
      const climbTarget=floor+Math.max(0,lift-margin)
      const swing=floor>target.y?climbTarget:Math.max(floor,MathUtils.lerp(climbTarget,target.y,
        MathUtils.smoothstep(lift,0,.06)))
      target.y=MathUtils.lerp(swing,floor,contact)
      const climbSlope=distance>.15?Math.max(vx*nx+vz*nz<0?-(vx*nx+vz*nz)/(distance*ny):0,grade>0?grade:0):0
      // Smooth bell-shaped uphill forward swing arch driven by the foot's own forward velocity in
      // pelvis space: rises briskly into a clear front-foot knee lift over steep ramps & stairs,
      // holds lift through forward reach, and sets down cleanly right before heel-strike.
      const footFwdVel=seconds>0&&Number.isFinite(foot.prevEndZ)?(end.z-foot.prevEndZ)/seconds:0
      foot.prevEndZ=end.z
      const fwdBell=!contact&&matched&&climbSlope>.08
        ?MathUtils.smoothstep(footFwdVel,.06,.70)*MathUtils.smoothstep(target.z,-.20,.02):0
      const wantArch=MathUtils.clamp((climbSlope-.06)*.22,0,.125)*fwdBell
      const kArch=wantArch>foot.arch?36:24
      foot.arch+=seconds?(wantArch-foot.arch)*(1-Math.exp(-kArch*seconds)):wantArch-foot.arch
      if(!contact&&foot.arch>.001){
        target.y=Math.max(target.y,floor+foot.arch)
      }
      if(weight===1&&seconds&&matched){
        const previousY=foot.ankleY-y
        // Smooth the vertical swing across cuts while retaining the
        // articulated sole as a hard lower bound. Allow smooth uphill ankle lift too.
        const rate=contact?100:34+10*distance
        const delta=(target.y-previousY)*(1-Math.exp(-rate*seconds))
        const speedLimit=1.32+Math.max(0,distance-1.5)*1.4+Math.abs(y-surface.height)*12
        target.y=Math.max(floor,previousY+clamp(delta,seconds*speedLimit))
      }
      if(contact)release.offset.y=target.y-end.y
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
      const poleFloor=MathUtils.lerp(.095,.038,narrowPole)
      options.pole[0]=side*Math.max(side*pole[0],poleFloor);options.pole[1]=pole[1];options.pole[2]=pole[2]
      orientation.toArray(options.orientation)
    }
    if(weight){
      const lower=pelvisOffset(supports,drop,seconds,{maxDrop:.115,response:48})
      drop=Math.min(lower,drop*Math.exp(-12*seconds))
      pose.translations[3*pelvis+1]+=drop
      for(const foot of feet){
        const {support,length,chain,options,kneeAngle}=foot
        support.hip[1]+=drop
        // A cut can move the ankle past extension in one tick. Bound
        // extension velocity at the knee, where the IK response is steep.
        if(seconds&&matched&&kneeAngle<.65&&foot.probe===-1){
          const [hx,hy,hz]=support.hip,[tx,ty,tz]=support.target
          const minReach=length*Math.cos(.5*(kneeAngle+seconds*17))
          const dy=Math.sqrt(Math.max(0,minReach*minReach-(tx-hx)**2-(tz-hz)**2))
          support.target[1]=Math.min(ty,Math.max(foot.floor,hy-dy))
        }
        const minAngle=seconds&&matched?Math.max(0,kneeAngle-seconds*16):0
        foot.maxReach=Math.min(length-extensionMargin,length*Math.cos(.5*minAngle))
        solve(pose,chain,softenReach(support.hip,support.target,foot.maxReach,softZone),options)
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
      if(lock.state.planted&&release.weight>.99&&(foot.probe!==-1||d<.005)){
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
          end.y+=.0008-clearance(foot,end)
          solve(pose,foot.chain,softenReach(foot.support.hip,end.toArray(),foot.maxReach,softZone),foot.options)
          forwardKinematics(pose,model)
          d=solvedGap(pose,foot)
          // An ankle limit can put a descending heel back under load.
          if(foot.probe===0&&gap(end,probe(0).applyQuaternion(orientation))<=d+.004)index=0
        }
        // Carry the previous *solved* location into a heel-to-ball or
        // ball-to-toe handoff. A freshly sampled ankle may be centimetres away.
        for(let j=0;j<3;j++)if(j!==index){
          foot.pivots[j].copy(probe(j)).applyQuaternion(orientation).add(end).applyAxisAngle(up,yaw).add(root).setY(0)
        }
        foot.probe=index
        release.offset.add(end).sub(target.fromArray(foot.support.target))
      }else foot.probe=-1
      if(weight&&d<-.001&&(!grade||!lock.state.planted)){
        const prevEnd=end.clone()
        end.y+=Math.max(0,.0006-d)
        if(weight<1){
          orientation.toArray(foot.options.orientation)
          start.fromArray(model.translations,3*foot.hip)
          mid.fromArray(model.translations,3*foot.knee)
          const pole=transportPole(start.toArray(),mid.toArray(),prevEnd.toArray(),end.toArray(),[start.x,start.y,start.z+1])
          foot.options.pole[0]=pole[0];foot.options.pole[1]=pole[1];foot.options.pole[2]=pole[2]
        }
        solve(pose,foot.chain,end.toArray(),foot.options)
        forwardKinematics(pose,model)
        d=solvedGap(pose,foot)
      }
      low=Math.min(low,d)
      foot.ankleY=end.y+y
      foot.kneeAngle=2*Math.acos(Math.min(1,Math.abs(pose.rotations[4*foot.knee+3])))
    }
    if(weight&&low<0)pose.translations[3*pelvis+1]+=.00035-low
  }
  return {reset,update}
}
