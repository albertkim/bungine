import {MathUtils,Matrix4,BufferGeometry,CylinderGeometry,Euler,Float32BufferAttribute,Quaternion,TorusGeometry,Vector3} from 'three'
import {RoundedBoxGeometry} from 'three/addons/geometries/RoundedBoxGeometry.js'
import type {Draw,Mesh,MeshRange,MeshSource,V} from '@bungine/renderer'
import {forwardKinematics,type Pose,type Vec3} from '@bungine/renderer/animation'
import {applyJointLimits} from '@bungine/renderer/animation/limits'
import type {InteractionSocket,InteractionTransform} from '@bungine/renderer/animation/interactions'
import {pedestal} from './course.ts'

export const weapons=['katana','carbine'] as const
export type Weapon=typeof weapons[number]
const pitch=(angle:number)=>new Quaternion().setFromEuler(new Euler(angle*Math.PI/180,0,0))
// Author in metres from the centre of the closed right hand, +Z along the blade or bore.
export const palm:V=[.035,-.076,0]
export const grip={katana:pitch(20),carbine:pitch(119)}
export const foregrip:InteractionSocket={position:[0,.03,.213],rotation:pitch(-106).toArray(),palm:[-.035,-.076,0]}
export const pommel:InteractionSocket={position:[0,0,-.142],rotation:pitch(-20).toArray(),palm:[-.035,-.076,0]}
export const muzzle:V=[0,.101,.502]
const up=new Vector3(0,1,0)
// Seed the arm with elbow flexion about its anatomical axis. This keeps
// the roll at the shoulder and leaves a small correction for socket IK.
export function reach(pose:Pose,side:'left'|'right',point:Vector3,orientation:Quaternion,offset:Vec3,pole:Vector3){
  const {skeleton}=pose,model=forwardKinematics(pose)
  const shoulder=skeleton.index(side+'Shoulder'),elbow=skeleton.index(side+'Elbow'),wrist=skeleton.index(side+'Wrist')
  const a=new Vector3().fromArray(pose.translations,3*elbow),b=new Vector3().fromArray(pose.translations,3*wrist)
  const line=point.clone().sub(new Vector3(...offset).applyQuaternion(orientation))
    .sub(new Vector3().fromArray(model.translations,3*shoulder))
  const bend=Math.acos(MathUtils.clamp((line.lengthSq()-a.lengthSq()-b.lengthSq()-2*a.x*b.x)/(2*a.y*b.y),-.86,.999))
  const flex=pitch(-bend*180/Math.PI)
  const plane=(d:Vector3,h:Vector3)=>{
    const z=d.clone().normalize(),x=h.clone().cross(z).normalize()
    return new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(x,z.clone().cross(x),z))
  }
  const q=plane(line,pole).multiply(plane(a.clone().add(b.applyQuaternion(flex)),a).invert())
  new Quaternion().fromArray(model.rotations,4*skeleton.parents[shoulder]).invert().multiply(q).toArray(pose.rotations,4*shoulder)
  flex.toArray(pose.rotations,4*elbow)
  q.multiply(flex).invert().multiply(orientation).toArray(pose.rotations,4*wrist)
}

// Limit-aware two-bone arm reach: evaluates preferredPole first and swivels the elbow only
// when shoulder, elbow, or wrist limits block the exact palm position or grip orientation.
export function gripReach(
  pose:Pose,side:'left'|'right',point:Vector3,orientation:Quaternion,offset:Vec3,
  preferredPole:Vector3,outPole?:Vector3,scratch?:Pose
){
  const {skeleton}=pose
  const shoulder=skeleton.index(side+'Shoulder'),elbow=skeleton.index(side+'Elbow'),wrist=skeleton.index(side+'Wrist')
  const bones=[shoulder,elbow,wrist]
  const sPos=new Vector3().fromArray(forwardKinematics(pose,scratch).translations,3*shoulder)
  const wTarget=point.clone().sub(new Vector3(...offset).applyQuaternion(orientation))
  const axis=wTarget.sub(sPos)
  if(axis.lengthSq()<1e-6)axis.set(0,-1,0)
  else axis.normalize()
  const u=preferredPole.clone().addScaledVector(axis,-preferredPole.dot(axis))
  if(u.lengthSq()<1e-5){
    const ref=Math.abs(axis.y)<.9?up:new Vector3(1,0,0)
    u.crossVectors(ref,axis)
  }
  u.normalize()
  const v=new Vector3().crossVectors(axis,u).normalize()
  const saved=bones.map(b=>pose.rotations.slice(4*b,4*b+4))
  const tmp=new Vector3(),lwQ=new Quaternion(),cand=new Vector3()
  const evalPole=(pole:Vector3,swivel:number)=>{
    reach(pose,side,point,orientation,offset,pole)
    applyJointLimits(pose,{bones,soft:false})
    const w=forwardKinematics(pose,scratch)
    lwQ.fromArray(w.rotations,4*wrist)
    tmp.set(...offset).applyQuaternion(lwQ).add(cand.fromArray(w.translations,3*wrist))
    const posErr=point.distanceTo(tmp)
    const angErr=lwQ.angleTo(orientation)
    return {posErr,angErr,score:posErr*1200+angErr*60+Math.abs(swivel)*.8}
  }
  let best=evalPole(u,0),bestAngle=0,bestPole=u.clone()
  let bestRots=bones.map(b=>pose.rotations.slice(4*b,4*b+4))
  if(best.posErr>.0008||best.angErr>.012){
    const tryAngle=(a:number)=>{
      const p=u.clone().multiplyScalar(Math.cos(a)).addScaledVector(v,Math.sin(a))
      for(let k=0;k<3;k++)pose.rotations.set(saved[k],4*bones[k])
      const r=evalPole(p,a)
      if(r.score<best.score){
        best=r;bestAngle=a;bestPole=p
        bestRots=bones.map(b=>pose.rotations.slice(4*b,4*b+4))
      }
    }
    for(let deg=10;deg<=180;deg+=10){
      const a=deg*Math.PI/180
      tryAngle(a)
      if(deg<180)tryAngle(-a)
    }
    for(const step of [4,1.5]){
      const center=bestAngle
      for(const s of [-2,-1,1,2])tryAngle(center+s*step*Math.PI/180)
    }
    for(let k=0;k<3;k++)pose.rotations.set(bestRots[k],4*bones[k])
  }
  if(best.posErr>.0012){
    for(let iter=0;iter<3;iter++){
      const w=forwardKinematics(pose,scratch)
      lwQ.fromArray(w.rotations,4*wrist)
      tmp.set(...offset).applyQuaternion(lwQ).add(cand.fromArray(w.translations,3*wrist))
      if(point.distanceTo(tmp)<.0008)break
      reach(pose,side,point,lwQ,offset,bestPole)
      applyJointLimits(pose,{bones,soft:false})
    }
  }
  if(outPole)outPole.copy(bestPole)
  return best
}

export function inHand(model:Pose,id:Weapon){
  const i=model.skeleton.index('rightWrist')
  const q=new Quaternion().fromArray(model.rotations,i*4)
  const p=new Vector3(...palm).applyQuaternion(q).add(new Vector3().fromArray(model.translations,i*3))
  return {position:p.toArray(),rotation:q.multiply(grip[id]).normalize().toArray()}
}

export function onTable(id:Weapon){
  const blade=id==='katana'
  return {
    position:[pedestal.x+(blade?-.24:.24),pedestal.y+(blade?.043:.034),pedestal.z+(blade?.078:.757)] as V,
    rotation:new Quaternion().setFromEuler(new Euler(0,Math.PI/2+(blade?-.13:.32),-Math.PI/2,'YXZ')).toArray()
  }
}

export function placeProp(draw:Draw,mesh:Mesh,prop:InteractionTransform,actor?:V,yaw=0){
  const p=new Vector3(...prop.position),q=new Quaternion(...prop.rotation)
  if(actor){
    const turn=new Quaternion().setFromAxisAngle(up,yaw)
    p.applyQuaternion(turn).add(new Vector3(...actor))
    q.premultiply(turn)
  }
  // cookMesh centres and normalizes the source. Rotate its centre offset too.
  draw.rotation=q.toArray()
  draw.p=new Vector3(...mesh.center).applyQuaternion(q).add(p).toArray()
  return new Vector3(...muzzle).applyQuaternion(q).add(p).toArray()
}

const finishes={
  steel:{color:'#d4e4ef',roughness:.22,metallic:.72},edge:{color:'#f4fafc',roughness:.18,metallic:.36},
  gunmetal:{color:'#394551',roughness:.37,metallic:.56},polymer:{color:'#1c2530',roughness:.72},
  brass:{color:'#c58d45',roughness:.34,metallic:.66},cord:{color:'#553038',roughness:.84},
  glass:{color:'#21738a',roughness:.16,metallic:.42}
}
type Finish=keyof typeof finishes
const placement={mobility:'movable',deformation:'rigid',castShadow:true} as const
export function propDraw(mesh:Mesh):Draw{
  return {...placement,id:mesh.id,mesh:mesh.id,p:[0,0,0],s:mesh.size,color:'#ffffff',slotColors:finishes}
}

export function propSource(id:Weapon):MeshSource{
  const positions:number[]=[],normals:number[]=[],indices:number[]=[],ranges:MeshRange[]=[]
  function part(slot:Finish,g:BufferGeometry){
    const start=positions.length/3,firstIndex=indices.length
    const p=g.getAttribute('position'),n=g.getAttribute('normal')
    positions.push(...p.array)
    normals.push(...n.array)
    for(let i=0;i<(g.index?.count??p.count);i++)indices.push(start+(g.index?g.index.getX(i):i))
    ranges.push({slot,firstIndex,indexCount:indices.length-firstIndex})
  }
  function box(slot:Finish,x:number,y:number,z:number,w:number,h:number,d:number,angle=0){
    part(slot,new RoundedBoxGeometry(w,h,d,1,Math.min(.004,.35*Math.min(w,h,d))).rotateX(angle).translate(x,y,z))
  }
  function tube(slot:Finish,z:number,r:number,length:number,y=0){
    part(slot,new CylinderGeometry(r,r,length,24).rotateX(Math.PI/2).translate(0,y,z))
  }
  if(id==='katana'){
    tube('cord',-.058,.016,.244)
    for(let i=0;i<13;i++){
      const z=-.165+i*.018
      for(const tilt of [-.37,.37])part('polymer',new TorusGeometry(.016,.0028,6,24).rotateY(tilt).translate(0,0,z))
    }
    tube('brass',-.182,.018,.012)
    tube('brass',.058,.019,.013)
    tube('polymer',.071,.043,.012)
    box('brass',0,0,.089,.015,.038,.028)
    // Four bevels run from a thick spine to the cutting edge. Keep the
    // ridge normals split and turn the last few sections into the point.
    const section=[[-.004,-.016],[.004,-.016],[.005,.003],[0,.019],[-.005,.003]]
    for(const [i,[x,y]] of section.entries()){
      const [u,v]=section[(i+1)%section.length],p:number[]=[],faces:number[]=[]
      for(let j=0;j<=48;j++){
        const t=j/48,k=2*j,width=(1-.24*t)*Math.min(1,(1.001-t)*13)
        const arc=.046*t*t-.009*(1-width),z=.095+t*.745
        p.push(x*width,arc+y*width,z,u*width,arc+v*width,z)
        if(j)faces.push(k-2,k-1,k,k,k-1,k+1)
      }
      const blade=new BufferGeometry()
      blade.setAttribute('position',new Float32BufferAttribute(p,3))
      blade.setIndex(faces)
      blade.computeVertexNormals()
      part(i===2||i===3?'edge':'steel',blade)
    }
  }else{
    box('polymer',0,.01,.005,.036,.146,.049,.32)
    box('gunmetal',0,.085,.047,.065,.088,.247)
    box('polymer',0,.095,-.151,.049,.059,.168)
    box('polymer',0,.061,-.23,.06,.135,.046,-.09)
    box('gunmetal',0,.037,-.16,.033,.032,.142,.3)
    box('gunmetal',0,-.012,.11,.046,.148,.064,-.14)
    box('polymer',0,-.084,.12,.052,.024,.071,-.14)
    box('polymer',0,.095,.25,.061,.075,.193)
    box('polymer',0,.02,.211,.035,.125,.044,.2)
    for(let i=0;i<10;i++)box('gunmetal',0,.095,.17+i*.018,.064,.056,.008)
    tube('gunmetal',.404,.014,.156,.101)
    tube('polymer',.472,.021,.061,.101)
    for(let i=0;i<3;i++)tube('gunmetal',.455+i*.015,.022,.006,.101)
    box('gunmetal',0,.135,.09,.043,.015,.38)
    box('polymer',0,.152,.019,.05,.029,.091)
    tube('polymer',.019,.034,.103,.186)
    for(const z of [-.033,.071])tube('glass',z,.026,.002,.186)
    for(const x of [-.033,.033])box('brass',x,.092,.053,.003,.012,.055)
  }
  return {...placement,id,positions,normals,indices,ranges,detail:'full'}
}
