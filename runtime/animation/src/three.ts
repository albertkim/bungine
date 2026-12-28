import type {JointProfile} from './joint.ts'
import {
  AnimationClip,InterpolateDiscrete,InterpolateLinear,NormalAnimationBlendMode,NumberKeyframeTrack,
  PropertyBinding,QuaternionKeyframeTrack,VectorKeyframeTrack,type Mesh,type Object3D,type Skeleton
} from 'three'
import {createSkeleton,type Pose} from './core.ts'
import type {Clip,Track} from './clip.ts'

const morphName=(mesh:string,index:number)=>`${mesh}.morphTargetInfluences[${index}]`

/** Supply meshes when a morph track uses dictionary names instead of indices. */
export function importThreeClip(clip:AnimationClip,meshes:readonly Mesh[]=[]):Clip{
  if(clip.blendMode!==NormalAnimationBlendMode)throw new Error('Expected an absolute Three.js clip')
  const tracks:Track[]=[]
  for(const track of clip.tracks){
    const mode=track.getInterpolation()
    if(mode!==InterpolateDiscrete&&mode!==InterpolateLinear)
      throw new Error(`Bake cubic or custom interpolation before importing ${track.name}`)
    const interpolation=mode===InterpolateDiscrete?'step':'linear'
    const {nodeName,objectName,objectIndex,propertyName,propertyIndex}=PropertyBinding.parseTrackName(track.name)
    const name=objectName==='bones'?objectIndex:nodeName
    const width=track.getValueSize()
    const {values,times}=track
    const unsupported=()=>new Error(`Unsupported Three.js track: ${track.name}`)
    if(!name||(objectName&&objectName!=='bones')||!Number.isInteger(width)||width<1)throw unsupported()
    if(propertyName==='morphTargetInfluences'&&!objectName){
      if(propertyIndex!==undefined){
        const mesh=meshes.find(m=>(m.name||m.uuid)===name)
        const index=mesh?.morphTargetDictionary?.[propertyIndex]??Number(propertyIndex)
        if(width!==1||!Number.isInteger(index)||index<0)throw unsupported()
        tracks.push({name:morphName(name,index),path:'curve',times,values,interpolation})
      }else{
        // glTF stores every weight for a mesh together at each key.
        for(let i=0;i<width;i++){
          const weights=track.times.map((_,key)=>values[key*width+i])
          tracks.push({name:morphName(name,i),path:'curve',times,values:weights,interpolation})
        }
      }
      continue
    }
    const path=propertyName==='position'?'translation':propertyName==='quaternion'?'rotation':propertyName==='scale'?'scale':null
    if(!path||propertyIndex!==undefined||width!==(path==='rotation'?4:3))throw unsupported()
    tracks.push({name,path,times,values,interpolation})
  }
  return {name:clip.name,duration:clip.duration,tracks}
}

export function exportThreeClip(clip:Clip):AnimationClip{
  if(clip.events?.length)throw new Error('Three.js clips do not support animation events')
  const tracks=clip.tracks.map(({name,path,times,values,interpolation})=>{
    const mode=interpolation==='step'?InterpolateDiscrete:InterpolateLinear
    if(path==='curve'){
      if(!/^.+\.morphTargetInfluences\[\d+\]$/.test(name))throw new Error(`Expected an indexed morph curve: ${name}`)
      return new NumberKeyframeTrack(name,times,values,mode)
    }
    if(path==='rotation')return new QuaternionKeyframeTrack(`${name}.quaternion`,times,values,mode)
    return new VectorKeyframeTrack(`${name}.${path==='translation'?'position':'scale'}`,times,values,mode)
  })
  return new AnimationClip(clip.name,clip.duration,tracks)
}

/** Bind once in the rest pose. The caller owns world matrix and skin palette updates. */
export function bindThreeSkeleton(source:Skeleton,meshes:readonly Mesh[]=[],profile:JointProfile={}){
  const members=new Set<Object3D>(source.bones)
  // Keep spacer nodes between joints, but leave scene and character placement outside the rig.
  for(const bone of source.bones){
    const gap:Object3D[]=[]
    let parent=bone.parent
    while(parent&&!members.has(parent)){
      gap.push(parent)
      parent=parent.parent
    }
    if(parent)for(const node of gap)members.add(node)
  }
  const indices=new Map<Object3D,number>()
  const bones:Object3D[]=[]
  function visit(bone:Object3D){
    if(indices.has(bone))return
    if(bone.parent&&members.has(bone.parent))visit(bone.parent)
    indices.set(bone,bones.length)
    bones.push(bone)
  }
  for(const bone of source.bones)visit(bone)
  const morphs=meshes.flatMap(mesh=>(mesh.morphTargetInfluences??[]).map((_,index,weights)=>({
    name:morphName(mesh.name||mesh.uuid,index),weights,index
  })))
  const skeleton=createSkeleton(bones.map(bone=>({
    name:bone.name||bone.uuid,limit:bone.userData.bungineLimit,parent:bone.parent?indices.get(bone.parent)??-1:-1,
    translation:bone.position.toArray(),rotation:bone.quaternion.toArray(),scale:bone.scale.toArray()
  })),morphs.map(morph=>morph.name),profile)
  morphs.forEach(({weights,index},i)=>{skeleton.rest.curves[i]=weights[index]})
  function apply(pose:Pose){
    if(pose.skeleton!==skeleton)throw new Error('Pose belongs to a different skeleton')
    for(let i=0;i<bones.length;i++){
      const bone=bones[i]
      bone.position.fromArray(pose.translations,i*3)
      bone.quaternion.fromArray(pose.rotations,i*4)
      bone.scale.fromArray(pose.scales,i*3)
      if(!bone.matrixAutoUpdate)bone.updateMatrix()
    }
    for(let i=0;i<morphs.length;i++){
      const {weights,index}=morphs[i]
      weights[index]=pose.curves[i]
    }
  }
  return {skeleton,apply}
}
