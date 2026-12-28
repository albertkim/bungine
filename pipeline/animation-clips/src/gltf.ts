import {NodeIO,type Node,type Accessor} from '@gltf-transform/core'
import {createAnimator,type Clip,type Track} from '../../../runtime/animation/src/clip.ts'
import {createSkeleton,normalizeRotation,type BoneSpec,type JointProfile} from '../../../runtime/animation/src/core.ts'

function elements(a:Accessor){
  const data=new Float32Array(a.getCount()*a.getElementSize()),element:number[]=[]
  for(let i=0;i<a.getCount();i++)data.set(a.getElement(i,element),i*a.getElementSize())
  if(!data.every(Number.isFinite))throw Error('Nonfinite animation accessor')
  return data
}

// Keep original knots. In glTF each key stores incoming tangent, value and
// outgoing tangent. Tangents are derivatives per second, including for XYZW.
function cubic(keys:Float32Array,data:Float32Array,width:number,rotation:boolean,rate:number){
  if(keys.length<2)throw Error('Expected at least two cubic keys')
  const times:number[]=[],values:number[]=[]
  function append(i:number,t:number,dt:number){
    const a=(3*i+1)*width,b=a+3*width
    const s=t*t*(3-2*t)
    for(let j=0;j<width;j++)values.push((1-s)*data[a+j]+s*data[b+j]+
      dt*t*(1-t)*((1-t)*data[a+width+j]-t*data[b-width+j]))
  }
  for(let i=0;i<keys.length-1;i++){
    const dt=keys[i+1]-keys[i],steps=Math.ceil(dt*rate)
    if(!Number.isSafeInteger(steps)||steps<1)throw Error('Invalid cubic sampling interval')
    for(let k=0;k<steps;k++){
      times.push(keys[i]+dt*k/steps)
      append(i,k/steps,dt)
    }
  }
  times.push(keys[keys.length-1])
  append(keys.length-2,1,0)
  const out=Float32Array.from(values)
  if(rotation)for(let i=0;i<out.length;i+=4)normalizeRotation(out,i)
  return {times,values:out}
}

/** Read uncompressed glTF 2.0 animations in Node. Preserve LINEAR/STEP keys,
 * baking only CUBICSPLINE at intervals no longer than 1/rate seconds. */
export async function readGltfClips(file:string,rate=60,profile?:JointProfile){
  if(!(rate>0&&Number.isFinite(rate)))throw Error('Invalid glTF sample rate')
  const root=(await new NodeIO().read(file)).getRoot()
  const nodes=root.listNodes(),bones:BoneSpec[]=[]
  const curves=new Map<string,number>(),indices=new Map<Node,number>()
  function visit(node:Node):number{
    const existing=indices.get(node)
    if(existing!==undefined)return existing
    const parent=node.getParentNode()
    const parentIndex=parent?visit(parent):-1
    const name=node.getName()||'node_'+nodes.indexOf(node)
    indices.set(node,bones.length)
    bones.push({name,parent:parentIndex,translation:node.getTranslation(),rotation:node.getRotation(),scale:node.getScale()})
    return bones.length-1
  }
  nodes.forEach(visit)
  const clips:Clip[]=root.listAnimations().map((anim,index)=>{
    const tracks:Track[]=[]
    let duration=0
    for(const channel of anim.listChannels()){
      const sampler=channel.getSampler(),path=channel.getTargetPath(),node=channel.getTargetNode()
      const input=sampler?.getInput(),output=sampler?.getOutput()
      if(!sampler||!node||!path||!input||!output||input.getType()!=='SCALAR')throw Error('Incomplete animation channel')
      const mode=sampler.getInterpolation(),name=bones[indices.get(node)!].name
      if(!['LINEAR','STEP','CUBICSPLINE'].includes(mode))throw Error('Unsupported interpolation '+mode)
      const keys=elements(input),data=elements(output)
      if(!keys.length||keys.some((v,i)=>v<0||i>0&&v<=keys[i-1]))throw Error('Invalid keys on '+name)
      duration=Math.max(duration,keys[keys.length-1])
      const weights=path==='weights'
      const width=weights?node.getMesh()?.listPrimitives()[0]?.listTargets().length:path==='rotation'?4:3
      if(!width||output.getElementSize()!==(weights?1:width)||data.length!==keys.length*width*(mode==='CUBICSPLINE'?3:1))
        throw Error('Invalid '+path+' sampler on '+name)
      const {times,values}=mode==='CUBICSPLINE'?cubic(keys,data,width,path==='rotation',rate):{times:keys,values:data}
      const interpolation=mode==='STEP'?'step':'linear'
      if(!weights)tracks.push({name,path,times,values,interpolation})
      else {
        const rest=node.getWeights().length?node.getWeights():node.getMesh()!.getWeights()
        for(let i=0;i<width;i++){
          const curve=name+'.morphTargetInfluences['+i+']'
          curves.set(curve,rest[i]??0)
          tracks.push({name:curve,path:'curve',times,interpolation,values:Float32Array.from(times,(_,k)=>values[k*width+i])})
        }
      }
    }
    return {name:anim.getName()||'animation_'+index,duration,tracks}
  })
  if(!clips.length)throw Error('No glTF animations')
  const skeleton=createSkeleton(bones,[...curves.keys()],profile)
  skeleton.rest.curves.set([...curves.values()])
  const animator=createAnimator(skeleton)
  for(const clip of clips)animator.bind(clip)
  return {skeleton,clips}
}
