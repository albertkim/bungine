import {createAnimator,forwardKinematics} from '@bungine/renderer/animation'
import {Quaternion,Vector3} from 'three'
import {cookClip,readGltfClips} from '../../../pipeline/animation-clips/src/index.ts'
import {sole} from '../feet.ts'
import {rig,sides} from '../rig.ts'

// Bind by name so node ordering and omitted detail joints don't matter.
function checkRig(source){
  for(const side of sides)source.index(side+'ToeBase')
  // Static identity containers are common in exports. Animated containers
  // are rejected when cookClip binds all tracks to the runner by name.
  for(let j=source.parents[source.index('Hips')];j>=0;j=source.parents[j]){
    const {translations,rotations,scales}=source.rest
    if(new Vector3().fromArray(translations,3*j).length()>1e-4||
      new Quaternion().fromArray(rotations,4*j).angleTo(new Quaternion())>1e-4||
      scales.subarray(3*j,3*j+3).some(s=>Math.abs(s-1)>1e-4))
      throw Error('Expected identity transform above Hips at '+source.names[j])
  }
  for(const [i,name] of rig.names.entries()){
    const j=source.names.indexOf(name)
    if(j<0)continue
    const offset=new Vector3().fromArray(source.rest.translations,3*j)
    const rotation=new Quaternion().fromArray(source.rest.rotations,4*j)
    if((name!=='Hips'&&source.names[source.parents[j]]!==rig.names[rig.parents[i]])||
      offset.distanceTo(new Vector3().fromArray(rig.rest.translations,3*i))>1e-4||
      rotation.angleTo(new Quaternion().fromArray(rig.rest.rotations,4*i))>1e-4||
      source.rest.scales.subarray(3*j,3*j+3).some(s=>Math.abs(s-1)>1e-4))
      throw Error('Expected runner hierarchy and rest transforms at '+name)
  }
}

function checkLoop({name,path,values}){
  if(path==='rotation'){
    const start=new Quaternion().fromArray(values).normalize()
    const end=new Quaternion().fromArray(values,values.length-4).normalize()
    if(start.angleTo(end)>.01)throw Error('Rotation does not loop at '+name)
  }else{
    const start=new Vector3().fromArray(values)
    const end=new Vector3().fromArray(values,values.length-3)
    if(start.distanceTo(end)>.001)throw Error('Expected an in-place loop with matching endpoints at '+name)
    // Shoe probes and IK use the runner's fixed dimensions.
    const rest=path==='scale'?rig.rest.scales:rig.rest.translations
    const offset=rig.index(name)*3
    if((path==='scale'||name!=='Hips')&&values.some((v,i)=>Math.abs(v-rest[offset+i%3])>1e-4))
      throw Error('Expected fixed runner dimensions at '+name)
  }
}

function footPlant(side,poses,duration,travel){
  const n=poses.length,ankle=rig.index(side+'Foot')
  const contact=new Float32Array(n)
  // A planted foot can roll from heel to toe. Test each sole point in
  // world space, restoring motor travel only for the velocity estimate.
  for(const [joint,y,z] of sole){
    const j=ankle+joint
    const points=poses.map(p=>{
      const q=new Quaternion().fromArray(p.rotations,4*j)
      return new Vector3(0,y,z).applyQuaternion(q).add(new Vector3().fromArray(p.translations,3*j))
    })
    for(let i=0;i<n;i++){
      const delta=points[(i+1)%n].clone().sub(points[(i+n-1)%n])
      if(Math.abs(points[i].y)<.045&&delta.multiplyScalar(n/(2*duration)).add(travel).length()<.55)contact[i]=1
    }
  }
  const strikes=[]
  const values=Float32Array.from(contact,(v,i)=>{
    const before=contact[(i+n-1)%n]
    if(v&&!before)strikes.push(i)
    return .16*before+.68*v+.16*contact[(i+1)%n]
  })
  if(strikes.length!==1)throw Error(`Expected one ${side} foot strike, found ${strikes.length}. Check velocity and ground height.`)
  return {strike:strikes[0],values}
}

export async function importGait({name,source,animation,velocity}){
  if(!Array.isArray(velocity)||velocity.length!==2||!velocity.every(Number.isFinite)||!Math.hypot(...velocity))
    throw Error('Expected nonzero gait velocity [x,z] in metres per second')
  const [x,z]=velocity
  const {skeleton,clips}=await readGltfClips(source)
  const matches=clips.filter(c=>animation===undefined||animation===c.name)
  if(matches.length!==1)throw Error('Select exactly one animation from '+clips.map(c=>c.name).join(', '))
  checkRig(skeleton)
  const {duration,tracks}=cookClip(rig,matches[0])
  if(!tracks.length)throw Error('Expected animated gait joints')
  tracks.forEach(checkLoop)
  const times=tracks[0].times,n=times.length-1
  const player=createAnimator(rig).bind({name,duration,tracks})
  const poses=Array.from(times.subarray(0,n),t=>forwardKinematics(player.sample(t)))
  const travel=new Vector3(x,0,z)
  const plants=sides.map(side=>footPlant(side,poses,duration,travel))
  // Rotate the unique samples and repeat the new first frame at duration.
  const aligned=tracks.map(track=>{
    const width=track.values.length/times.length
    const values=new Float32Array(track.values.length)
    for(let i=0;i<=n;i++){
      const start=(i+plants[0].strike)%n*width
      values.set(track.values.subarray(start,start+width),i*width)
    }
    return {...track,values}
  })
  plants.forEach(({values},j)=>aligned.push({name:rig.curves[j],path:'curve',times,
    values:Float32Array.from(times,(_,i)=>values[(i+plants[0].strike)%n])}))
  return {clip:{name,duration,tracks:aligned},metadata:{x,z}}
}
