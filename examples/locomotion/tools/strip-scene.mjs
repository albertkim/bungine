import {
  BoxGeometry,BufferGeometry,Color,DirectionalLight,ExtrudeGeometry,Float32BufferAttribute,GridHelper,Group,
  HemisphereLight,Mesh,MeshStandardMaterial,PlaneGeometry,Scene,Shape,Vector2
} from 'three'
import {createPose} from '@bungine/renderer/animation'
import {bench,crateSize,ground,hurdle,platform,uneven} from '../motor.ts'
import {rig} from '../rig.ts'
import {createRunner} from '../runner.ts'

export function createStripScene(){
  const scene=new Scene()
  scene.background=new Color('#112035')
  const key=new DirectionalLight('#fff5e9',2.1)
  key.position.set(4,6,3)
  scene.add(key,new HemisphereLight('#e1efff','#b0adc2',1.9))

  const runner=createRunner()
  const slots=runner.draw(createPose(rig),0,0,0,0)[0].slotColors
  const materials=Object.entries(slots).map(([name,{color,roughness,metallic=0}])=>
    new MeshStandardMaterial({name,color,roughness,metalness:metallic}))
  const parts=new Map()
  for(const {id,positions,indices,ranges} of runner.sources){
    const geometry=new BufferGeometry()
    geometry.setAttribute('position',new Float32BufferAttribute(positions,3))
    geometry.setIndex(indices)
    // draw() positions the centre of the bounds. The source is already in metres.
    geometry.center()
    geometry.computeVertexNormals()
    for(const {slot,firstIndex,indexCount} of ranges)
      geometry.addGroup(firstIndex,indexCount,materials.findIndex(m=>m.name===slot))
    const mesh=new Mesh(geometry,materials)
    parts.set(id,mesh)
    scene.add(mesh)
  }

  const floor=new Mesh(new PlaneGeometry(60,60),new MeshStandardMaterial({color:'#293e54'}))
  floor.rotation.x=-Math.PI/2
  const grid=new GridHelper(60,120,'#60768c','#43596f')
  grid.position.y=.001
  scene.add(floor,grid)

  const stone=new MeshStandardMaterial({color:'#68829b'})
  const accent=new MeshStandardMaterial({color:'#efa65d'})
  function box(parent,x,y,z,w,h,d,material=stone){
    const mesh=new Mesh(new BoxGeometry(w,h,d),material)
    mesh.position.set(x,y,z)
    parent.add(mesh)
    return mesh
  }
  const stairs=new Group(),p=platform,width=p.right-p.left,mid=(p.left+p.right)/2
  const slope=new Shape([new Vector2(p.start,0),new Vector2(p.top,p.height),new Vector2(p.top,0)])
  const ramp=new ExtrudeGeometry(slope,{depth:width,bevelEnabled:false}).rotateY(-Math.PI/2).translate(p.right,0,0)
  stairs.add(new Mesh(ramp,stone))
  box(stairs,mid,p.height/2,(p.end+p.top)/2,width,p.height,p.end-p.top)
  for(let i=1;i<p.steps;i++){
    const z=p.end+(i-.5)*p.tread,h=ground(mid,z)
    box(stairs,mid,h/2,z,width,h,p.tread)
  }
  const u=uneven
  const waves=new PlaneGeometry(u.right-u.left,u.end-u.start,60,200)
    .rotateX(-Math.PI/2).translate((u.left+u.right)/2,0,(u.start+u.end)/2)
  const pos=waves.attributes.position
  for(let i=0;i<pos.count;i++)pos.setY(i,ground(pos.getX(i),pos.getZ(i)))
  waves.computeVertexNormals()
  const terrain=new Mesh(waves,stone)
  const rail=new Group(),h=hurdle
  box(rail,h.x,h.height-.055,h.z,h.width,.11,.145,accent)
  for(const sign of [-1,1])box(rail,h.x+sign*(h.width/2-.065),h.height/2,h.z,.055,h.height,.055)
  scene.add(stairs,terrain,rail)
  const b=bench,seat=box(scene,b.x,b.height/2,b.z,b.width,b.height,b.depth)
  const load=box(scene,0,0,0,crateSize,crateSize,crateSize,accent)

  function setPose(pose,m,crate){
    for(const {mesh,p,rotation} of runner.draw(pose,m.x,m.y,m.z,m.yaw)){
      const part=parts.get(mesh)
      part.position.fromArray(p)
      part.quaternion.fromArray(rotation)
    }
    load.position.set(crate.x,crate.y+crateSize/2,crate.z)
    load.rotation.y=crate.yaw
    // Orthographic views can put a remote obstacle directly in front of the runner.
    stairs.visible=m.x>=p.left-1&&m.x<=p.right+1
    terrain.visible=m.x>=u.left-1&&m.x<=u.right+1
    rail.visible=Math.hypot(m.x-h.x,m.z-h.z)<3
    seat.visible=Math.hypot(m.x-b.x,m.z-b.z)<2
    load.visible=Math.hypot(m.x-crate.x,m.z-crate.z)<1.8
  }
  return {scene,setPose}
}
