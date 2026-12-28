import type {Draw,MeshSource,SlotColor} from '@bungine/renderer'
import type {InteractionTransform} from '@bungine/renderer/animation/interactions'
import {Box3,BufferGeometry,CatmullRomCurve3,CylinderGeometry,ExtrudeGeometry,Float32BufferAttribute,
  Path,Quaternion,Shape,SphereGeometry,TubeGeometry,Vector2,Vector3} from 'three'
import {RoundedBoxGeometry} from 'three/addons/geometries/RoundedBoxGeometry.js'
import type {Weapon} from './equipment.ts'

export const equipmentSources:MeshSource[]=[]
const finishes={
  pearl:{color:'#e9e6df',roughness:.29,metallic:.13},
  rubber:{color:'#191b20',roughness:.58,metallic:.04},
  graphite:{color:'#3b3e45',roughness:.36,metallic:.52},
  steel:{color:'#899098',roughness:.32,metallic:.65},
  blade:{color:'#e8e5de',roughness:.25,metallic:.49},
  coral:{color:'#ea593c',roughness:.35,metallic:.08}
} satisfies Record<string,SlotColor>
type Finish=keyof typeof finishes
type Outline=[number,number][]

// Author in millimetres about the grip, baking all rigid pieces of a finish into one draw.
function model(name:string){
  const groups=new Map<Finish,BufferGeometry[]>()
  function add(f:Finish,g:BufferGeometry){
    const parts=groups.get(f)
    if(parts)parts.push(g)
    else groups.set(f,[g])
  }
  function box(f:Finish,x:number,y:number,z:number,w:number,h:number,d:number,r:number){
    add(f,new RoundedBoxGeometry(w,h,d,2,r).translate(x,y,z))
  }
  function profile(f:Finish,points:Outline,w:number,r:number,holes:Outline[]=[]){
    const vectors=(line:Outline)=>line.map(([z,y])=>new Vector2(z,y))
    const shape=new Shape(vectors(points))
    shape.holes=holes.map(line=>new Path(vectors(line)))
    const g=new ExtrudeGeometry(shape,{depth:w-2*r,bevelSize:r,bevelThickness:r,bevelSegments:3})
    add(f,g.translate(0,0,r-w/2).rotateY(-Math.PI/2))
  }
  function finish(){
    const draws:Draw[]=[]
    for(const [f,parts] of groups){
      const id='training-'+name+'-'+f,positions:number[]=[],normals:number[]=[],indices:number[]=[]
      for(const part of parts){
        const base=positions.length/3,{position,normal}=part.attributes
        for(let i=0;i<position.count*3;i++){
          positions.push(position.array[i]*.001)
          normals.push(normal.array[i])
        }
        for(let i=0;i<(part.index?.count??position.count);i++)indices.push(base+(part.index?.array[i]??i))
      }
      const bounds=new Box3().setFromArray(positions)
      const p=bounds.getCenter(new Vector3()).toArray(),s=bounds.getSize(new Vector3()).toArray()
      equipmentSources.push({id,positions,normals,indices,detail:'full'})
      draws.push({id,mesh:id,p,s,...finishes[f]})
    }
    return draws
  }
  return {add,box,profile,finish}
}

function firearm(kind:'rifle'|'pistol'){
  const {add,box,profile,finish}=model(kind)
  function tube(f:Finish,y:number,z:number,r:number,length:number){
    add(f,new CylinderGeometry(r,r,length,32).rotateX(Math.PI/2).translate(0,y,z))
  }
  const rifle=kind==='rifle',bore=rifle?100:80
  profile('rubber',[[-30,60],[12,58],[28,38],[18,19],[-6,-61],[-47,-52],[-17,30],[-18,45]],37,5)
  profile('graphite',[[-48,-54],[-5,-65],[-6,-71],[-50,-60]],39,2)
  for(let i=0;i<6;i++)box('graphite',0,-37+i*10,-24+i*3.4,38,3,25,1)
  profile('graphite',[[10,20],[24,14],[73,14],[79,20],[79,55],[74,55],[73,24],[69,19],[23,19],[10,27]],16,1.5)
  profile('rubber',[[32,50],[42,50],[40,36],[47,24],[40,26],[33,35]],10,1)
  if(rifle){
    // Open skeleton stock and cushioned shoulder pad.
    tube('graphite',100,-126,19,108)
    profile('pearl',[[-285,118],[-109,118],[-109,68],[-139,66],[-259,-25],[-274,-25]],
      43,4,[[[-265,71],[-153,71],[-257,-4]]])
    box('rubber',0,46,-288,48,155,14,6)
    box('pearl',0,104,-201,53,39,177,9)
    for(const z of [-239,-151])box('graphite',0,91,z,54,7,36,3)
    profile('graphite',[[93,38],[151,41],[158,-21],[173,-91],[111,-106],[98,-36]],42,4)
    for(const z of [103,122,141])
      profile('rubber',[[z,27],[z+3,27],[z+9,-24],[z+21,-90],[z+17,-91],[z+5,-24]],43,1)
    profile('pearl',[[-78,123],[137,123],[137,76],[147,60],[149,27],[85,15],[81,45],[-12,45],[-22,60],[-78,66]],53,5)
    box('graphite',0,96,68,61,34,91,5)
    box('steel',0,97,69,63,17,79,3)
    box('graphite',0,132,35,31,10,173,2)
    tube('graphite',100,250,27,238)
    tube('rubber',100,152,33,19)
    box('graphite',0,96,252,56,68,173,10)
    box('rubber',0,61,252,37,17,172,5)
    for(let i=0;i<5;i++)for(const y of [84,112])box('rubber',0,y,185+33*i,57,9,23,4)
    for(let i=0;i<13;i++)box('graphite',0,133,173+13*i,27,9,8,1)
    tube('graphite',100,423,11,190)
    tube('rubber',100,351,20,23)
    profile('graphite',[[351,108],[351,131],[386,179],[395,179],[395,106]],
      16,2,[[[358,126],[385,126],[385,161]]])
    box('graphite',0,144,-32,33,23,38,5)
    box('rubber',0,166,-42,20,27,12,4)
    tube('coral',100,523,14,54)
    for(const z of [518,535])box('rubber',0,100,z,29,4,10,1.8)
  }else{
    profile('graphite',[[-49,61],[153,61],[153,48],[90,48],[75,42],[24,40],[11,30],[-20,37],[-27,50],[-50,53]],38,3)
    box('rubber',0,49,122,34,15,65,3)
    profile('pearl',[[-47,64],[-40,93],[152,93],[153,64]],36,3)
    for(let i=0;i<6;i++){
      const z=-37+7*i
      profile('steel',[[z,66],[z+2,66],[z+9,91],[z+7,91]],37,.6)
    }
    box('graphite',0,85,57,37,23,36,4)
    for(const z of [-31,142])box('graphite',0,98,z,15,8,12,2)
    tube('coral',80,155,9,18)
  }
  tube('rubber',bore,rifle?550:164,rifle?8:6,1)
  return finish()
}

function sword(kind:'sabre'|'longsword'){
  const {add,finish}=model(kind),sabre=kind==='sabre'
  const base=sabre?-78:-193,end=sabre?590:866,tip=sabre?673:958
  function collar(f:Finish,y:number,h:number,top:number,bottom=top,steps=32){
    add(f,new CylinderGeometry(top,bottom,h,steps).translate(0,y,0))
  }
  collar('rubber',(base+69)/2,69-base,18,16)
  const bands=sabre?10:17,pitch=(68-base)/bands
  for(let i=0;i<bands;i++){
    const r=17+3*Math.sin(Math.PI*i/bands)
    collar('graphite',base+(i+.5)*pitch,pitch-1.3,r,r-.7)
  }
  collar('graphite',base-16,34,17,30,10)
  collar('graphite',base-42,18,30,13,10)
  collar('rubber',base-52,5,13,11,10)
  collar('graphite',81,31,24,22)
  // Guard sweeps in the plane of the blade. The sabre bow returns into the pommel.
  const path=sabre?[[110,-82],[94,-72],[86,-46],[84,15],[78,61],[58,83],[14,96],[-39,89],[-71,66],[-86,19]]:
    [[96,-127],[86,-72],[83,0],[86,72],[96,127]]
  const curve=new CatmullRomCurve3(path.map(([y,z])=>new Vector3(0,y,z)))
  const guard=new TubeGeometry(curve,72,sabre?6:10,16)
  const p=guard.attributes.position
  for(let i=0;i<p.count;i++){
    const z=p.getZ(i),y=p.getY(i)
    const flare=(sabre?1.9:.7)*Math.exp(-(z*z+(y-83)**2)/1900)
    p.setX(i,p.getX(i)*(1+flare))
  }
  guard.computeVertexNormals()
  add('graphite',guard)
  for(const t of sabre?[0]:[0,1]){
    const point=curve.getPoint(t)
    add('graphite',new SphereGeometry(sabre?6.3:10.2,20,12).translate(0,point.y,point.z))
  }

  // Narrow the fuller before the tip. Each edge of the section has its own face normal.
  const section=[[.68,0],[1,.21],[1,.44],[.1,1],[-.1,1],[-1,.44],[-1,.21],[-.68,0],
    [-1,-.21],[-1,-.44],[-.1,-1],[.1,-1],[1,-.44],[1,-.21]]
  function blade(f:Finish,levels:number[][]){
    const g=new BufferGeometry(),points:number[]=[],indices:number[]=[]
    for(const [y,w,d,groove] of levels){
      for(const [x,z] of section)points.push((Math.abs(x)<.7&&z===0?x*groove+Math.sign(x)*(1-groove):x)*d,y,z*w)
    }
    const n=section.length,last=n*(levels.length-1)
    for(let j=0;j<n;j++){
      const k=(j+1)%n
      for(let a=0;a<last;a+=n)indices.push(a+j,a+n+j,a+k,a+k,a+n+j,a+n+k)
      if(f==='coral')indices.push(last+n,last+k,last+j)
    }
    if(f==='coral')points.push(0,tip,0)
    g.setAttribute('position',new Float32BufferAttribute(points,3))
    g.setIndex(indices)
    const flat=g.toNonIndexed()
    flat.computeVertexNormals()
    add(f,flat)
  }
  blade('blade',[[92,25,10,1],[117,26,11,1],[141,36,11,1],[166,34,11,1],
    [end-125,28,9,1],[end-82,27,8.5,0],[end,26,8,0]])
  blade('coral',[[end,26,8,0],[end+22,24,7,0],[tip-21,15,5,0],[tip-5,7,3,0],[tip,2,1,0]])
  return finish()
}

function stand(kind:Weapon){
  const {box,finish}=model('stand-'+kind)
  box('graphite',0,893,0,1300,60,320,15)
  box('rubber',0,930,0,1270,20,300,8)
  for(const side of [-1,1]){
    const x=side*440
    box('rubber',x,17,0,147,34,307,10)
    box('pearl',x,448,0,83,840,172,13)
    box('coral',x,806,0,88,39,177,10)
  }
  function rest(x:number,y:number,width:number){
    box('steel',x,(940+y)/2,0,28,y-940,width,5)
    box('rubber',x,y-4,0,41,9,width+8,4)
    for(const sign of [-1,1])box('graphite',x,y+5,sign*(width/2+4),34,34,8,3)
  }
  if(kind==='rifle'){
    rest(-410,1081,54)
    rest(185,1162,63)
  }else if(kind==='pistol'){
    rest(-65,1038,46)
    rest(90,1151,44)
  }else{
    rest(-34,1099,78)
    rest(285,kind==='sabre'?1101:1100,66)
  }
  return finish()
}

const weapons={rifle:firearm('rifle'),pistol:firearm('pistol'),sabre:sword('sabre'),longsword:sword('longsword')}
const stands={rifle:stand('rifle'),pistol:stand('pistol'),sabre:stand('sabre'),longsword:stand('longsword')}

export function weaponDraws(kind:Weapon,world:InteractionTransform):Draw[]{
  const rotation=new Quaternion(...world.rotation),position=new Vector3(...world.position)
  return weapons[kind].map(part=>{
    const p=new Vector3(...part.p).applyQuaternion(rotation).add(position).toArray()
    return {...part,p,rotation:rotation.toArray()}
  })
}

export function standDraws(kind:Weapon,x:number,z:number):Draw[]{
  return stands[kind].map(part=>({...part,p:[x+part.p[0],part.p[1],z+part.p[2]]}))
}
