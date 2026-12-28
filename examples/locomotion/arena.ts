import {wall as coverWall} from './equipment.ts'
import type {Draw,MeshSource,V} from '@bungine/renderer'
import {Box3,ExtrudeGeometry,PlaneGeometry,Shape,ShapeGeometry,Vector2,Vector3,type BufferGeometry} from 'three'
import {RoundedBoxGeometry} from 'three/addons/geometries/RoundedBoxGeometry.js'
import {bench,course,crateGrip,crateSize,ground,hurdle,platform,uneven} from './motor.ts'

const pearl='#dbd9d7',stone='#bdbdbc',chalk='#fff9ed',coral='#ea593c',graphite='#303945',steel='#899098'

// Static concrete, rubber and formwork use world coordinates. The visor uses a separate view-dependent sky highlight.
const surfaceShader=`
fn courtGrain(p:vec2f)->f32 {
  var h=fract(p.xyx*vec3f(.1031,.11369,.13787));
  h+=dot(h,h.yzx+19.19);
  return fract((h.x+h.y)*h.z)-.5;
}
fn courtCloud(p:vec2f)->f32 {
  let f=smoothstep(vec2f(0.),vec2f(1.),fract(p));
  let q=floor(p);
  return mix(mix(courtGrain(q),courtGrain(q+vec2f(1.,0.)),f.x),
             mix(courtGrain(q+vec2f(0.,1.)),courtGrain(q+1.),f.x),f.y);
}
fn bungineSurface(m:SurfaceInput,ctx:SurfaceContext)->SurfaceInput {
  if(ctx.tag==0.){return m;}
  var out=m;
  if(ctx.tag==5.){
    if(m.roughness<.15){
      let ray=reflect(normalize(ctx.position-frame.eye.xyz),m.normal);
      let sky=smoothstep(-.06,.32,ray.y);
      let band=smoothstep(.98,.999,dot(ray,normalize(vec3f(-.54,.66,.53))));
      out.emission+=sky*vec3f(.045,.073,.11)+band*vec3f(.32,.36,.39);
    }
    return out;
  }
  let p=ctx.position;
  let uv=select(vec2f(select(p.x,p.z,abs(ctx.normal.x)>.7),p.y),p.xz,abs(ctx.normal.y)>.7);
  let grain=courtGrain(floor(uv*185.))*(1.-smoothstep(4.,14.,ctx.distance));
  let aggregate=courtGrain(floor(uv*49.))*(1.-smoothstep(15.,32.,ctx.distance));
  let tint=courtCloud(uv*2.3)+courtCloud(uv*12.)*.6;
  let rubber=ctx.tag==2.;
  var albedo=.98+grain*select(.24,.36,rubber)+aggregate*.11+tint*select(.105,.04,rubber);
  if(ctx.tag==4.){
    let joint=abs(fract(uv/3.+.5)-.5)*3.;
    albedo-=.38*(1.-smoothstep(.0,.018,min(joint.x,joint.y)));
  }
  if(ctx.tag==3.){
    let hole=(fract(uv/vec2f(1.5,.9))-.5)*vec2f(1.5,.9);
    let edge=abs(fract(uv/vec2f(3.,1.8)+.5)-.5)*vec2f(3.,1.8);
    albedo-=.54*(1.-smoothstep(.011,.039,length(hole)));
    albedo-=.31*(1.-smoothstep(0.,.021,min(edge.x,edge.y)));
    albedo-=.13*(1.-smoothstep(0.,.33,p.y));
  }
  out.color=m.color*albedo;
  return out;
}
`
export function createArena(){
  const geometry:Draw[]=[],sources:MeshSource[]=[]
  const edges=new Map<string,string>()
  function source(g:BufferGeometry){
    const id='arena-'+sources.length
    const {position,normal}=g.attributes
    sources.push({id,positions:position.array,normals:normal.array,detail:'full',
      indices:g.index?.array??Uint32Array.from({length:position.count},(_,i)=>i)})
    return id
  }
  function box(color:string,x:number,y:number,z:number,w:number,h:number,d:number,r=0){
    const s:V=[w,h,d]
    const draw:Draw={id:'court-'+geometry.length,color,p:[x,y,z],s,
      roughness:color===steel?.32:color===graphite?.47:.81,metallic:color===steel?.65:0}
    if(r){
      const key=[...s,r].join()
      if(!edges.has(key))edges.set(key,source(new RoundedBoxGeometry(w,h,d,2,r)))
      draw.mesh=edges.get(key)
    }
    geometry.push(draw)
    return draw
  }
  // Mesh cooking centres and normalizes each axis. Restore its authored dimensions.
  function place(color:string,g:BufferGeometry){
    const bounds=new Box3().setFromArray(g.attributes.position.array)
    const p=bounds.getCenter(new Vector3()),s=bounds.getSize(new Vector3())
    const draw=box(color,p.x,p.y,p.z,s.x||1,s.y||1,s.z||1)
    draw.mesh=source(g)
    return draw
  }
  const {halfWidth:width,halfDepth:depth}=course
  const lane=1.55,track=lane*3+.24
  box(stone,0,-.28,0,43,.5,43).tag=4
  box('#d85850',0,-.015,0,track,.03,2*depth).tag=2
  function paint(x:number,z:number,w:number,d:number,color=chalk){
    box(color,x,-.002,z,w,.008,d).castShadow=false
  }
  for(const side of [-1,1]){
    const span=width-track/2
    box(pearl,side*(track+span)/2,-.015,0,span,.03,2*depth).tag=4
    for(const t of [.5,1.5])paint(side*t*lane,0,.052,2*depth)
    for(let i=-12;i<=12;i++)paint(side*(track/2+.18),i,i%5?.13:.34,.038,i%5?stone:coral)
  }
  for(const z of [-9.4,12.4])paint(0,z,3*lane,.085)
  // Slanted stencil numbers and chevrons, readable from the start facing +Z.
  const marks=[
    [[1,7],[1,9],[3,10],[5,10],[5,0],[2.8,0],[2.8,7.8]],
    [[0,7],[0,9],[1,10],[5,10],[6,9],[6,6],[2,2.4],[2,2],[6,2],[6,0],[0,0],[0,3],[4,6.8],[4,8],[2,8],[2,7]],
    [[0,8],[0,10],[5,10],[6,9],[6,6],[5,5],[6,4],[6,1],[5,0],[0,0],[0,2],[4,2],[4,4],[1,4],[1,6],[4,6],[4,8]],
    [[-3,0],[3,3],[9,0],[9,2],[3,5],[-3,2]]
  ]
  const stencils=marks.map((points,i)=>{
    const shape=new Shape(points.map(([u,v])=>new Vector2((3-u-(i===3?0:(v-5)*.12))*.1,-v*.125)))
    const g=new ShapeGeometry(shape).rotateX(-Math.PI/2).scale(1,0,1)
    g.computeVertexNormals()
    const bounds=new Box3().setFromArray(g.attributes.position.array)
    const size=bounds.getSize(new Vector3())
    return {mesh:source(g),w:size.x,d:size.z}
  })
  function stamp(i:number,x:number,z:number){
    const {mesh,w,d}=stencils[i]
    const draw=box(chalk,x,.002,z+d/2,w,1,d)
    draw.mesh=mesh
    draw.castShadow=false
  }
  for(let i=0;i<3;i++){
    const x=(1-i)*lane
    stamp(i,x,-11.16)
    stamp(i,x,10.72)
    for(const z of [-5,-4.54,8])stamp(3,x,z)
  }

  const u=uneven
  const waves=new PlaneGeometry(u.right-u.left,u.end-u.start,60,200)
    .rotateX(-Math.PI/2).translate((u.left+u.right)/2,0,(u.start+u.end)/2)
  const pos=waves.attributes.position
  for(let i=0;i<pos.count;i++)pos.setY(i,ground(pos.getX(i),pos.getZ(i)))
  waves.computeVertexNormals()
  place('#aca99e',waves)
  const p=platform,mid=(p.left+p.right)/2,span=p.right-p.left
  const slope=new Shape([new Vector2(p.start,0),new Vector2(p.top,p.height),new Vector2(p.top,0)])
  place(pearl,new ExtrudeGeometry(slope,{depth:span,bevelEnabled:false}).rotateY(-Math.PI/2).translate(p.right,0,0))
  box(pearl,mid,p.height/2,(p.end+p.top)/2,span,p.height,p.end-p.top)
  const angle=-Math.atan2(p.height,p.top-p.start)
  for(const edge of [p.left+.11,p.right-.11]){
    const rise=box(coral,edge,p.height/2-.002,(p.top+p.start)/2,.075,.008,Math.hypot(p.height,p.top-p.start))
    rise.rotation=[Math.sin(angle/2),0,0,Math.cos(angle/2)]
    rise.castShadow=false
    box(coral,edge,p.height-.002,(p.end+p.top)/2,.075,.008,p.end-p.top).castShadow=false
  }
  for(let i=1;i<p.steps;i++){
    const h=p.height*(1-i/p.steps),z=p.end+(i-.5)*p.tread
    box(pearl,mid,h/2,z,span,h,p.tread,.012)
    box(stone,mid,h-.009,z+p.tread/2-.042,span-.08,.02,.046).castShadow=false
  }

  // Panel courses flank each portal. A recessed backing closes the joints.
  const concrete=['#dbd7d4','#dfdcd7','#d8d6d3','#e1dfdc','#dcdad6']
  function wall(x:number,z:number,sideways:boolean,sign:number,columns:number,opening:number){
    function panel(color:string,u:number,y:number,inset:number,w:number,h:number,d:number){
      if(sideways)return box(color,x+sign*inset,y,z+u,d,h,w)
      return box(color,x+u,y,z+sign*inset,w,h,d)
    }
    for(let i=0;i<columns;i++){
      const u=(i-(columns-1)/2)*3
      const gap=Math.abs(u-opening)<3
      const from=gap?2:0
      panel(stone,u,(3+from)*.9-.026,-.26,3,(3-from)*1.8+.052,.4)
      for(let j=from;j<3;j++)
        panel(concrete[(i+3*j)%5],u,.9+1.8*j,-.035,2.985,1.789,.07).tag=3
    }
    panel(pearl,0,5.47,-.2,columns*3,.14,.53)
    panel(graphite,opening,3.59,-.18,6,.025,.26)
  }
  wall(0,21,false,-1,14,0)
  wall(0,-21,false,1,14,0)
  wall(21,0,true,-1,14,-3)
  wall(-21,0,true,1,14,-12)
  for(const side of [-1,1]){
    for(const corner of [-1,1])box(stone,corner*21.18,2.67,side*21.18,.5,5.46,.5)
    box(stone,0,-.22,side*26,13,.36,9)
    for(const i of [-1.5,-.5,.5,1.5])box(pearl,i*lane,-.05,side*22,.052,.052,14)
    box('#c15a51',0,-.052,side*22,track,.05,14)
    box(pearl,0,.85,side*30,15,1.8,.34)
    box(stone,side*25,-.22,side===1?-3:-12,8,.36,12)
    box(pearl,side*28,.95,side===1?-3:-12,.34,2,14)
    const gate=side===1?0:1
    const {mesh,w,d}=stencils[gate],q=Math.SQRT1_2
    const number=box('#a14e41',side*4.5,1.76,side*20.988,w*1.65,1,d*1.65)
    number.mesh=mesh
    number.castShadow=false
    number.rotation=side===1?[-q,0,0,q]:[0,q,q,0]
    box(coral,side*3.1,1.8,side*20.988,.18,3.6,.04).castShadow=false
    // Dark drainage slots at the limits of the running surface.
    box('#797975',side*(width+.06),-.025,0,.12,.048,depth*2+.24)
    box('#797975',0,-.025,side*(depth+.06),width*2,.048,.12)
  }
  // West stand. The stair aisle gains three risers per terrace.
  for(let i=0;i<6;i++){
    const x=-16.5-i*.75,h=.48*(i+1)
    for(const z of [9.6,16.8]){
      box(pearl,x-.375,h/2-.02,z,.75,h+.04,5.6,.028)
      box(steel,x+.002,h-.09,z,.018,.024,5.5)
    }
    for(let j=0;j<3;j++){
      const rise=h-(2-j)*.16
      box(stone,x-.125-j*.25,rise/2-.02,13.2,.25,rise+.04,1.6,.012)
    }
  }
  // Bending the tribune down to the apron gives the quarter pipe a continuous lip.
  const arc=new Shape()
  arc.moveTo(-21,-.04)
  arc.lineTo(-16.5,-.04)
  arc.lineTo(-16.5,0)
  arc.bezierCurveTo(-18.55,0,-19.8,1.27,-20.15,2.88)
  arc.lineTo(-21,2.88)
  place(pearl,new ExtrudeGeometry(arc,{depth:5,bevelEnabled:false,curveSegments:36}).translate(0,0,1.8))
  box(steel,-20.16,2.877,4.3,.06,.048,4.99,.017)
  box(stone,-20.72,5.95,10.5,.56,1.1,19)
  for(const z of [1.3,7.1,13.1,19.1])
    box(pearl,-19,6.23,z,5,.43,.29,.024)
  box(pearl,-19.9,6.6,10.3,3.2,.36,20,.04)
  box(pearl,-16.78,6.6,10.3,.56,.36,20,.034)
  for(let i=0;i<40;i++)box(stone,-17.68,6.55,.55+.5*i,1.26,.23,.23)
  // A return below the canopy frames the open end of the seating.
  box(pearl,-18.75,3.22,1.62,4.5,6.52,.36,.032)
  box(stone,-19.5,.42,-2.7,3,.92,8.25,.04)

  for(const d of geometry)if(d.tag===undefined&&d.castShadow!==false&&d.color!==steel)d.tag=1

  const h=hurdle,b=bench
  box(chalk,h.x,h.height-.056,h.z,h.width,.108,.145,.012)
  box(steel,h.x,.047,h.z,h.width-.1,.037,.058,.006)
  for(const side of [-1,1]){
    const x=h.x+side*(h.width/2-.065)
    box(graphite,x,.011,h.z,.105,.022,h.depth,.009)
    box(chalk,x,.044,h.z,.102,.066,h.depth-.008,.01)
    box(coral,x,(h.height-.04)/2,h.z,.055,h.height-.16,.055,.006)
    box(steel,x,.114,h.z,.078,.091,.078,.008)
    box(steel,x,h.height-.135,h.z,.068,.098,.068,.006)
    for(let i=0;i<3;i++)box(coral,h.x+side*(.25+.49*i),h.height-.056,h.z,.226,.112,.147,.01)
    box(steel,x,h.height-.055,h.z,.04,.04,.15,.014)

    const leg=b.x+side*b.width*.34
    box(graphite,leg,.027,b.z,.24,.054,b.depth-.1,.014)
    box(stone,leg,(b.height-.045)/2,b.z,.18,b.height-.11,b.depth-.15,.024)
    box(graphite,leg,b.height-.086,b.z,.22,.045,b.depth-.052,.009)
  }
  for(let i=0;i<4;i++)box(pearl,b.x,b.height-.035,b.z+(i-1.5)*b.depth/4,b.width,.07,b.depth/4-.009,.012)

  const {x:wx,z:wz,width:w,height:wh,depth:d}=coverWall
  box(stone,wx,wh/2,wz,w,wh,d,.035)
  box(graphite,wx,.07,wz,w+.04,.14,d+.04,.018)
  box(pearl,wx,wh-.036,wz,w+.01,.072,d+.016,.015)
  for(const side of [-1,1]){
    box(coral,wx,wh-.13,wz+side*d/2,w-.08,.065,.008)
    for(const end of [-1,1])box(graphite,wx+end*(w/2-.14),.54,wz+side*d/2,.06,.8,.01)
  }
  const start=geometry.length,c=crateSize,g=crateGrip
  box(pearl,0,.244,0,.398,.402,c-.038,.033)
  box(graphite,0,.039,0,c-.022,.062,c-.022,.024)
  box(graphite,0,c-.112,0,c-.018,.028,c-.018,.01)
  box(chalk,0,c-.059,0,c-.008,.087,c-.008,.024)
  box(stone,0,c-.02,0,c-.132,.04,c-.132,.018)
  for(const side of [-1,1]){
    const x=side*g.x
    box(pearl,side*.218,.136,0,.088,.182,.49,.023)
    box(graphite,side*.198,g.y,g.z,.012,.203,.26,.005)
    box(graphite,x,g.y,g.z,.036,.187,.036,.016)
    for(const sign of [-1,1]){
      box(steel,side*.233,g.y+sign*.091,g.z,.074,.026,.04,.008)
      box(pearl,side*.222,.247,sign*.22,.094,.38,.098,.02)
      box(graphite,side*.227,.499,sign*.227,.096,.101,.096,.024)
      box(graphite,side*.227,.047,sign*.227,.096,.094,.096,.015)
      box(graphite,side*.134,.444,sign*.263,.076,.127,.022,.008)
      box(steel,side*.134,.415,sign*.273,.056,.037,.004,.001)
      box(coral,side*.134,.448,sign*.273,.054,.02,.004)
    }
  }
  const parts=geometry.splice(start)
  function crate(x:number,y:number,z:number,yaw:number):Draw[]{
    const cos=Math.cos(yaw),sin=Math.sin(yaw)
    return parts.map(part=>{
      const [dx,dy,dz]=part.p
      return {...part,p:[x+cos*dx+sin*dz,y+dy,z+cos*dz-sin*dx],yaw:-yaw}
    })
  }
  return {geometry,sources,crate,surfaceShader}
}
