import {assetBytes,basis,createRenderer,daylightAir,defaultPresentation,registerMeshes,
  type Camera,type Draw,type TransientLight} from '@bungine/renderer'
import {createCharacter} from '../locomotion/character.ts'
import {geometry,raycastCamera} from '../locomotion/course.ts'
import {inHand,onTable,placeProp,propDraw,propSource,weapons} from '../locomotion/props.ts'
import type {Kind} from '../locomotion/rig.ts'
import {createController,type MoveInput} from './controller.ts'
import {loadLibrary} from './library.ts'

// One-metre grid and survey marks on walkable surfaces.
const surfaceShader=`
fn bungineSurface(m:SurfaceInput, ctx:SurfaceContext)->SurfaceInput {
  var surface=m;
  if(ctx.tag==1. && ctx.normal.y>.6){
    let p=ctx.position.xz;
    let aa=vec2f(ctx.distance*frame.eye.w*2.);
    let cell=abs(fract(p+.5)-.5);
    let line=1.-smoothstep(vec2f(.002),aa+.002,cell);
    let cross=1.-smoothstep(vec2f(.006),aa+.006,cell);
    let major=1.-smoothstep(vec2f(.008),aa+.008,abs(fract(p*.25+.5)-.5)*4.);
    let ink=max(max(line.x,line.y)*.32,max(major.x,major.y)*.5);
    let tick=max(cross.x*step(cell.y,.055),cross.y*step(cell.x,.055));
    surface.color=mix(m.color,vec3f(.032,.09,.17),max(ink,.72*tick)*(1.-smoothstep(10.,32.,ctx.distance)));
    surface.specScale=.12;
  }
  return surface;
}`

async function bytes(file:string){
  const response=await fetch(import.meta.env.BASE_URL+'locomotion-v2/'+file)
  if(!response.ok||response.headers.get('content-type')?.includes('text/html'))throw Error('Missing '+file)
  return new Uint8Array(await assetBytes(response))
}

export async function studio(canvas:HTMLCanvasElement){
  async function actor(kind:Kind){
    const rig=createCharacter(kind)
    const [pack,table]=await Promise.all([bytes(kind+'.bin'),bytes(kind+'.bmm')])
    return {...rig,controller:createController(rig,loadLibrary(rig.skeleton,pack,table))}
  }
  const [male,female]=await Promise.all([actor('male'),actor('female')])
  const actors={male,female}
  const props=registerMeshes(weapons.map(propSource))
  const draws=weapons.map(id=>propDraw(props[id]))
  const meshes={...props,[male.mesh.id]:male.mesh,[female.mesh.id]:female.mesh}
  const renderer=await createRenderer({
    canvas,meshes,surfaceShader,validatePlacements:true,
    graphics:{resolution:'native',dynamicResolution:false,volumetrics:false,reflectionIntensity:0,ssao:true,contact:true},
    atmosphere:{...daylightAir,skyStyle:{zenith:[.58,.69,.79],horizon:[.79,.85,.91],sunDisc:0,sunHalo:[0,0,0]}}
  })
  const floor:Draw={id:'track',p:[0,-.05,0],s:[240,.1,240],color:'#9ebad9',roughness:1,tag:1,
    mobility:'movable',deformation:'rigid',castShadow:false}
  const transientLights:TransientLight[]=[]
  const moving=[floor],scene={geometry},objects=[...geometry]
  const presentation={...defaultPresentation,adaptation:false,temporal:false,bloom:0,clouds:0,fog:0}
  const lighting={direction:312,elevation:62,intensity:.92,fill:1.07}
  const camera:Camera={p:[0,0,0],yaw:0,pitch:0,fov:.39}
  let active=male,cx=0,cy=0,cz=0,shoulder=0,eye=1.6

  function reset(kind:Kind,x=0,z=0,yaw=0){
    active=actors[kind]
    active.controller.reset(x,z,yaw)
    cx=x;cy=active.controller.y;cz=z;shoulder=0;eye=1.6
  }
  function step(input:MoveInput){
    const c=active.controller
    c.step(input)
    shoulder+=(Number(c.aiming)-shoulder)*.22
    eye+=(c.pose.translations[3*c.pose.skeleton.index('pelvis')+1]+.63-eye)*.14
    cx+=(c.x-cx)*.34
    cy+=(c.y-cy)*.24
    cz+=(c.z-cz)*.34
  }
  function render(orbit:{yaw:number,pitch:number},zoom=shoulder,overview=false,profile=false){
    const {controller:c,model,draw,update}=active
    update(c.pose)
    draw.p=[c.x,c.y,c.z]
    draw.yaw=-c.yaw
    floor.p=[Math.round(cx),-.05,Math.round(cz)]
    moving.length=1
    moving.push(draw)
    transientLights.length=0
    for(const [i,id] of weapons.entries()){
      if(c.weapon===id){
        const p=placeProp(draws[i],props[id],inHand(model,id),draw.p,c.yaw)
        if(c.flash)transientLights.push({kind:'point',p,color:'#ffb756',range:2.3,intensity:c.flash*5})
      }else placeProp(draws[i],props[id],onTable(id))
      moving.push(draws[i])
    }
    const aspect=canvas.clientWidth/canvas.clientHeight
    Object.assign(camera,orbit)
    const {front,right}=basis(camera)
    if(overview){
      camera.fov=.78
      const d=Math.max(42,45/aspect)
      camera.p=[-front[0]*d,-front[1]*d,2-front[2]*d]
    }else{
      const height=Math.max(2.72,2.12/aspect)
      const distance=height/(2*Math.tan(.39/2))
      const target=cy+.92+(eye-.92)*zoom
      const range=distance+(Math.max(1.34,1.24/aspect)-distance)*zoom
      const shift=raycastCamera([cx,target,cz],right,Math.min(.435,.39*aspect)*zoom)
      const px=cx+right[0]*shift,pz=cz+right[2]*shift
      let direction=front
      let boom=raycastCamera([px,target,pz],[-front[0],-front[1],-front[2]],range)
      if(boom<1.8-zoom*.95){
        camera.pitch=Math.min(camera.pitch,-Math.atan2(1.1,Math.max(.01,boom*Math.cos(camera.pitch))))
        direction=basis(camera).front
        boom=raycastCamera([px,target,pz],[-direction[0],-direction[1],-direction[2]],range)
      }
      camera.fov=Math.min(1.5,2*Math.atan(height/(2*Math.max(.01,boom))))
      camera.fov+=(.78-camera.fov)*zoom
      camera.p=[px-direction[0]*boom,target-direction[1]*boom,pz-direction[2]*boom]
    }
    objects.length=geometry.length
    objects.push(...moving)
    renderer.draw({profile,camera,objects,moving,scene,lighting,presentation,transientLights})
  }
  return {reset,step,render,renderer,get controller(){return active.controller}}
}
