import {assetBytes,basis,createRenderer,daylightAir,defaultPresentation,registerMeshes,
  type Camera,type Draw,type TransientLight} from '@bungine/renderer'
import {createCharacter} from './character.ts'
import {courseWorld,geometry,pedestal,raycastCamera} from './course.ts'
import {inHand,onTable,placeProp,propDraw,propSource,weapons} from './props.ts'
import type {PickupTable} from './combat.ts'
import type {Kind} from './rig.ts'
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
  const response=await fetch(import.meta.env.BASE_URL+'locomotion/'+file)
  if(!response.ok||response.headers.get('content-type')?.includes('text/html'))throw Error('Missing '+file)
  return new Uint8Array(await assetBytes(response))
}

export async function studio(canvas:HTMLCanvasElement){
  const coursePickup:PickupTable={
    near:(x,y,z)=>y<.2&&Math.abs(x-pedestal.x)<pedestal.width/2+.66&&
      Math.abs(z-pedestal.z-pedestal.depth/2)<pedestal.depth/2+.83,
    choose:(weapon,_x,_y,z)=>weapon==='katana'?'carbine':weapon==='carbine'?'katana':z<=pedestal.z+pedestal.depth/2?'katana':'carbine',
    prop:(id)=>({...onTable(id),front:id==='katana'}),
  }
  async function actor(kind:Kind){
    const rig=createCharacter(kind)
    const [pack,table]=await Promise.all([bytes(kind+'.bin'),bytes(kind+'.bmm')])
    return {...rig,controller:createController(rig,loadLibrary(rig.skeleton,pack,table),courseWorld,coursePickup)}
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
  const camera:Camera={p:[0,0,0],yaw:0,pitch:0,fov:.52}
  let active=male,cx=0,cy=0,cz=0,shoulder=0,bodyTop=1.82,aimFitSmooth=3.6,boomSmooth=4.8,distSmooth=1

  function reset(kind:Kind,x=0,z=0,yaw=0){
    active=actors[kind]
    active.controller.reset(x,z,yaw)
    cx=x;cy=active.controller.y;cz=z;shoulder=0
    bodyTop=kind==='female'?1.70:1.82
    aimFitSmooth=3.6;boomSmooth=4.8;distSmooth=1
  }
  function step(input:MoveInput){
    const c=active.controller
    c.step(input)
    shoulder+=(Number(c.aiming)-shoulder)*.22
    const headTop=active.model.translations[3*c.pose.skeleton.index('head')+1]+.21
    bodyTop+=(Math.max(1.0,headTop)-bodyTop)*.12
    cx+=(c.x-cx)*.34
    cy+=(c.y-cy)*.24
    cz+=(c.z-cz)*.34
  }
  function render(orbit:{yaw:number,pitch:number,distance?:number},zoom=shoulder,overview=false,profile=false){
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
    const aspect=canvas.clientWidth/Math.max(1,canvas.clientHeight)
    Object.assign(camera,orbit)
    const {front,right}=basis(camera)
    if(overview){
      camera.fov=.78
      const d=Math.max(42,45/aspect)
      camera.p=[-front[0]*d,-front[1]*d,2-front[2]*d]
    }else{
      distSmooth+=((orbit.distance??1)-distSmooth)*.18
      const baseFov=.52,aimFov=.56
      const baseDist=Math.max(4.4,3.4/aspect)*distSmooth
      const aimTargetY=cy+Math.max(.62,bodyTop*.52)
      const target=cy+1.06+(aimTargetY-(cy+1.06))*zoom
      const shift=raycastCamera([cx,target,cz],right,Math.min(.42,.34*aspect)*(.28+.72*zoom))
      const px=cx+right[0]*shift,pz=cz+right[2]*shift

      // Keep head, legs, and both shoes framed during aim with ground clearance underneath.
      const up:[number,number,number]=[
        right[1]*front[2]-right[2]*front[1],
        right[2]*front[0]-right[0]*front[2],
        right[0]*front[1]-right[1]*front[0],
      ]
      const tanV=Math.tan(aimFov/2)
      const tanH=tanV*aspect
      const cyaw=Math.cos(c.yaw),syaw=Math.sin(c.yaw)
      const skel=c.pose.skeleton
      const joints=[
        {idx:skel.index('head'),dy:.24,floor:false},
        {idx:skel.index('leftAnkle'),dy:-.08,floor:true},
        {idx:skel.index('rightAnkle'),dy:-.08,floor:true},
        {idx:skel.index('leftToe'),dy:-.06,floor:true},
        {idx:skel.index('rightToe'),dy:-.06,floor:true},
      ]
      let reqDist=Math.max(3.55,bodyTop/(2*tanV*.82),3.0/aspect)
      for(const j of joints){
        const lx=model.translations[3*j.idx],ly=model.translations[3*j.idx+1],lz=model.translations[3*j.idx+2]
        const wx=c.x+cyaw*lx+syaw*lz
        const wy=j.floor?Math.min(c.y+ly+j.dy,c.y-.05):c.y+ly+j.dy
        const wz=c.z-syaw*lx+cyaw*lz
        const ox=wx-px,oy=wy-target,oz=wz-pz
        const along=ox*front[0]+oy*front[1]+oz*front[2]
        const vert=Math.abs(ox*up[0]+oy*up[1]+oz*up[2])
        const horiz=Math.abs(ox*right[0]+oy*right[1]+oz*right[2])
        reqDist=Math.max(reqDist,vert/(.82*tanV)-along,horiz/(.84*tanH)-along)
      }
      // Expand promptly when pitching or striding wide, relax slowly to avoid footstep zoom pumping.
      aimFitSmooth+=(reqDist-aimFitSmooth)*(reqDist>aimFitSmooth?.30:.06)
      const aimDist=aimFitSmooth*Math.min(1.4,Math.max(.75,distSmooth))
      const range=baseDist+(aimDist-baseDist)*zoom
      const hit=raycastCamera([px,target,pz],[-front[0],-front[1],-front[2]],range)
      // Gentle damped collision pull-in: never hijack pitch or warp FOV into fisheye.
      const desired=Math.max(.85,hit<range?hit-.15:range)
      boomSmooth+=(desired-boomSmooth)*(desired<boomSmooth?.28:.10)
      camera.fov=baseFov+(aimFov-baseFov)*zoom
      camera.p=[px-front[0]*boomSmooth,target-front[1]*boomSmooth,pz-front[2]*boomSmooth]
    }
    objects.length=geometry.length
    objects.push(...moving)
    renderer.draw({profile,camera,objects,moving,scene,lighting,presentation,transientLights})
  }
  return {reset,step,render,renderer,get controller(){return active.controller}}
}
