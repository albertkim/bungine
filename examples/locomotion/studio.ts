import {registerMeshes,type TransientLight,assetBytes,basis,createRenderer,daylightAir,defaultPresentation,type Camera,type Draw} from '@bungine/renderer'
import {inHand,onTable,placeProp,propDraw,propSource,weapons} from './props.ts'
import {createCharacter} from './character.ts'
import {createController,type MoveInput} from './controller.ts'
import {geometry,raycastCamera} from './course.ts'
import {loadLibrary} from './library.ts'
import type {Kind} from './rig.ts'

const laneWidth=.84

// One-metre cells, crosshairs and 10 cm subdivisions. Fade fine ink into the sweep.
const surfaceShader=`
fn bungineSurface(m:SurfaceInput, ctx:SurfaceContext)->SurfaceInput {
  var p=ctx.position.xz;
  let aa=vec2f(ctx.distance*frame.eye.w*2.2);
  var result=m;
  if((ctx.tag==1. || ctx.tag==2.) && ctx.normal.y>.6){
    // A tracking view places two copies of the performance beside each
    // other. Remove that display offset from the floor coordinates too.
    let across=dot(p-frame.eye.xz,frame.right.xz);
    let paired=ctx.tag==2.;
    if(paired){p-=sign(across)*${laneWidth}*frame.right.xz;}
    let cell=abs(fract(p+.5)-.5);
    let ticks=abs(fract(p*10.+.5)-.5)*.1;
    let thin=1.-smoothstep(vec2f(.001),aa+.001,cell);
    let crosshair=1.-smoothstep(vec2f(.003),aa+.003,cell);
    let sub=1.-smoothstep(vec2f(.001),aa+.001,ticks);
    let crossInk=max(crosshair.x*step(cell.y,.055),crosshair.y*step(cell.x,.055));
    let tickInk=max(sub.x*step(cell.y,.022),sub.y*step(cell.x,.022));
    let near=1.-smoothstep(9.,21.,ctx.distance);
    let fade=max(near,.40*(1.-smoothstep(18.,24.,length(p))))*select(1.,smoothstep(.0,.14,abs(across)),paired);
    let ink=max(.34*max(thin.x,thin.y),max(.7*crossInk,.4*tickInk));
    result.color=mix(m.color,vec3f(.052,.105,.16),ink*fade);
    // Four-metre survey lines. Offset paired stripes point toward positive Z.
    let block=fract(p*.25+.5)*4.-2.;
    let major=1.-smoothstep(vec2f(.009),aa+.009,abs(block));
    let dash=1.-smoothstep(.16,.16+aa.x,abs(fract(p.x+.5)-.5));
    let pair=1.-smoothstep(.018,.018+aa.y,abs(abs(block.y-.1)-.04));
    result.color=mix(result.color,vec3f(.038,.094,.164),.46*max(major.x,major.y)*fade);
    result.color=mix(result.color,vec3f(.018,.165,.338),.78*pair*dash*near*fade);
    // Keep the calibration square registered to the world in both lanes.
    let edge=abs(ctx.position.xz);
    let line=1.-smoothstep(.035,.035+aa.x,abs(max(edge.x,edge.y)-9.));
    let corners=smoothstep(8.1,8.2,min(edge.x,edge.y));
    result.color=mix(result.color,vec3f(.016,.12,.23),line*(.42+.55*corners));
    result.specScale=.12;
  }
  return result;
}`

async function bytes(file:string){
  const response=await fetch(import.meta.env.BASE_URL+'locomotion/'+file)
  if(!response.ok||response.headers.get('content-type')?.includes('text/html'))throw Error('Missing '+file)
  return new Uint8Array(await assetBytes(response))
}

export type Mode=Kind|'demo'
export const views={
  shoulder:{yaw:Math.PI,pitch:0},
  audience:{yaw:-.81,pitch:-.22},
  side:{yaw:-Math.PI/2,pitch:-.235},
  front:{yaw:0,pitch:-.235},
  rear:{yaw:Math.PI,pitch:-.235},
  overview:{yaw:Math.PI-.46,pitch:-.91}
}

export async function studio(canvas:HTMLCanvasElement){
  const actors=await Promise.all((['male','female'] as const).map(async kind=>{
    const rig=createCharacter(kind)
    const {skeleton,mesh,draw,update,model}=rig
    const [pack,table]=await Promise.all([bytes(kind+'.bin'),bytes(kind+'.bmm')])
    const library=loadLibrary(skeleton,pack,table)
    return {kind,mesh,draw,update,model,controller:createController(rig,library)}
  }))
  const props=registerMeshes(weapons.map(propSource))
  const draws=weapons.map(id=>propDraw(props[id]))
  const meshes={...props,...Object.fromEntries(actors.map(({mesh})=>[mesh.id,mesh]))}
  const transientLights:TransientLight[]=[]
  const renderer=await createRenderer({
    canvas,meshes,surfaceShader,validatePlacements:true,
    graphics:{resolution:'native',dynamicResolution:false,volumetrics:false,reflectionIntensity:0,ssao:true,contact:true},
    atmosphere:{...daylightAir,skyStyle:{zenith:[.58,.69,.79],horizon:[.79,.85,.91],sunDisc:0,sunHalo:[0,0,0]}}
  })
  const floor:Draw={id:'track',p:[0,-.05,0],s:[240,.1,240],color:'#9ebad9',roughness:1,tag:1,
    mobility:'movable',deformation:'rigid',castShadow:false}
  const moving=[floor],scene={geometry},objects=[...geometry]
  const presentation={...defaultPresentation,adaptation:false,temporal:false,bloom:0,clouds:0,fog:0}
  const lighting={direction:312,elevation:62,intensity:.92,fill:1.07}
  const camera:Camera={p:[0,0,0],yaw:0,pitch:0,fov:.39}

  // Track on the simulation clock, so scrubbing and capture produce exactly
  // the same camera as interactive playback at any presentation rate.
  let cx=0,cy=0,cz=0,heading=0,shoulder=0
  function reset(x=0,z=0,yaw=0){
    for(const actor of actors)actor.controller.reset(x,z,yaw)
    cx=x;cy=actors[0].controller.y;cz=z;heading=yaw;shoulder=0
  }
  function setResponsiveness(value:number){
    for(const actor of actors)actor.controller.responsiveness=value
  }
  function step(mode:Mode,input:MoveInput){
    const driver=actors[mode==='female'?1:0].controller
    const decision=driver.step(input)
    if(mode==='demo')actors[1].controller.step(input,decision)
    shoulder+=(Number(driver.aiming)-shoulder)*.24
    cx+=(driver.x-cx)*.34
    cy+=(driver.y-cy)*.24
    cz+=(driver.z-cz)*.34
    heading+=(driver.yaw-heading)*.09
  }

  function render(mode:Mode,view:keyof typeof views,orbit?:typeof views.audience){
    const {controller:driver,model}=actors[mode==='female'?1:0]
    const zoom=mode==='demo'||(!orbit&&view!=='shoulder')?0:shoulder
    const overview=view==='overview'&&zoom<.001
    const follow=!overview&&view!=='audience'&&(mode==='demo'||!orbit)
    camera.yaw=(orbit?.yaw??views[view].yaw)-(follow?heading:0)
    camera.pitch=orbit?.pitch??views[view].pitch
    if(view==='shoulder'){
      camera.yaw=Math.PI-driver.aimYaw
      camera.pitch=driver.pitch
    }
    floor.tag=mode==='demo'&&follow?2:1
    const {front,right,up}=basis(camera)
    // Keep fixed world lanes for the audience and parallel tracks for follow views.
    const lane=follow?camera.yaw:views.audience.yaw
    moving.length=1
    for(const {kind,controller,draw,update} of actors){
      if(mode!=='demo'&&kind!==mode)continue
      const {x,y,z,yaw,pose}=controller
      const offset=mode==='demo'?(kind==='male'?-laneWidth:laneWidth):0
      update(pose)
      draw.p=[x+offset*Math.cos(lane),y,z+offset*Math.sin(lane)]
      draw.yaw=-yaw // Draw uses clockwise yaw, animation rotates around +Y.
      moving.push(draw)
    }
    const a=moving[1].p,b=moving[moving.length-1].p
    transientLights.length=0
    for(const [i,id] of weapons.entries()){
      const draw=draws[i]
      if(driver.weapon===id){
        const socket=inHand(model,id)
        const p=placeProp(draw,props[id],socket,a,driver.yaw)
        if(driver.flash)transientLights.push({kind:'point',p,color:'#ffb756',range:2.3,intensity:driver.flash*5})
      }else placeProp(draw,props[id],onTable(id))
      moving.push(draw)
    }
    floor.p=[Math.round(cx),-.05,Math.round(cz)]
    const span=(axis:number[])=>Math.abs((b[0]-a[0])*axis[0]+(b[2]-a[2])*axis[2])
    const aspect=canvas.clientWidth/canvas.clientHeight
    const height=Math.max(2.7+span(up),(2.12+span(right))/aspect)
    const distance=height/(2*Math.tan(.39/2))+span(front)/2
    if(overview){
      camera.fov=.72
      const d=Math.max(43,48/aspect)
      camera.p=[-front[0]*d,-front[1]*d,2-front[2]*d]
    }else{
      const target=cy+.92+.68*zoom
      const range=distance+(Math.max(1.34,1.24/aspect)-distance)*zoom
      // Trace the shoulder offset too, so hugging a wall cannot put the
      // origin of the main camera ray on the far side of it.
      const shift=zoom?raycastCamera([cx,target,cz],right,Math.min(.435,.39*aspect)*zoom):0
      const px=cx+right[0]*shift,pz=cz+right[2]*shift
      let direction=front
      let boom=raycastCamera([px,target,pz],[-front[0],-front[1],-front[2]],range)
      // Lift over a wall when shortening the boom alone would crop the actor.
      if(boom<1.8-zoom*.95){
        camera.pitch=Math.min(camera.pitch,-Math.atan2(1.1,Math.max(.01,boom*Math.cos(camera.pitch))))
        direction=basis(camera).front
        boom=raycastCamera([px,target,pz],[-direction[0],-direction[1],-direction[2]],range)
      }
      camera.fov=Math.min(1.5,2*Math.atan(height/(2*Math.max(.01,boom-span(front)/2))))
      camera.fov+=(.78-camera.fov)*zoom
      camera.p=[px-direction[0]*boom,target-direction[1]*boom,pz-direction[2]*boom]
    }
    objects.length=geometry.length
    objects.push(...moving)
    renderer.draw({camera,objects,moving,scene,lighting,presentation,transientLights})
  }
  return {actors,render,step,reset,setResponsiveness,get heading(){return heading}}
}
