import {
  assetBytes,decodeBakedLighting,defaultPresentation,createRenderer,validateLights,registerMeshes,
  weathering,waterStains,sandDeposits,
  type Camera,type Draw,type GraphicsSettings,type MaterialEntry,type MeshSource,type Quat,type V
} from '@bungine/renderer'
import {gallery,surfaceDisplay} from './gallery.ts'

// The luminous wall strips and halo are solid casters even when glowing.
const fixed={mobility:'static',deformation:'rigid',castShadow:true} as const

function displayMaterials(enabled:boolean):MaterialEntry[]{
  const maps=import.meta.env.BASE_URL+'nature/materials/'
  const effects=(seed:number)=>enabled?[
    {id:weathering.id,params:[.78,1,seed,0]},
    {id:waterStains.id,params:[.72,1.22,seed,0]},
    {id:sandDeposits.id,params:[.9,1,seed,0]}
  ] as const:undefined
  return [
    {id:'concrete-wall-006',maps:maps+'concrete-wall-006',metres:2.5,
      calibration:{gain:[2.12,2.5,3.14],roughness:1,normal:1}},
    {id:'exposed-aggregate',maps:maps+'river-gravel',metres:1.35,
      calibration:{gain:[.82,.89,1.04],roughness:1,normal:1.32}},
    {id:'cast',base:'concrete-wall-006',effects:effects(0)},
    {id:'stone',base:'exposed-aggregate',effects:effects(1)}
  ]
}

// Sweep a circular tube in the XY plane. Duplicate the seams for continuous UVs.
function ring(id:string,radius:number,tube:number):MeshSource{
  const positions:number[]=[],normals:number[]=[],uvs:number[]=[],indices:number[]=[]
  const segments=128,sides=32
  for(let i=0;i<=segments;i++){
    const a=i*2*Math.PI/segments,x=Math.cos(a),y=Math.sin(a)
    for(let j=0;j<=sides;j++){
      const b=j*2*Math.PI/sides,r=Math.cos(b),z=Math.sin(b)
      positions.push(x*(radius+tube*r),y*(radius+tube*r),tube*z)
      normals.push(x*r,y*r,z)
      uvs.push(i/segments,j/sides)
      if(i&&j){
        const k=i*(sides+1)+j
        indices.push(k-sides-2,k-1,k,k-sides-2,k,k-sides-1)
      }
    }
  }
  return {...fixed,id,positions,indices,normals,uvs,detail:'full'}
}

function quatMul(a:Quat,b:Quat):Quat{
  return [
    a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],
    a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],
    a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],
    a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]
  ]
}
function axisQuat(axis:V,angle:number):Quat{
  const s=Math.sin(angle*.5)
  return [axis[0]*s,axis[1]*s,axis[2]*s,Math.cos(angle*.5)]
}

async function loadBake(file:string){
  const response=await fetch(import.meta.env.BASE_URL+'lighting/'+file)
  if(!response.ok||response.headers.get('content-type')?.includes('text/html'))
    throw Error('Missing scene asset lighting/'+file)
  return decodeBakedLighting(await assetBytes(response))
}

export async function load(id:'lighting',variant:string){
  const baked=variant==='baked',effects=variant==='effects',display=effects||variant==='bare'
  const bakedLighting=baked?await loadBake('lab.bgl'):variant==='ao'?await loadBake('ao.bgl'):undefined
  const cameras:Camera[]=display?[
    {p:[1.85,2.12,7.92],yaw:-.326,pitch:-.338,fov:.73},
    {p:[-.98,1.25,6.28],yaw:.52,pitch:-.2,fov:.72},
    {p:[2.1,2.4,6.3],yaw:-.47,pitch:-.81,fov:.78}
  ]:[
    {p:[0,1.55,10],yaw:0,pitch:.13,fov:.92},
    {p:[-5.7,1.15,5.2],yaw:.83,pitch:.17,fov:.99},
    {p:[4.6,6.5,6.8],yaw:-.59,pitch:-.48,fov:.98}
  ]
  const {staticGeometry,strips,rings,shuttle}=gallery(baked)
  const meshes=registerMeshes(rings.map(({draw,radius,tube})=>ring(draw.id,radius,tube)))
  const [outerRing,innerSteel,innerHalo]=rings.map(({draw})=>({...draw,mesh:draw.id}))

  const lamps=validateLights([...strips.map(l=>({...l,mobility:'static' as const})),
    {id:'key',kind:'spot',mobility:'stationary',p:[0,7.58,3],direction:[0,-4.58,-3],inner:20,outer:32,
    color:'#fff0db',intensity:80,range:13,scattering:.2,shadow:true}])
  const sun={direction:display?319:287,elevation:56,intensity:1,fill:.48}
  const presentation={...defaultPresentation,adaptation:false,fitShadows:true}

  async function create(
    canvas:HTMLCanvasElement,
    {graphics,temporal}:{graphics:Partial<GraphicsSettings>,temporal:boolean}
  ){
    const renderer=await createRenderer({
      canvas,graphics,meshes,bakedLighting,validatePlacements:true,
      materials:display?displayMaterials(effects):undefined,
      surfaceEffects:effects?[weathering,waterStains,sandDeposits]:undefined
    })
    const blocks=display?surfaceDisplay(renderer.material('cast'),renderer.material('stone')):[]
    const staticBase:Draw[]=[...staticGeometry,...blocks].map(d=>({...fixed,...d}))
    staticBase.push(outerRing)
    const staticAll=[...staticBase,innerSteel,innerHalo]
    const staticScene={geometry:staticAll}
    const motionScene={geometry:staticBase}
    renderer.setReflectionLayout({signature:id,portals:[],probes:[
      {space:id,p:[0,3,0],min:[-8,0,-12],max:[8,8,12],outdoor:false}
    ]})
    function draw(camera:Camera,timeSec=0,motion=false){
      if(!motion){
        renderer.draw({camera,objects:staticAll,lighting:sun,profile:true,scene:staticScene,presentation:{...presentation,temporal},lights:lamps})
        return
      }
      // Exercise per-object temporal motion vectors and dynamic shadows:
      // inner steel ring & luminous halo spin on the gimbal pins while an
      // orbital brass shuttle glides across the floor in front of the louvers.
      const spin=quatMul(axisQuat([0,1,0],.76+timeSec*1.1),axisQuat([1,0,0],Math.sin(timeSec*.85)*.35))
      const moving:Draw[]=[
        {...innerSteel,mobility:'dynamic',yaw:undefined,rotation:spin},
        {...innerHalo,mobility:'dynamic',yaw:undefined,rotation:spin},
        {...shuttle(timeSec,display ? .8 : undefined),mobility:'dynamic',deformation:'rigid',castShadow:true}
      ]
      renderer.draw({
        camera,
        objects:[...staticBase,...moving],
        moving,
        lighting:sun,
        profile:true,
        scene:motionScene,
        presentation:{...presentation,temporal},
        lights:lamps
      })
    }
    return {draw,renderer}
  }
  return {cameras,create}
}
