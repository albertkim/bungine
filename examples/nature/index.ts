import {
  assetBytes,createRenderer,openMeshes,createTerrain,frustum,createSceneIndex,meshDeformation,
  defaultPresentation,daylightAir,type Camera,type Draw,type GraphicsSettings,
  type Lighting,type LocalLight,type Material,type MaterialHandle,type Mesh,type Descriptor,
  type Presentation,type SurfaceRef,type TerrainSource,type Blend,type V
} from '@bungine/renderer'
import {meadowAtmosphere,meadowSurfaceShader} from './meadow'

type Finish={id:string,tint:number,roughness:number}
type PaletteEntry=Omit<Material,'alphaCutoff'>&{
  maskCutoff?:number
  mean:string,warm:string,cool:string,roughnessRange:number
}
type ManifestBox={
  id:string,space:string,p:V,s:V,kind:string,color:string,
  finish?:Finish,mesh?:string,yaw?:number,collisionOnly?:boolean
}
type ManifestSpace={id:string,scenic?:boolean}
type SceneManifest={
  boxes:ManifestBox[],spaces:ManifestSpace[],spawn:V
  lighting?:Lighting,presentation?:Presentation,lights?:LocalLight[]
  packs:{path:string,descriptors:Descriptor[]}[],palette:PaletteEntry[],cameras:Camera[]
  grid:Omit<TerrainSource,'height'|'weights'>,meadow:boolean,blend:Blend,water?:{level:number},layers:string[]
  cover:{prototype:ManifestBox,bands?:[number,number,number]}
}

const base=import.meta.env.BASE_URL+'nature'
const tileSpan=4

async function read(file:string){
  const response=await fetch(base+'/'+file)
  if(!response.ok||response.headers.get('content-type')?.includes('text/html'))
    throw Error('Missing scene asset '+file)
  return assetBytes(response)
}

function loadTerrain({grid,meadow}:SceneManifest,data:ArrayBuffer){
  const count=grid.columns*grid.rows
  const heights=new Float32Array(data,0,count)
  const weights=new Uint8Array(data,4*count,4*count)
  let i=0,k=0
  const field=createTerrain({...grid,height:()=>heights[i++],weights:()=>[weights[k++],weights[k++],weights[k++],weights[k++]]})
  field.contactShade=new Float32Array(data,8*count,count)
  if(meadow)field.coverShade=new Float32Array(data,12*count,count)
  return field
}

function rgbChannel(hex:string,i:number){return parseInt(hex.slice(1+2*i,3+2*i),16)}

function toDraw(box:ManifestBox,palette:readonly PaletteEntry[],materialIndex:Map<string,number>,handles:MaterialHandle[]):Draw{
  const draw:Draw={id:box.id,p:box.p,s:box.s,color:box.color,mesh:box.mesh,yaw:box.yaw}
  if(box.finish){
    const idx=materialIndex.get(box.finish.id)
    if(idx===undefined)throw Error('Unknown material '+box.finish.id)
    const m=palette[idx]
    const tint=box.finish.tint<0?m.cool:m.warm
    const scale:[number,number,number]=[0,1,2].map(i=>1+Math.abs(box.finish!.tint)*(rgbChannel(tint,i)/255-1)) as [number,number,number]
    draw.color='#'+scale.map((s,i)=>Math.round(rgbChannel(m.mean,i)*s).toString(16).padStart(2,'0')).join('')
    const surface:SurfaceRef={
      material:handles[idx],
      colorScale:scale,
      roughnessOffset:m.roughnessRange*box.finish.roughness,
      repeat:m.worldRepeat??m.metres??1,
      metricUV:m.worldRepeat!==undefined,
      alphaCutoff:m.maskCutoff
    }
    draw.surface=surface
  }
  return draw
}

function createCoverStreamer(
  tiles:Map<string,ManifestBox[]>,
  bands:[number,number,number]|undefined,
  convert:(boxes:ManifestBox[])=>Draw[]
){
  const cache=new Map<string,Draw[]>()
  const radius=bands?.[2]??16
  const ring=Math.ceil(radius/tileSpan),keep=ring+2
  return (out:Draw[],camera:Camera,aspect:number)=>{
    const [x,y,z]=camera.p,visible=frustum(camera,aspect,.25)
    const cx=Math.floor(x/tileSpan),cz=Math.floor(z/tileSpan)
    for(let j=cz-ring;j<=cz+ring;j++)for(let i=cx-ring;i<=cx+ring;i++){
      const tx=(i+.5)*tileSpan,tz=(j+.5)*tileSpan
      if((tx-x)**2+(tz-z)**2>(radius+3)**2||!visible({p:[tx,y,tz],s:[6,34,6]}))continue
      const key=i+','+j
      let draws=cache.get(key)
      if(!draws){
        const raw=tiles.get(key)
        if(!raw)continue
        draws=convert(raw)
        cache.set(key,draws)
      }
      for(const d of draws){
        const dist2=(d.p[0]-x)**2+(d.p[1]-y)**2+(d.p[2]-z)**2
        if(dist2>=radius*radius||!visible(d))continue
        const dist=Math.sqrt(dist2)
        if(bands){
          const range=dist*(.93+.14*Math.abs((d.yaw??0)%1))
          d.lod=range<bands[0]?0:range<bands[1]?1:2
        }
        const fade=Math.max(0,1-(radius-dist)/(bands?radius*.33:6))
        if(!fade)out.push(d)
        else out.push({...d,p:[d.p[0],d.p[1]-fade*fade*d.s[1],d.p[2]]})
      }
    }
    if(cache.size>(2*keep+2)**2)for(const k of cache.keys()){
      const [i,j]=k.split(',').map(Number)
      if(Math.abs(i-cx)>keep||Math.abs(j-cz)>keep)cache.delete(k)
    }
  }
}

export async function load(id:'grasslands'|'redwood'){
  const [manifest,roots,grid]=await Promise.all([read(id+'.json'),read(id+'.cover'),read(id+'.terrain')])
  const decoder=new TextDecoder()
  const scene:SceneManifest=JSON.parse(decoder.decode(manifest))
  const tiles=new Map<string,ManifestBox[]>(JSON.parse(decoder.decode(roots)))
  const {boxes,spaces,spawn,cover,meadow,water,blend,cameras}=scene

  const materials:Material[]=scene.palette.map(m=>({
    id:m.id,
    maps:base+m.maps,
    metres:m.metres,
    fineMaps:m.fineMaps,
    detailMetres:m.detailMetres,
    stochastic:m.stochastic,
    macro:m.macro,
    detailNormal:m.detailNormal,
    worldRepeat:m.worldRepeat,
    alphaCutoff:m.maskCutoff,
    foliage:m.foliage,
    response:m.response,
    bladeResponse:m.bladeResponse,
    calibration:m.calibration,
    ground:m.ground,
  }))
  const materialIndex=new Map(materials.map((m,i)=>[m.id,i]))
  const layers=scene.layers.map(name=>{
    const idx=materialIndex.get(name)
    if(idx===undefined)throw Error('Unknown terrain layer '+name)
    return materials[idx]
  })
  const mossLayer=scene.layers.indexOf('forest-moss')
  const field=loadTerrain(scene,grid)
  const terrainMeshId='terrain:'+field.mesh.id
  const meshes:Record<string,Mesh>={[terrainMeshId]:field.mesh}
  const packs=await Promise.all(scene.packs.map(p=>openMeshes(base+p.path,p.descriptors)))
  Object.assign(meshes,...packs)
  for(const mesh of Object.values(meshes)){
    mesh.mobility='static'
    mesh.deformation=meshDeformation(mesh)
    mesh.castShadow=true
  }

  const ground:Draw={id:terrainMeshId,mesh:terrainMeshId,p:field.mesh.center,s:field.mesh.size,color:scene.palette[materialIndex.get(scene.layers[0])!].mean,terrain:'ground'}
  const scenicSpaces=new Set(spaces.filter(s=>s.scenic).map(s=>s.id))
  const visibleBoxes=boxes.filter(b=>!b.collisionOnly)
  const origin:V=[spawn[0],spawn[1]+1.64,spawn[2]]

  async function create(
    canvas:HTMLCanvasElement,
    {graphics,temporal}:{graphics:Partial<GraphicsSettings>,temporal:boolean}
  ){
    const renderer=await createRenderer({
      canvas,
      graphics,
      materials,
      meshes,
      validatePlacements:true,
      atmosphere:meadow?meadowAtmosphere:daylightAir,
      surfaceShader:meadow?meadowSurfaceShader:undefined,
      terrain:{field,layers,water,contact:mossLayer>=0?{layer:mossLayer}:undefined}
    })
    const handles=materials.map(m=>renderer.material(m.id))
    const allDraws=visibleBoxes.map(b=>toDraw(b,scene.palette,materialIndex,handles))
    const scenicDraws:Draw[]=[],playDraws:Draw[]=[]
    visibleBoxes.forEach((b,i)=>{(scenicSpaces.has(b.space)?scenicDraws:playDraws).push(allDraws[i])})

    const index=createSceneIndex(allDraws,{meshes})
    const lightingScene={geometry:[...playDraws,ground],scenery:scenicDraws,blockers:[] as Draw[]}
    const streamCover=createCoverStreamer(tiles,cover.bands,list=>list.map(b=>{
      const draw=toDraw(b,scene.palette,materialIndex,handles)
      draw.castShadow=false
      return draw
    }))
    renderer.updateTerrain(field,blend)
    function draw(camera:Camera,timeSec=0,motion=false){
      const activeCam=motion?{
        ...camera,
        p:[camera.p[0]+Math.sin(timeSec*.7)*.45,camera.p[1],camera.p[2]+Math.cos(timeSec*.7)*.25] as V,
        yaw:camera.yaw+Math.sin(timeSec*.5)*.08
      }:camera
      const aspect=canvas.clientWidth/canvas.clientHeight
      const draws=index.collect(activeCam,aspect,1080)
      streamCover(draws,activeCam,aspect)
      if(frustum(activeCam,aspect,.1)(ground))draws.push(ground)
      renderer.draw({
        camera:activeCam,
        objects:draws,
        lighting:scene.lighting,
        profile:true,
        scene:lightingScene,
        presentation:{...defaultPresentation,...scene.presentation,temporal},
        lights:scene.lights,
        origin
      })
    }
    return {draw,renderer}
  }
  return {cameras,create}
}
