import type {Camera,Presentation} from './api'
import {basis} from './view'
import presentation from './presentation.wgsl?raw'

export function presentationShader(foreground=false,custom=false,motionVectors=true){
  // Keep the meter's static depth use in sync with its auto-layout bind group.
  const source=foreground?presentation.replaceAll('// @foreground ',''):presentation
  return source.replaceAll(custom?'// @custom ':'// @standard ','')
    .replaceAll(motionVectors?'// @temporal ':'// @direct ','')
}

// Standard 16-sample Halton (2, 3) sequence centered in [-0.5, +0.5] pixels.
function halton(index:number,base:number){
  let f=1,r=0,i=index
  while(i>0){f/=base;r+=f*(i%base);i=Math.floor(i/base)}
  return r
}
const sequence=Array.from({length:16},(_,i)=>[halton(i+1,2)-.5,halton(i+1,3)-.5] as const)

export function screenOcclusion(device:GPUDevice,module:GPUShaderModule,frame:GPUBuffer,format:GPUTextureFormat){
  const pipeline=device.createRenderPipeline({
    label:'Screen-space occlusion and contact shadows',layout:'auto',vertex:{module,entryPoint:'screen'},
    fragment:{module,entryPoint:'screenOcclusion',targets:[{format,blend:{
      color:{srcFactor:'zero',dstFactor:'src'},alpha:{srcFactor:'zero',dstFactor:'one'}
    }}]}
  })
  let previous:GPUTextureView,group:GPUBindGroup
  return (encoder:GPUCommandEncoder,screen:GPUTextureView,depth:GPUTextureView,timestampWrites?:GPURenderPassTimestampWrites)=>{
    if(previous!==depth){
      group=device.createBindGroup({layout:pipeline.getBindGroupLayout(0),entries:[
        {binding:0,resource:{buffer:frame}},{binding:5,resource:depth}
      ]})
      previous=depth
    }
    const pass=encoder.beginRenderPass({timestampWrites,colorAttachments:[{view:screen,loadOp:'load',storeOp:'store'}]})
    pass.setPipeline(pipeline);pass.setBindGroup(0,group);pass.draw(3);pass.end()
  }
}

export function historyState(){
  let oldEye:number[]|undefined
  let oldRight:number[]|undefined
  let oldUp:number[]|undefined
  let oldForward:number[]|undefined
  let oldLens:[number,number]|undefined
  let oldTime=0
  let jitter=[0,0],index=0,stamp=0
  return (camera:Camera,width:number,height:number,settings:Presentation,reset:boolean,currTime:number,reflectionIntensity:number)=>{
    const {front,right,up}=basis(camera)
    const lensY=Math.tan(camera.fov*.5),lensX=lensY*width/height
    const now=performance.now(),dt=stamp?Math.max(0,(now-stamp)/1000):0
    const relocated=!oldEye||reset||dt>.35||Math.hypot(camera.p[0]-oldEye[0],camera.p[1]-oldEye[1],camera.p[2]-oldEye[2])>2.5
    const cut=!oldEye||relocated||Math.abs(oldLens![1]-lensY)>.25||
      oldForward![0]*front[0]+oldForward![1]*front[1]+oldForward![2]*front[2]<.88
    if(cut)index=0
    const [hx,hy]=sequence[index++%sequence.length]
    // Convert pixel offset [-0.5, +0.5] to NDC [-1/w, +1/w].
    const next=settings.temporal?[2*hx/width,2*hy/height]:[0,0]
    const prevEye=cut?[...camera.p]:oldEye!
    const prevRight=cut?[...right]:oldRight!
    const prevUp=cut?[...up]:oldUp!
    const prevForward=cut?[...front]:oldForward!
    const prevLens=cut?[lensX,lensY]:oldLens!
    const prevTime=cut?currTime:oldTime
    const data=[
      settings.fog,settings.clouds,settings.bloom,settings.exposure,
      ...next,...jitter,
      dt,+settings.adaptation,+relocated,+(!cut&&settings.temporal),
      ...prevEye,prevTime,
      ...prevRight,prevLens[0],
      ...prevUp,prevLens[1],
      ...prevForward,reflectionIntensity,
    ]
    oldEye=[...camera.p];oldRight=[...right];oldUp=[...up];oldForward=[...front]
    oldLens=[lensX,lensY];oldTime=currTime;jitter=next;stamp=now
    return data
  }
}

export async function postPipeline(
  device:GPUDevice,
  module:GPUShaderModule,
  frame:GPUBuffer,
  pass:(fragment:string)=>Promise<GPURenderPipeline>,
  getWater:()=>GPUBindGroupEntry[],
  canopy?:GPUTextureView,
  meterDepth=false,
  spots?:{emitters:GPUBindingResource,depth:GPUBindingResource}
){
  const hdr='rgba16float'
  const [meter,temporal,bright,down,output]=await Promise.all([
    device.createComputePipelineAsync({layout:'auto',compute:{module,entryPoint:'meter'}}),
    pass('accumulate'),pass('prefilter'),pass('reduce'),pass('finish')
  ])
  const scatter=canopy?await pass('scatterVolume'):undefined
  const exposure=device.createBuffer({size:4,usage:GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_DST})
  const sampler=device.createSampler({minFilter:'linear',magFilter:'linear'})
  const group=(pipeline:GPURenderPipeline|GPUComputePipeline,resources:Record<number,GPUBindingResource>)=>
    device.createBindGroup({layout:pipeline.getBindGroupLayout(0),entries:Object.entries(resources).map(([slot,resource])=>({binding:Number(slot),resource}))})
  const uniform={buffer:frame}
  const allocated:GPUTexture[]=[]
  let allocatedBytes=4

  function releaseTargets(){
    for(const t of allocated)t.destroy()
    allocated.length=0
    allocatedBytes=4
  }

  function prepare(w:number,h:number,source:GPUTextureView,depth:GPUTextureView,velocity?:GPUTextureView){
    releaseTargets()
    function target(scale:number,placeholder=false){
      const tw=placeholder?1:Math.ceil(w/scale),th=placeholder?1:Math.ceil(h/scale)
      const texture=device.createTexture({format:hdr,size:[tw,th],
        usage:GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.RENDER_ATTACHMENT})
      allocated.push(texture)
      allocatedBytes+=tw*th*8
      return texture.createView()
    }
    function render(encoder:GPUCommandEncoder,pipeline:GPURenderPipeline,bindings:GPUBindGroup,view:GPUTextureView,timestampWrites?:GPURenderPassTimestampWrites){
      const rp=encoder.beginRenderPass({timestampWrites,colorAttachments:[{view,loadOp:'clear',storeOp:'store'}]})
      rp.setPipeline(pipeline);rp.setBindGroup(0,bindings);rp.draw(3);rp.end()
    }
    const water=getWater()
    let volume=target(2,true)
    const history=[target(1),target(1)],glow=[2,4,8,16,32,64].map(scale=>target(scale))
    const depthBinding:Record<number,GPUBindingResource>=meterDepth?{5:depth}:{}
    const meterGroup=group(meter,{0:uniform,4:source,...depthBinding,15:{buffer:exposure}})
    let volumeGroup:GPUBindGroup|undefined,atlas:GPUBindingResource|undefined
    const motionBindings=(i:number):Record<number,GPUBindingResource>=>velocity?{9:history[1-i],33:velocity}:{}
    const bindHistory=()=>history.map((_,i)=>group(temporal,{
      0:uniform,4:source,5:depth,10:sampler,31:volume,
      ...motionBindings(i),
      ...Object.fromEntries(water.map(e=>[e.binding,e.resource]))
    }))
    let temporalGroups=bindHistory()
    const initial=history.map(view=>group(bright,{0:uniform,4:view,10:sampler,16:{buffer:exposure}}))
    const mip=glow.slice(0,-1).map(view=>group(down,{4:view,10:sampler}))
    const outputs=history.map(view=>group(output,{
      0:uniform,4:view,10:sampler,11:glow[0],12:glow[1],13:glow[2],14:glow[3],27:glow[4],28:glow[5],16:{buffer:exposure}
    }))
    let index=0
    let zeroed=false
    return (encoder:GPUCommandEncoder,screen:GPUTextureView,shafts:boolean,bloom:number,adaptation:boolean,end?:GPURenderPassTimestampWrites)=>{
      if(adaptation){
        zeroed=false
        const adapt=encoder.beginComputePass()
        adapt.setPipeline(meter);adapt.setBindGroup(0,meterGroup);adapt.dispatchWorkgroups(1);adapt.end()
      }else if(!zeroed){
        encoder.clearBuffer(exposure)
        zeroed=true
      }
      if(shafts&&scatter&&canopy){
        // Allocate on first use. A resized shadow atlas only changes the volume bindings.
        if(!volumeGroup){
          volume=target(2)
          temporalGroups=bindHistory()
        }
        if(!volumeGroup||atlas!==spots?.depth){
          atlas=spots?.depth
          const bindings:Record<number,GPUBindingResource>={0:uniform,5:depth,30:canopy,3:water.find(e=>e.binding===3)!.resource}
          if(spots&&atlas){
            bindings[22]=spots.emitters
            bindings[24]=atlas
          }
          volumeGroup=group(scatter,bindings)
        }
        render(encoder,scatter,volumeGroup,volume)
      }
      render(encoder,temporal,temporalGroups[index],history[index])
      if(bloom>0){
        render(encoder,bright,initial[index],glow[0])
        for(let i=1;i<glow.length;i++)render(encoder,down,mip[i-1],glow[i])
      }
      render(encoder,output,outputs[index],screen,end)
      index=1-index
    }
  }
  return {
    prepare,
    get bytes(){return allocatedBytes},
    dispose(){releaseTargets();exposure.destroy()}
  }
}
