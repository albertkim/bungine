import {snapshotEffects,type SurfaceEffect} from './surfaceEffects.ts'
import {validateMaterials,type Material} from './materials.ts'

export type MaterialHandle=Readonly<{slot:number,generation:number,owner:symbol}>
export type MaterialInstance=Readonly<{
  id:string
  /** ID of a material definition in this registry. */
  base:string
  /** Replaces inherited effects. Supply [] to clear the stack. */
  effects?:readonly SurfaceEffect[]
  colorScale?:readonly [number,number,number]
  roughnessOffset?:number
}>
export type MaterialEntry=Material|MaterialInstance

function snapshotInstance(entry:MaterialInstance):MaterialInstance{
  const {id,base,colorScale,roughnessOffset}=entry
  if('maps' in entry)throw Error('Material instance cannot define maps on '+id)
  if(colorScale!==undefined&&(colorScale.length!==3||![...colorScale].every(v=>Number.isFinite(v)&&v>=0)))
    throw Error('Invalid color scale on '+id)
  if(roughnessOffset!==undefined&&!Number.isFinite(roughnessOffset))throw Error('Invalid roughness offset on '+id)
  return Object.freeze({id,base,effects:snapshotEffects(entry.effects,id),colorScale:colorScale&&Object.freeze([...colorScale] as const),roughnessOffset})
}

/** A snapshot separates stable handle slots, input order and shared GPU texture layers. */
export class MaterialRegistry{
  readonly materials:readonly Material[]
  readonly instances:readonly (MaterialInstance|undefined)[]
  readonly textures:readonly Material[]
  readonly layers:readonly number[]
  readonly textureKey:string
  readonly parameterKey:string
  readonly #order:readonly string[]
  readonly #handles=new Map<string,MaterialHandle>()
  readonly #slots=new Map<number,{index:number,generation:number}>()
  readonly #allocator:{owner:symbol,generation:number}

  constructor(entries:readonly MaterialEntry[],previous?:MaterialRegistry){
    const bases=new Map<string,Material>()
    for(const entry of entries)if(!('base' in entry))bases.set(entry.id,entry)
    this.instances=Object.freeze(entries.map(entry=>'base' in entry?snapshotInstance(entry):undefined))
    this.materials=validateMaterials(entries.map(entry=>{
      if(!('base' in entry))return entry
      const base=bases.get(entry.base)
      if(!base)throw Error('Unknown base material '+entry.base+' on '+entry.id)
      return {...base,id:entry.id,effects:entry.effects??base.effects}
    }))

    const unique=new Map<string,Material>()
    const keys=this.materials.map(m=>{
      const key=JSON.stringify([m.maps,m.textureRevision??0,m.alphaCutoff,m.fineMaps??false,m.detailMetres])
      if(!unique.has(key))unique.set(key,m)
      return key
    })
    // Preserve the original layer order for custom shaders when only input order changes.
    this.textureKey=JSON.stringify([...unique.keys()].sort())
    const order=previous?.textureKey===this.textureKey?previous.#order:[...unique.keys()]
    this.#order=order
    const layers=new Map(order.map((key,i)=>[key,i]))
    this.textures=Object.freeze(order.map(key=>unique.get(key)!))
    this.layers=Object.freeze(keys.map(key=>layers.get(key)!))
    this.parameterKey=JSON.stringify([this.materials,this.instances],[
      'id','base','maps','textureRevision','metres','fineMaps','fineMapPriority','detailMetres','stochastic','macro',
      'detailNormal','worldRepeat','alphaCutoff','foliage','response','bladeResponse','calibration',
      'transmission','twoSided','reflectivity','minRoughness','gain','normal','roughness','ground',
      'effects','params','moss','dry','ripples','colorScale','roughnessOffset'
    ])

    // Reserve surviving slots first. Even sibling snapshots must issue distinct generations.
    this.#allocator=previous?previous.#allocator:{owner:Symbol(),generation:0}
    if(previous)this.materials.forEach(({id},i)=>{
      const handle=previous.#handles.get(id)
      if(handle){
        this.#handles.set(id,handle)
        this.#slots.set(handle.slot,{index:i,generation:handle.generation})
      }
    })
    let slot=0
    this.materials.forEach(({id},i)=>{
      if(this.#handles.has(id))return
      while(this.#slots.has(slot))slot++
      const generation=++this.#allocator.generation
      this.#handles.set(id,Object.freeze({slot,generation,owner:this.#allocator.owner}))
      this.#slots.set(slot,{index:i,generation})
    })
    Object.freeze(this)
  }

  next(entries:readonly MaterialEntry[]){
    return new MaterialRegistry(entries,this)
  }

  handle(id:string):MaterialHandle{
    const handle=this.#handles.get(id)
    if(!handle)throw Error('Unknown material ID '+id)
    return handle
  }

  resolve(ref:number|MaterialHandle):number{
    if(typeof ref==='number'){
      if(!Number.isInteger(ref)||ref<0||ref>=this.materials.length)throw Error('Invalid material index '+ref)
      return ref
    }
    if(ref.owner!==this.#allocator.owner)throw Error('Material handle belongs to another renderer')
    const slot=this.#slots.get(ref.slot)
    if(!slot||slot.generation!==ref.generation)throw Error('Stale material handle')
    return slot.index
  }
}
