import type {Clip,Skeleton} from '@bungine/renderer/animation'
import {loadMotionDatabase} from '@bungine/renderer/animation/matching'
import {loadClipPack} from '@bungine/renderer/animation/clips'

export const gaits=['idle','walk','run','sprint'] as const
export const families=[...gaits,'arc','turn','start','transition','stop','cut','pivot','traversal','slope','combat','strafe'] as const

type Provenance={sourceSha256:string,model:string,profile:string}
export type Take={
  clip:Clip,loop:boolean,family:typeof families[number],gait:typeof gaits[number],lead:1|-1
  /** Signed yaw in radians, mean ground speed in m/s, playback offset in seconds. */
  angle:number,speed:number,offset:number,grade?:number,provenance?:Provenance
}

function validTrace(value:unknown):value is Provenance{
  return !!value&&typeof value==='object'&&'sourceSha256' in value&&typeof value.sourceSha256==='string'&&
    /^[0-9a-f]{64}$/.test(value.sourceSha256)&&'model' in value&&typeof value.model==='string'&&!!value.model&&
    'profile' in value&&typeof value.profile==='string'&&!!value.profile
}

export function loadTakes(skeleton:Skeleton,pack:Uint8Array):Take[]{
  return loadClipPack(pack,skeleton).map(({clip,metadata})=>{
    const {loop,lead,offset,angle,speed,grade,provenance}=metadata??{}
    const family=families.find(name=>name===metadata?.family)
    const gait=gaits.find(name=>name===metadata?.gait)
    const steady=gaits.some(name=>name===family)
    const cyclic=family==='arc'||family==='slope'||family==='strafe'||steady
    if(family==='slope'&&(typeof grade!=='number'||!Number.isFinite(grade)))throw Error('Missing slope grade')
    if(!family||!gait||loop!==cyclic||(lead!==1&&lead!==-1)||
       (steady&&family!==gait)||(family!=='traversal'&&family!=='combat'&&(family==='idle'||family==='turn')!==(gait==='idle'))||
       typeof offset!=='number'||!Number.isFinite(offset)||offset<0||offset>clip.duration||
       typeof angle!=='number'||!Number.isFinite(angle)||typeof speed!=='number'||!Number.isFinite(speed)||speed<0||
       (provenance!==undefined&&!validTrace(provenance)))
      throw Error('Invalid locomotion metadata for '+clip.name)
    return {clip,family,gait,loop,lead,offset,angle,speed,grade:typeof grade==='number'?grade:undefined,provenance}
  })
}

export function loadLibrary(skeleton:Skeleton,pack:Uint8Array,table:Uint8Array){
  const takes=loadTakes(skeleton,pack)
  const db=loadMotionDatabase(table,skeleton,takes.map(t=>t.clip),{indexed:true})
  return {takes,db}
}
