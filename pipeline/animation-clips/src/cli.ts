import {mkdirSync,writeFileSync} from 'node:fs'
import {dirname,resolve} from 'node:path'
import {pathToFileURL} from 'node:url'
import {analyzeClip} from '../../../runtime/animation/src/diagnostics.ts'
import {loadClipPack} from '../../../runtime/animation/src/clips.ts'
import type {Skeleton} from '../../../runtime/animation/src/core.ts'
import {buildClipPack,readGltfClips,type ClipEntry,type ClipPackOptions} from './index.ts'

type Recipe={
  skeleton:Skeleton
  entries:readonly ClipEntry[]
  pack?:ClipPackOptions
  diagnostics?:Parameters<typeof analyzeClip>[2]
}

const [input,output,rate,...extra]=process.argv.slice(2)
const gltf=/\.gl(tf|b)$/i.test(input)
if(!input||(!gltf&&!/\.(ts|mjs)$/.test(input))||!output?.endsWith('.bin')||extra.length||(!gltf&&rate!==undefined))
  throw Error('Usage: node pipeline/animation-clips/src/cli.ts input.gltf|input.glb|recipe.ts output.bin [gltfRate]')

async function read():Promise<Recipe>{
  if(!gltf)return (await import(pathToFileURL(resolve(input)).href)).default
  const fps=rate===undefined?60:Number(rate)
  const {skeleton,clips}=await readGltfClips(input,fps)
  return {skeleton,entries:clips.map(clip=>({clip})),diagnostics:{fps}}
}
const {skeleton,entries,pack,diagnostics}=await read()
const bytes=buildClipPack(skeleton,entries,pack)
const clips=loadClipPack(bytes,skeleton).map(({clip})=>({
  name:clip.name,duration:clip.duration,tracks:clip.tracks.length,
  findings:analyzeClip(skeleton,clip,diagnostics)
}))
mkdirSync(dirname(output),{recursive:true})
writeFileSync(output,bytes)
console.log(JSON.stringify({output,bytes:bytes.length,missingLimits:skeleton.missingLimits,clips}))
