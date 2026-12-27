import {readFileSync,writeFileSync,mkdirSync} from 'node:fs'
import {dirname,resolve} from 'node:path'
import {pathToFileURL} from 'node:url'
import {bake,encodeBakedLighting,type Snapshot} from './index.ts'

const [input,output]=process.argv.slice(2)
if(!input||!output||!output.endsWith('.bgl')||resolve(input)===resolve(output))
  throw Error('Usage: node pipeline/lightmap-baker/src/cli.ts scene.ts|scene.json output.bgl')
const scene:Snapshot=input.endsWith('.json')?JSON.parse(readFileSync(input,'utf8')):
  (await import(pathToFileURL(resolve(input)).href)).default
if(input.endsWith('.json')){
  for(const mesh of Object.values(scene.meshes??{})){
    mesh.vertices=new Float32Array(mesh.vertices)
    for(const lod of mesh.lods)lod.indices=new Uint32Array(lod.indices)
  }
}
const start=performance.now()
const result=bake(scene)
const bytes=encodeBakedLighting(result)
mkdirSync(dirname(output),{recursive:true})
writeFileSync(output,bytes)
console.log(output,result.width+'x'+result.height,bytes.length+' bytes',((performance.now()-start)/1000).toFixed(2)+'s')
