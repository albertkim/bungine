import {createCoordinationAnalysis} from '@bungine/renderer/animation/diagnostics'

// The Lab's review thresholds, in degrees. A responder is a serial chain of
// local rotations. Driver motion may include actor placement or exclude twist.
export const chains=[
  {name:'Pelvis → spine',driver:'Hips',world:true,response:['Spine1','Spine2','Chest'],minimum:20,ratio:.08},
  {name:'Head → neck',driver:'Head',response:['Neck1','Neck2'],minimum:18,ratio:.08},
  ...['Left','Right'].flatMap(side=>[
    {name:side+' arm → shoulder',driver:side+'Arm',axis:[1,0,0],response:[side+'Shoulder'],minimum:40,ratio:.06},
    {name:side+' knee → hip',driver:side+'Shin',response:[side+'Leg'],minimum:60,ratio:.08}
  ])
]

const degrees=x=>Math.round(x*180000/Math.PI)/1000

export function createCoordination(rig,dt,frames,issues,rules=chains){
  if(!Array.isArray(rules))throw Error('Expected a JSON array of coordination rules')
  const keys=['name','driver','world','axis','response','minimum','ratio']
  for(const rule of rules){
    if(!rule||typeof rule!=='object'||Object.keys(rule).some(key=>!keys.includes(key))||
      !Number.isFinite(rule.minimum)||rule.name?.includes?.(' / '))throw Error('Invalid coordination rule: '+JSON.stringify(rule))
  }
  const byName=new Map(rules.map(r=>[r.name,r]))
  const analysis=createCoordinationAnalysis(rig,rules.map(r=>({...r,minimum:r.minimum*Math.PI/180})),dt)
  function emit(rows){
    for(const {name,frame,first,last,from,to,driver,response,evidence} of rows){
      const {minimum,ratio}=byName.get(name),values=frames[frame].values
      const label='Coordination / '+name
      values[label+' driver (°)']=degrees(driver)
      values[label+' response (°)']=degrees(response)
      values[label+' response/driver (%)']=driver>=minimum*Math.PI/180?Math.round(100000*response/driver)/1000:null
      if(!evidence)continue
      const value=driver*180/Math.PI
      issues.push({frame,kind:'low coordination',bone:name,unit:'°',value,limit:minimum,
        score:value/minimum+1-response/(driver*ratio),
        coordination:{first,last,from,to,ratio,evidence:Object.fromEntries(
          Object.entries(evidence).map(([key,pair])=>[key,pair.map(degrees)]))}})
    }
  }
  return {bones:analysis.bones,add:(...args)=>emit(analysis.add(...args)),flush:()=>emit(analysis.flush())}
}
