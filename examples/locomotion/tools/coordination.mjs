import {MathUtils,Quaternion,Vector3} from 'three'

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

const round=x=>Math.round(x*1000)/1000
function read(joints,rule){
  const driver=new Quaternion().fromArray(joints[rule.driver][rule.world?'worldRotation':'rotation']).normalize()
  const response=new Quaternion(),local=new Quaternion()
  for(const bone of rule.response)response.multiply(local.fromArray(joints[bone].rotation))
  return {driver:rule.axis?new Vector3(...rule.axis).normalize().applyQuaternion(driver):driver,
    response:response.normalize()}
}

// Furthest excursion captures a reversal without accumulating frame jitter.
function excursion(window,key,start,end){
  // Compare both extremes, even when the first pose is midway between them.
  const rotation=window[start][key].isQuaternion
  let cosine=1
  for(let i=start;i<end;i++)for(let j=i+1;j<=end;j++){
    const dot=window[i][key].dot(window[j][key])
    cosine=Math.min(cosine,rotation?Math.abs(dot):dot)
  }
  return MathUtils.radToDeg(Math.acos(Math.max(-1,cosine)))*(rotation?2:1)
}

export function createCoordination(rig,dt,rules=chains){
  if(!(dt>0&&Number.isFinite(dt)))throw Error('Invalid coordination timestep')
  const radius=Math.max(1,Math.round(.125/dt)),pad=Math.round(.1/dt)
  for(const rule of rules){
    rig.index(rule.driver)
    if(!(rule.minimum>0&&rule.ratio>0&&Number.isFinite(rule.minimum+rule.ratio))||
      rule.axis&&!(rule.axis.length===3&&rule.axis.every(Number.isFinite)&&Math.hypot(...rule.axis)>0)){
      throw Error('Invalid coordination rule: '+rule.name)
    }
    const ids=rule.response.map(name=>rig.index(name))
    if(!ids.length||ids.some((id,i)=>i&&rig.parents[id]!==ids[i-1]))throw Error('Expected serial response: '+rule.name)
  }
  // Keep only a short window of stage references, never the full replay.
  const history=[]
  let cursor=0
  function measure(){
    const {frame,values,issues}=history[cursor]
    const start=Math.max(0,cursor-radius),end=Math.min(history.length-1,cursor+radius)
    if(end-start>=radius)for(const [index,rule] of rules.entries()){
      const window=history.map(h=>h.final[index])
      const driver=excursion(window,'driver',start,end)
      const response=excursion(window,'response',0,window.length-1)
      const label='Coordination / '+rule.name
      values[label+' driver (°)']=round(driver)
      values[label+' response (°)']=round(response)
      values[label+' response/driver (%)']=driver>=rule.minimum?round(100*response/driver):null
      if(driver<rule.minimum||response>=rule.ratio*driver)continue

      // Compare only stages present throughout the same window. A low
      // response can be intentional, especially during a braced hold.
      const evidence={}
      for(const name of Object.keys(history[cursor].stages)){
        if(!history.every(h=>Object.hasOwn(h.stages,name)))continue
        const rows=name==='final'?window:history.map(h=>read(h.stages[name].joints,rule))
        evidence[name]=[round(excursion(rows,'driver',start,end)),round(excursion(rows,'response',0,rows.length-1))]
      }
      issues.push({frame,kind:'low coordination',bone:rule.name,unit:'°',value:driver,limit:rule.minimum,
        score:driver/rule.minimum+1-response/(driver*rule.ratio),
        coordination:{first:history[start].frame,last:history[end].frame,
          from:history[0].frame,to:history.at(-1).frame,ratio:rule.ratio,evidence}})
    }
    if(++cursor>radius+pad){history.shift();cursor--}
  }
  function flush(){
    while(cursor<history.length)measure()
    history.length=cursor=0
  }
  function add(frame,stages,values,issues,cut=false){
    if(cut)flush()
    history.push({frame,stages,values,issues,final:rules.map(rule=>read(stages.final.joints,rule))})
    if(history.length>cursor+radius+pad)measure()
  }
  return {add,flush}
}
