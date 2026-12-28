type Axis=readonly [number,number,number]
type Interval=readonly [number,number]
type Twist={axis:Axis,min:number,max:number,softMargin?:number}
/** Radians, local to the bone at rest. Swing is a cone or two bounds on the
 * rotation vector in the basis (along, axis cross along). */
export type JointLimit=
  | {kind:'free'} | {kind:'fixed'}
  | (Twist & {kind:'hinge'})
  | (Twist & {kind:'swingTwist',swing:number|{along:Axis,u:Interval,v:Interval}})
export type JointProfile=Readonly<Record<string,JointLimit>>

export function jointLimit(name:string,spec:JointLimit|undefined):JointLimit|undefined{
  if(spec===undefined)return
  function fail():never{throw Error('Invalid joint limit on '+name)}
  if(!spec)fail()
  if(spec.kind==='free'||spec.kind==='fixed')return Object.freeze({kind:spec.kind})
  if(spec.kind!=='hinge'&&spec.kind!=='swingTwist')fail()
  function unit(axis:Axis):Axis{
    if(axis?.length!==3||!axis.every(Number.isFinite))fail()
    const n=Math.hypot(...axis)
    if(!(n>1e-9&&Number.isFinite(n)))fail()
    return Object.freeze([axis[0]/n,axis[1]/n,axis[2]/n] as const)
  }
  const {min,max,softMargin=0}=spec,axis=unit(spec.axis)
  function range(lo:number,hi:number):Interval{
    if(![lo,hi,softMargin].every(Number.isFinite))fail()
    if(!(lo>=-Math.PI&&hi<=Math.PI&&lo<=hi&&softMargin>=0&&softMargin<=(hi-lo)/2))fail()
    return Object.freeze([lo,hi] as const)
  }
  range(min,max)
  if(spec.kind==='hinge')return Object.freeze({...spec,axis})
  let {swing}=spec
  if(typeof swing==='number'){
    if(!(swing>=softMargin&&swing<=Math.PI))fail()
  }else{
    if(!swing||swing.u?.length!==2||swing.v?.length!==2)fail()
    const along=unit(swing.along)
    if(Math.abs(axis[0]*along[0]+axis[1]*along[1]+axis[2]*along[2])>1e-6)fail()
    swing=Object.freeze({along,u:range(...swing.u),v:range(...swing.v)})
    // Outside-rest intervals can push the projected swing across the half-turn singularity.
    if([swing.u,swing.v].some(([lo,hi])=>lo>0||hi<0)&&
      Math.hypot(Math.max(-swing.u[0],swing.u[1]),Math.max(-swing.v[0],swing.v[1]))>=Math.PI)fail()
  }
  return Object.freeze({...spec,axis,swing})
}
