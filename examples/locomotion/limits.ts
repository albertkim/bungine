import type {JointLimit,JointProfile} from '@bungine/renderer/animation'

// Runner-specific rest axes. Captured forearms and shins include axial roll,
// so only the distal finger segments behave like mechanical hinges.
const rad=Math.PI/180
const X=[1,0,0] as const,Y=[0,1,0] as const
function cone(axis:readonly [number,number,number],min:number,max:number,swing:number):JointLimit{
  return {kind:'swingTwist',axis,min:min*rad,max:max*rad,swing:swing*rad}
}
export function runnerLimits():JointProfile{
  const limits:Record<string,JointLimit>={
    Hips:{kind:'free'},Spine1:cone(X,-15,26,20),Spine2:cone(X,-18,24,24),
    Chest:cone(X,-18,42,32),Neck1:cone(X,-40,30,30),Neck2:cone(X,-32,28,30),
    Head:cone(X,-36,45,65),Jaw:cone(X,-4,32,5)
  }
  for(const side of ['Left','Right']){
    const s=side==='Left'?1:-1
    limits[side+'Eye']=cone(Y,-42,42,35)
    limits[side+'Shoulder']=cone(X,-40,40,45)
    limits[side+'Arm']=cone(X,-95,95,152)
    limits[side+'ForeArm']=cone([0,-s,0],-5,150,85)
    limits[side+'Hand']=cone(X,-85,85,95)
    limits[side+'Leg']=cone(X,-162,45,68)
    limits[side+'Shin']=cone(X,-2,150,60)
    limits[side+'Foot']=cone(X,-62,48,58)
    limits[side+'ToeBase']=cone(X,-65,22,12)
    for(const end of ['ThumbEnd','MiddleEnd'])limits[side+'Hand'+end]=cone(X,-35,35,88)
    for(const digit of ['Thumb','Index','Middle','Ring','Little']){
      for(let i=1;i<=3;i++){
        const axis=[0,0,-s] as const
        limits[side+digit+i]=digit==='Thumb'&&i===1?cone(axis,-15,96,52):
          {kind:'hinge',axis,min:-10*rad,max:105*rad}
      }
    }
  }
  return limits
}
