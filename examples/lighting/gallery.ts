import type {Draw,LocalLight,MaterialHandle,V} from '@bungine/renderer'

// Two adjoining flights with vertical faces for runoff and broad treads for sand.
export function surfaceDisplay(concrete:MaterialHandle,aggregate:MaterialHandle){
  const blocks:Draw[]=[]
  function flight(x:number,height:number,material:MaterialHandle,color:string){
    const surface={material,metricUV:true}
    function block(y:number,z:number,h:number,depth:number){
      blocks.push({id:'display-'+blocks.length,p:[x,y,z],s:[2.18,h,depth],color,surface})
    }
    block(height/2,4.24,height,.92)
    block(.22,4.96,.44,.52)
    block(.11,5.48,.22,.52)
  }
  flight(-.35,1.8,concrete,'#7a7470')
  flight(1.85,1.32,aggregate,'#605853')
  return blocks
}

export function gallery(stripShadows:boolean){
  const staticGeometry:Draw[]=[],strips:LocalLight[]=[]
  function box(p:V,s:V,color:string,roughness=.6,metallic=0,glow=0){
    staticGeometry.push({id:'lighting-'+staticGeometry.length,p,s,color,roughness,metallic,glow})
  }

  // Tiled gallery with open skylights between the crossbeams.
  const slate='#303b46',stone='#bdbbb4',brass='#d39353'
  box([0,-.2,0],[16,.2,24],slate)
  for(let x=-7;x<=7;x+=2)for(let z=-11;z<=11;z+=2)
    box([x,-.05,z],[1.985,.1,1.985],'#646e77',.29,.24)
  for(let z=-12;z<=12;z+=3)box([0,8,z],[10,.48,.65],stone)
  for(const side of [-1,1]){
    box([0,4,12.2*side],[16,8,.4],slate)
    for(let x=-7.5;x<8;x+=.5)box([x,4,11.85*side],[.14,8,.3],'#53606c')
    box([8.2*side,4,0],[.4,8,24],stone)
    box([6.5*side,8,0],[3,.48,24],stone)
    for(let z=-12;z<=12;z+=3)box([7.5*side,3.88,z],[1,7.76,.65],stone)
    const color=side<0?'#83ceff':'#ffad62'
    for(let z=-10.5;z<12;z+=3){
      box([7.94*side,3,z],[.12,6,.22],slate)
      box([7.85*side,3,z],[.06,5.9,.13],color,.4,0,3)
      strips.push({id:'strip-'+side+'-'+z,kind:'rect',p:[7.8*side,3,z],direction:[-side,0,0],
        width:.13,height:5.9,color,intensity:9,range:9,shadow:stripShadows})
    }
  }

  // Plinth and brass pivot pins supporting the central gimbal.
  box([0,.12,0],[5.4,.24,3],slate)
  box([0,.265,0],[5,.05,2.6],brass,.27,.8)
  box([0,.45,0],[4.8,.32,2.4],stone)
  for(const side of [-1,1])box([0,3+side*2.02,0],[.14,.3,.14],brass,.24,.8)

  function rim(id:string,radius:number,tube:number,yaw:number,color:string,roughness:number,metallic:number,glow=0){
    const diameter=2*(radius+tube)
    const draw:Draw={id,p:[0,3,0],s:[diameter,diameter,2*tube],yaw,color,roughness,metallic,glow}
    return {draw,radius,tube}
  }
  const rings=[
    rim('bronze',2.24,.21,-.16,brass,.27,.8),
    rim('steel',1.84,.16,.76,'#a6bfce',.19,.8),
    rim('halo',1.65,.045,.76,'#ffcf88',.19,0,3)
  ]
  function shuttle(timeSec:number,depth=1.1):Draw{
    return {
      id:'shuttle',p:[Math.sin(timeSec*1.35)*3.6,1.15+.25*Math.cos(timeSec*2.7),2.6+Math.cos(timeSec*1.35)*depth],
      s:[.42,.42,.42],yaw:timeSec*1.8,color:brass,roughness:.22,metallic:.85
    }
  }
  return {staticGeometry,strips,rings,shuttle}
}
