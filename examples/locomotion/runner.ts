import {Box3,Quaternion,Vector3} from 'three'
import type {Draw,MeshRange,MeshSource,SlotColor,V} from '@bungine/renderer'
import {createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {digits,fingerLengths,rig,sides} from './rig.ts'

// Sections in millimetres along a joint's local axis. On a vertical
// section the two radial directions are lateral and forward. Along the
// arms they are up and forward, along the shoe they are lateral and up.
type Section=[level:number,width:number,depth:number,forward?:number,lateral?:number,pitch?:number,roll?:number]
type Axis='up'|'forward'|1|-1
const slotColors={
  seam:{color:'#9c9994',roughness:.52},
  shell:{color:'#e9e6df',roughness:.29,metallic:.13},
  seal:{color:'#191b20',roughness:.58,metallic:.04},
  graphite:{color:'#3b3e45',roughness:.36,metallic:.52},
  lens:{color:'#191c22',roughness:.095,metallic:.44},
  trim:{color:'#df503c',roughness:.35,metallic:.08},
  sole:{color:'#dc503a',roughness:.66},
  leather:{color:'#17171a',roughness:.28},
  boot:{color:'#bab8b3',roughness:.53},
  lace:{color:'#f7f6f1',roughness:.76}
} satisfies Record<string,SlotColor>
type Finish=keyof typeof slotColors
type Shape={power?:number,steps?:number,seams?:number[],band?:[level:number,finish:Finish],warp?:(point:V,u:number,v:number)=>void}
const signedPower=(x:number,power:number)=>Math.sign(x)*Math.pow(Math.abs(x),power)

function part(id:string){
  const positions:number[]=[],indices:number[]=[],ranges:MeshRange[]=[]
  function loft(slot:Finish,axis:Axis,sections:Section[],{power=1,steps=32,seams,band,warp}:Shape={}){
    const startSlot=slot
    // Subdivide selected edges by interpolation. The coloured joint line
    // follows the original surface without adding a floating decal.
    const edgeSamples=Array.from({length:steps},(_,j)=>j)
    const seamEdges=new Set<number>()
    for(const edge of seams??[]){
      const j=edge<0?steps+edge:edge
      seamEdges.add(j)
      edgeSamples.push(j+.13)
    }
    edgeSamples.sort((a,b)=>a-b)
    const count=edgeSamples.length,seamIndices:number[]=[]
    let firstIndex=indices.length
    function face(a:number,b:number,c:number,out=indices){
      if(axis==='up'||axis===-1)out.push(a,b,c)
      else out.push(a,c,b)
    }
    let previous=-1
    function ring([level,w,d,z=0,x=0,pitch=0,roll=0]:Section){
      if(band&&level>band[0]&&slot!==band[1]){
        ranges.push({slot,firstIndex,indexCount:indices.length-firstIndex})
        firstIndex=indices.length
        slot=band[1]
      }
      const base=positions.length/3
      for(const j of edgeSamples){
        const angle=2*Math.PI*j/steps
        const u=signedPower(Math.sin(angle),power),v=signedPower(Math.cos(angle),power)
        const p:V=[x+w*u,level+pitch*v+roll*u,z+d*v]
        warp?.(p,u,v)
        const [a,b,c]=p
        if(axis==='up')positions.push(a,b,c)
        else if(axis==='forward')positions.push(a,c,b)
        else positions.push(axis*b,a,c)
      }
      for(let j=0;j<count;j++){
        const k=(j+1)%count
        const seam=seamEdges.has(edgeSamples[j])
        if(seam){
          const next=base+(j+2)%count
          for(let i=0;i<3;i++){
            positions[3*(base+k)+i]=.87*positions[3*(base+j)+i]+.13*positions[3*next+i]
          }
        }
        if(previous>=0){
          const out=seam?seamIndices:indices
          face(previous+j,previous+k,base+j,out)
          face(base+j,previous+k,base+k,out)
        }
      }
      previous=base
    }
    // Quadratic subdivision keeps a convex bevel inside its control cage.
    // Close sections near the rim control the radius of the rolled edge.
    const start=positions.length/3
    const samples=steps>=52?4:2
    ring(sections[0])
    for(let i=1;i<sections.length;i++){
      const a=sections[i-1],b=sections[i],c=sections[i+1]
      for(let k=0;k<(c?samples:1);k++){
        const curve:Section=[0,0,0],t=k/samples,wa=(1-t)**2/2,wc=t*t/2
        for(let j=0;j<7;j++){
          curve[j]=wa*(a[j]??0)+(1-wa-wc)*(b[j]??0)+wc*(c?.[j]??0)
        }
        ring(curve)
      }
    }
    ring(sections[sections.length-1])
    // Keep each end cap in its adjacent section's finish.
    for(const base of [previous,start]){
      if(slot!==startSlot&&base===start){
        ranges.push({slot,firstIndex,indexCount:indices.length-firstIndex})
        firstIndex=indices.length
        slot=startSlot
      }
      const center=positions.length/3
      for(let i=0;i<3;i++){
        let sum=0
        for(let j=0;j<count;j++)if(Number.isInteger(edgeSamples[j]))sum+=positions[3*(base+j)+i]
        positions.push(sum/steps)
      }
      for(let j=0;j<count;j++){
        const a=base+j,b=base+(j+1)%count
        if(base===start)face(center,b,a)
        else face(center,a,b)
      }
    }
    ranges.push({slot,firstIndex,indexCount:indices.length-firstIndex})
    if(seamIndices.length){
      ranges.push({slot:'seam',firstIndex:indices.length,indexCount:seamIndices.length})
      indices.push(...seamIndices)
    }
  }
  return {loft,source:{id,positions,indices,ranges,detail:'full' as const}}
}

type Loft=ReturnType<typeof part>['loft']

const bodies={
  trainers:{
    prefix:'athlete-',helmet,neck,chest,waist,pelvis,arm,forearm,hand,thigh,shin,
    fingerScale:1,shoe,toe
  },
  heels:{
    prefix:'runway-',helmet:runwayHelmet,neck:runwayNeck,chest:runwayChest,waist:runwayWaist,pelvis:runwayPelvis,
    arm:runwayArm,forearm:runwayForearm,hand:runwayHand,thigh:runwayThigh,shin:runwayShin,
    fingerScale:.84,shoe:pump,toe:pumpToe
  }
}

export function createRunner(footwear:'trainers'|'heels'='trainers'){
  const body=bodies[footwear],head=rig.index('Head')
  const sources:MeshSource[]=[]
  const parts:{id:string,bone:number,offset:Vector3,size:V}[]=[]
  function attach(name:string,build:(loft:Loft)=>void){
    const {loft,source}=part(body.prefix+name.toLowerCase())
    build(loft)
    const {positions,id}=source
    for(let i=0;i<positions.length;i++)positions[i]*=.001
    // cookMesh normalizes the bounding box. Rotate its centre about the
    // joint so all shells still pivot at the authored anatomical landmarks.
    const bounds=new Box3().setFromArray(positions)
    parts.push({id,bone:rig.index(name),offset:bounds.getCenter(new Vector3()),size:bounds.getSize(new Vector3()).toArray()})
    sources.push(source)
  }
  attach('Head',body.helmet)
  attach('Neck1',body.neck)
  attach('Chest',body.chest)
  attach('Spine2',body.waist)
  attach('Hips',body.pelvis)
  for(const side of sides){
    const s=side==='Left'?1:-1
    attach(side+'Arm',loft=>body.arm(loft,s))
    attach(side+'ForeArm',loft=>body.forearm(loft,s))
    attach(side+'Hand',loft=>body.hand(loft,s))
    for(const [d,digit] of digits.entries()){
      for(const [i,length] of fingerLengths[d].entries()){
        const radius=([11.7,9.7,9.8,9.5,8.1][d]-i*.7)*body.fingerScale
        attach(side+digit+(i+1),loft=>finger(loft,s,length*1000,radius,i===2))
      }
    }
    attach(side+'Leg',loft=>body.thigh(loft,s))
    attach(side+'Shin',loft=>body.shin(loft,s))
    attach(side+'Foot',body.shoe)
    attach(side+'ToeBase',body.toe)
  }
  const model=createPose(rig),turn=new Quaternion(),rotation=new Quaternion(),p=new Vector3()
  function draw(pose:Pose,x:number,y:number,z:number,yaw:number):Draw[]{
    forwardKinematics(pose,model)
    turn.set(0,Math.sin(yaw/2),0,Math.cos(yaw/2))
    return parts.map(({id,bone,offset,size})=>{
      rotation.fromArray(model.rotations,4*bone)
      p.copy(offset).applyQuaternion(rotation)
      p.x+=model.translations[3*bone]
      p.y+=model.translations[3*bone+1]
      p.z+=model.translations[3*bone+2]
      p.applyQuaternion(turn)
      return {id,mesh:id,p:[x+p.x,y+p.y,z+p.z],rotation:rotation.premultiply(turn).toArray(),s:size,color:slotColors.shell.color,slotColors,tag:bone===head?5:0}
    })
  }
  return {sources,draw}
}

function finger(loft:Loft,s:1|-1,length:number,r:number,tip:boolean){
  const shape={power:.83,steps:12}
  const end=tip?length:length-r*.45
  loft('seal',s,[
    [-r*.88,r*.25,r*.25],[-r*.58,r*.83,r*.83],[0,r*.94,r*.94],
    [r*.74,r*.84,r*.84],[end-r*.6,r*.67,r*.7],[end,r*.45,r*.5]
  ],shape)
  loft('shell',s,[
    [r*.32,r*.68,r*.72],[r*.41,r*.99,r*.96],[r*.9,r*1.03,r],
    [end-r*.73,r*.96,r*.93,0,-.3],
    [end-r*.15,r*(tip?.71:.93),r*(tip?.75:.9),0,-.65],
    [end,r*(tip?.3:.71),r*(tip?.36:.68),0,-.7]
  ],shape)
}

function hand(loft:Loft,s:1|-1){
  loft('seal',s,[
    [-22,13,14],[-12,24,25],[5,25,27],[46,20,39,0,-3],
    [76,15,42,-1,-1],[89,11,39,0,0,4],[93,6,28,2,0,3]
  ],{power:.78,steps:24})
  loft('shell',s,[
    [5,13,19,0,4],[8,20,26,0,4],[31,22,35,1,3],
    [66,17,42,0,4],[83,14,40,0,4,4],[89,9,36,1,4,4],[90,5,31,2,5,4]
  ],{power:.77,steps:24,warp:(p,_u,v)=>{p[0]-=4*v*v}})
  loft('graphite',s,[
    [13,9,8,18,-11],[29,15,16,21,-10],[53,12,17,20,-11],[67,4,9,16,-10]
  ],{steps:16})
}


function pump(loft:Loft){
  // Draw the profile in the planted pose, then undo the ankle pitch.
  // Forward lofts store length before height until the final axis swap.
  const pitch=25*Math.PI/180,c=Math.cos(pitch),s=Math.sin(pitch)
  function profile(p:V){
    const y=p[2]-124.4,z=p[1]
    p[1]=z*c-y*s
    p[2]=y*c+z*s
  }
  loft('seal','up',[
    [0,5,3,-39],[1,7,6,-40],[6,7,6,-41],[32,8,8,-42],
    [51,11,12,-41],[62,18,19,-38],[69,28,28,-32],[77,31,30,-29]
  ],{power:.77,band:[5,'leather'],warp:p=>{
    const y=p[1]-124.4,z=p[2]
    p[1]=y*c+z*s
    p[2]=z*c-y*s
  }})
  loft('sole','forward',[
    [-62,11,1,75],[-55,27,2,73],[-34,34,2,72],[-9,31,2,70],
    [19,29,2,59],[59,36,2,21],[78,42,2,6],[90,44,2,3],[99,44,1,3]
  ],{power:.57,warp:profile})
  loft('leather','forward',[
    [-70,9,11,109],[-67,24,31,109],[-56,34,38,109],[-38,40,35,106],
    [-12,40,25,95],[16,36,17,78],[52,38,14,43],[76,44,16,23],
    [91,47,18,22],[103,46,16,22],[110,36,12,23]
  ],{power:.78,warp:profile})
  // The exposed instep continues the shin shell down into the vamp.
  loft('shell','forward',[
    [-53,17,14,121],[-38,31,29,120],[-6,36,34,113],[22,34,30,95],
    [45,33,22,68],[70,38,17,42],[91,40,12,27],[96,32,8,24]
  ],{warp:profile})
}

function pumpToe(loft:Loft){
  loft('sole','forward',[
    [-15,36,1,-19],[-10,43,2,-20],[0,45,2,-20],[37,39,2,-16.5],
    [65,24,2,-14],[75,11,2,-13],[76,6,2,-13]
  ],{power:.58})
  loft('leather','forward',[
    [-19,31,10,2],[-10,46,18,1],[3,48,20,1],[33,44,18,2],
    [58,33,16,2],[73,20,13,0],[77,14,11,-2],[81,8,7,-3],[82,3,3,-4]
  ],{power:.77})
}

function shoe(loft:Loft){
  loft('sole','forward',[
    [-72,14,3,-60],[-69,32,9,-64],[-52,43,13,-68],[-4,43,13,-68],
    [50,40,10,-64],[96,51,11,-70],[127,55,11,-70],[133,53,10,-70],[135,49,7,-69]
  ],{power:.58})
  loft('boot','forward',[
    [-70,15,16,-43],[-64,35,34,-33],[-39,43,45,-22],
    [-9,44,46,-19],[38,43,44,-22],[76,46,33,-34],
    [113,53,26,-42],[133,53,23,-45],[137,41,16,-46]
  ],{power:.76,warp:(p,_u,v)=>{p[2]-=Math.max(0,-v)*4}})
  loft('seal','up',[
    [-21,32,35],[-5,39,45],[14,39,43,0,0,-6],[26,35,35,0,0,-5],[28,26,29]
  ])
  loft('trim','forward',[
    [25,22,6,19],[37,28,12,18],[51,29,11,13],[72,28,8,1],[101,23,7,-14],[114,17,6,-17]
  ],{steps:24,power:.8,band:[66,'boot']})
  for(const z of [57,70,83,96,109]){
    const y=43-z*.53
    loft('lace',1,[
      [-22,2,2,z,y-20],[-23,3,3,z,y-2],[-14,3,3,z,y+3],
      [0,3,3,z,y+5],[14,3,3,z,y+3],[23,3,3,z,y-2],[22,2,2,z,y-20]
    ],{steps:12})
  }
}

function toe(loft:Loft){
  loft('sole','forward',[
    [-6,48,7,-19],[-3,54,10,-19],[14,56,11,-19],[44,51,10,-17],
    [69,35,9,-12],[78,18,7,-8],[80,7,4,-7]
  ],{power:.58})
  loft('boot','forward',[
    [-12,34,12,4],[-6,51,21,3],[10,55,22,2],[42,49,20,1],
    [65,35,14,2],[74,15,8,2],[75,6,4,1]
  ],{power:.73})
}

function helmet(loft:Loft){
  loft('shell','up',[
    [-114,29,15,72],[-112,40,22,66],[-97,49,34,53],[-77,59,49,39],[-53,70,76,13],
    [-35,77,100,-6],[-17,84,113,-17],[19,91,118,-17],[64,89,114,-16],
    [94,81,103,-15],[122,61,81,-15],[139,32,44,-14],[143,8,12,-14]
  ],{steps:56,power:.91})
  // Shape the outline independently of the optical surface so the
  // narrowing at the cheeks cannot introduce a crease in the reflection.
  const dome:Shape={steps:80,power:.74,warp:p=>{
    const y=p[2]
    p[0]*=.7+.3/(1+Math.exp(-(y+30)/13))
    const x=p[0]
    p[1]-=.006*x*x+.00000065*x**4+.00145*(y-21)**2+.0033*Math.max(0,y-26)**2
  }}
  loft('seal','forward',[
    [76,69,93,20],[96,88,111,20],[109,90,116,20],
    [111,89,116,20],[111,87,113,20],[106,85,111,20],
    [105,82,107,20],[103,54,69,20],[102,23,31,20],[102,5,6,20]
  ],dome)
  loft('lens','forward',[
    [91,78,105,20],[109,85,111,20],[113,85,111,20],[116,82,110,20],
    [116,72,95,20],[116,58,75,20],[116,43,55,20],[116,28,35,20],
    [116,13,16,20],[116,3,4,20]
  ],dome)
  for(const s of [1,-1] as const){
    loft('shell','forward',[
      [-25,8,5,-19,s*67],[-6,13,16,-24,s*65],[33,14,19,-43,s*56],
      [55,13,17,-65,s*43],[70,12,14,-87,s*32],[80,6,6,-101,s*18],[81,4,3,-103,s*14]
    ],{steps:24,power:.72,warp:p=>{p[0]+=s*.32*(p[1]+20+p[2]*.78)}})
    loft('seal',s,[
      [77,39,38,-35,21],[87,44,44,-35,21],[94,43,43,-35,21],
      [96,40,40,-35,21],[96,34,34,-35,21],[92,32,32,-35,21]
    ],{steps:40})
    loft('graphite',s,[
      [91,30,30,-35,21],[96,33,33,-35,21],[99,32,32,-35,21],[100,26,26,-35,21]
    ],{steps:40})
  }
}

function neck(loft:Loft){
  loft('seal','up',[
    [-39,80,82],[-6,79,76],[37,67,67,4],[81,63,69,12],[116,68,74,18],[148,57,59,26]
  ],{steps:56})
  for(const s of [1,-1] as const){
    loft('graphite','up',[
      [-10,15,18,46,49*s],[3,20,20,43,49*s],[84,16,19,9,54*s],[122,14,17,4,51*s]
    ],{steps:32})
  }
}

function chest(loft:Loft){
  loft('graphite','up',[
    [72,8,5,-96],[90,12,10,-105],[127,12,10,-119],[198,12,11,-117],
    [237,13,9,-111],[268,21,9,-95]
  ],{power:.82,steps:24})
  const arch:Shape={steps:80,power:.96,warp:(p,u,v)=>{
    p[1]+=Math.max(0,1-p[1]/125)*Math.max(0,1-u*u*1.3)**2*54
    if(v<0)p[2]+=Math.exp(-110*u*u)*10*Math.sin(Math.PI*p[1]/290)
  }}
  loft('seal','up',[
    [-12,112,74],[-11,141,88],[4,148,94],[35,155,93],[78,145,89]
  ],arch)
  loft('shell','up',[
    [1,136,83],[3,151,96],[13,155,98],[54,168,109,-1],[85,178,115,-1],[131,188,128,-2],
    [184,169,125,-5],[222,165,117,-8],[246,159,110,-9],[256,149,106,-8,0,-3],
    [266,128,102,-5,0,-6],[276,106,97,-3,0,-9],[278,102,95,-2,0,-10],[280,97,90,-2,0,-10]
  ],arch)
  loft('trim','up',[
    [254,100,91,-3,0,-10],[271,105,95,-3,0,-10],[276,107,97,-3,0,-10],
    [279,106,99,-2,0,-10],[294,81,80,0,0,-10],[295,69,68,0,0,-10]
  ],{steps:80,power:.96})
  for(const s of [1,-1] as const){
    // The two breastplates and scapulae wrap the ribs, tapering away
    // under the shoulder sockets.
    loft('shell','up',[
      [122,35,13,114,76*s,-6,-6*s],[129,62,21,108,77*s,-8,-9*s],
      [153,81,34,108,84*s,-6,-6*s],[193,81,36,102,84*s],
      [225,76,28,92,82*s],[242,71,22,89,81*s],[251,62,20,84,81*s],[260,46,17,78,81*s],[269,25,10,66,83*s]
    ],{power:.78,steps:56,warp:(p)=>{p[2]-=p[0]*p[0]*.00235}})
    loft('shell','up',[
      [99,21,11,-133,86*s,0,8*s],[117,51,17,-134,86*s,0,12*s],
      [153,73,25,-131,82*s,0,10*s],[195,75,25,-125,83*s,0,4*s],
      [237,71,23,-119,80*s,0,10*s],[251,62,16,-114,78*s,0,10*s],
      [264,43,9,-106,73*s,0,5*s],[271,22,5,-95,66*s]
    ],{power:.66,steps:44,warp:(p)=>{p[2]+=p[0]*p[0]*.00208}})
  }
}

function waist(loft:Loft){
  loft('seal','up',[
    [-111,118,75],[-35,117,84,-2],[45,112,84,-3],[93,115,84,-3],[123,122,75,5],[152,114,61,18],[170,108,50,27]
  ],{power:.88,steps:44})
  for(const [y,w,z] of [[-64,67,74],[1,85,75],[66,106,76]]){
    loft('shell','up',[
      [y,w*.65,8,z-5],[y+3,w*.89,15,z],[y+25,w,19,z],[y+66,w+15,19,z],[y+73,w+14,12,z]
    ],{power:.62,steps:56,warp:(p,u)=>{
      p[1]+=30*u*u
      p[2]-=.0024*p[0]*p[0]+7*u**6+(p[1]-y)*.04
    }})
  }
  for(const y of [-62,-15,32]){
    loft('graphite','up',[
      [y,64,9,-82],[y+3,87,14,-82],[y+34,98,15,-83],[y+46,92,11,-79],[y+52,74,6,-70]
    ],{power:.69,warp:(p,u)=>{p[1]+=29*u*u;p[2]+=.002*p[0]*p[0]+7*Math.exp(-100*u*u)}})
  }
  for(const s of [1,-1] as const){
    loft('shell','up',[
      [-74,23,43,-10,99*s],[-45,35,71,-7,97*s],[21,32,65,-9,99*s],
      [66,32,57,-14,103*s],[94,23,48,-15,111*s],[103,11,29,-11,116*s]
    ],{power:.73,warp:(p,u,v)=>{p[0]-=s*24*v*v;p[1]+=18*s*u}})
  }
}

function pelvis(loft:Loft){
  loft('seal','up',[
    [-152,41,45,9],[-125,88,85,2],[-79,145,106,-8],[-33,158,110,-9],[19,146,95,-7],[32,117,84]
  ])
  loft('shell','up',[
    [-154,25,37,32],[-142,39,75,28],[-103,52,102,15],[-64,68,112,7],
    [-22,106,116,3],[-4,161,113,0],[10,167,112,-2],[37,164,101,-5],[48,148,90,-5]
  ],{power:.8,steps:56,warp:(p,u,v)=>{p[1]+=32*u*u;p[2]-=Math.max(-v,0)*14}})
  loft('shell','up',[
    [-146,41,18,-65],[-126,89,46,-77],[-75,116,55,-85],
    [-16,143,46,-92],[21,151,34,-90],[38,132,17,-85]
  ],{power:.76,steps:52,warp:(p,u)=>{p[1]+=35*u*u;p[2]+=u*u*56}})
  for(const s of [1,-1] as const){
    loft('graphite','up',[
      [-156,54,55,19,91*s],[-125,70,91,18,90*s],[-61,78,101,15,91*s],
      [-32,79,100,13,92*s],[-21,73,94,13,92*s],[1,47,63,3,92*s]
    ],{power:.86,warp:(p,u)=>{p[1]+=u*47*s}})
  }
}

function arm(loft:Loft,s:1|-1){
  loft('seal',s,[
    [-65,19,32],[-43,75,76],[-12,91,95],[25,86,90],[72,70,72],[127,49,51]
  ],{band:[-10,'shell']})
  loft('shell',s,[
    [63,41,47,0,1],[73,57,61,1,2],[127,59,67,4,6],
    [179,56,65,6,6],[220,49,55,3,4],[249,44,48,1,3,18],[257,34,39,0,1,20]
  ],{power:.9})
  loft('shell',s,[
    [-30,18,29,-2,42],[-12,47,57,-3,38],[22,65,79,-4,32],
    [58,68,84,-4,37],[92,48,72,-2,49,1,13],[121,26,54,1,61,4,13],
    [135,10,33,4,65,4,7],[137,5,19,4,66,3,4]
  ],{steps:40,warp:(p,_u,v)=>{p[1]-=21*v*v}})
}

function forearm(loft:Loft,s:1|-1){
  loft('seal',s,[
    [-56,17,19],[-42,39,41],[-8,48,51],[27,47,48],[61,42,40],[86,31,30]
  ],{warp:(p,u,v)=>{p[2]+=Math.max(-v,0)**6*12*Math.exp(-12*u*u)}})
  loft('graphite','up',[
    [32,22,22],[45,33,33],[51,30,30],[52,24,24],[49,21,21]
  ])
  loft('seal','up',[[47,17,17],[51,19,19],[53,15,15]])
  for(const x of [-30,-12,6,24]){
    const z=-48+.009*x*x
    loft('graphite',s,[
      [x-8,14,4,z],[x-6,19,6,z],[x+5,19,6,z],[x+8,14,4,z]
    ],{steps:20,power:.7,warp:(p,u)=>{p[2]+=10*u*u}})
  }
  loft('shell',s,[
    [32,32,31,-6,2,-12,-8],[38,49,45,-5,3,-14,-10],[70,55,55,-4,4],
    [101,51,51,-2,4],[168,39,39,0,1],[218,33,32],[246,34,35],[251,30,32]
  ],{power:.9,seams:[4,12],warp:(p,u)=>{p[1]+=Math.max(0,65-p[1])*u*u*.35}})
  loft('trim',s,[
    [227,32,31],[229,35,34],[248,37,37],[251,36,36],[252,28,29]
  ])
  loft('seal',s,[
    [240,21,22],[249,29,30],[265,28,27],[274,25,22],[283,14,16]
  ],{steps:24})
}

function thigh(loft:Loft,s:1|-1){
  loft('shell','up',[
    [-394,50,58,-7,0,5,-12*s],[-390,62,69,-7,0,6,-12*s],
    [-344,65,72,-8,0,6,-7*s],[-274,78,88,-5,3*s],
    [-175,91,99,0,4*s],[-95,93,102,-3,6*s,0,17*s],
    [-35,90,99,-6,7*s,0,35*s],[1,82,88,-7,11*s,0,51*s],
    [12,60,62,-6,12*s,0,42*s]
  ],{steps:52,power:.91,seams:[6*s,19*s],warp:(p,u,v)=>{
    p[1]+=Math.max(0,-320-p[1])*.42*Math.pow(Math.abs(v),10)
    p[2]+=Math.max(0,v)*9*Math.sin(-p[1]*Math.PI/400)*Math.cos((u*s+p[1]*.002)*3)
  }})
}

function shin(loft:Loft,s:1|-1){
  loft('seal','up',[
    [-92,34,37,-5],[-61,50,53,-4],[-12,55,64,0],[36,55,62,0],[69,50,51],[94,29,31]
  ],{power:.85,warp:(p,u,v)=>{p[2]+=Math.max(-v,0)**6*14*Math.exp(-12*u*u)}})
  loft('graphite',s,[
    [43,28,31],[51,38,38],[59,35,35],[61,28,29],[59,24,24]
  ])
  loft('seal',s,[[57,18,18],[61,22,22],[63,19,19]])
  for(const y of [-56,-32,-8,16,40,64]){
    const z=-62+.002*y*y
    loft('graphite','up',[
      [y-11,16,3,z],[y-9,21,5,z],[y+9,21,5,z],[y+11,16,3,z]
    ],{steps:24,power:.72,warp:(p,u)=>{p[2]+=8*u*u}})
  }
  loft('shell','up',[
    [-67,15,11,46],[-63,22,17,49],[-55,25,19,50],[-22,34,26,53],
    [-12,36,27,54],[0,37,27,54],[12,35,26,53],[37,30,21,51],
    [47,26,18,49],[52,18,13,46]
  ],{power:.55,steps:36,warp:(p,u)=>{p[2]-=Math.max(0,Math.abs(u)-.52)*24}})
  loft('shell','up',[
    [-403,35,39,-35,0,4],[-400,43,46,-35,0,4],
    [-365,39,44,-35],[-309,40,46,-36],[-240,48,62,-38,-2*s],
    [-173,67,85,-39,-4*s],[-121,69,83,-27,-4*s],[-78,62,68,-12],
    [-45,56,60,-3],[-37,44,48,-3]
  ],{steps:52,power:.92,seams:[7*s,18*s],warp:(p,_u,v)=>{
    p[1]-=Math.max(0,p[1]+106)*.55*Math.pow(Math.abs(v),7)
    p[2]+=Math.pow(Math.max(0,v),14)*7
  }})
  loft('seal','up',[
    [-441,21,24,-35],[-423,33,36,-35],[-392,34,37,-35],[-371,30,34,-35]
  ])
}

function runwayHand(loft:Loft,s:1|-1){
  loft('seal',s,[
    [-22,11,12],[-12,19,21],[5,20,23],[46,16,33,0,-2.5],
    [76,12.5,36,-1,-1],[89,9.5,33,0,0,4],[93,5,24,2,0,3]
  ],{power:.78,steps:24})
  loft('shell',s,[
    [5,11,16,0,3.5],[8,16.5,22,0,3.5],[31,18,30,1,2.5],
    [66,14,36,0,3.5],[83,11.5,34,0,3.5,4],[89,7.5,31,1,3.5,4],[90,4.2,26,2,4.2,4]
  ],{power:.77,steps:24,warp:(p,_u,v)=>{p[0]-=3.2*v*v}})
  loft('graphite',s,[
    [13,7.5,7,15,-9.5],[29,12.5,13.5,17.5,-8.5],[53,10,14.5,16.5,-9.5],[67,3.5,7.5,13.5,-8.5]
  ],{steps:16})
}

function runwayHelmet(loft:Loft){
  loft('shell','up',[
    [-112,24,14,72],[-110,34,21,66],[-95,43,33,53],[-76,53,48,39],[-52,64,74,13],
    [-35,72,97,-6],[-17,79,110,-17],[19,86,115,-17],[64,84,111,-16],
    [94,76,100,-15],[122,57,79,-15],[139,30,43,-14],[143,8,12,-14]
  ],{steps:56,power:.92})
  const dome:Shape={steps:80,power:.74,warp:p=>{
    const y=p[2]
    p[0]*=.66+.34/(1+Math.exp(-(y+28)/13))
    const x=p[0]
    p[1]-=.0064*x*x+.0000007*x**4+.00145*(y-21)**2+.0033*Math.max(0,y-26)**2
  }}
  loft('seal','forward',[
    [76,65,91,20],[96,83,109,20],[109,85,114,20],
    [111,84,114,20],[111,82,111,20],[106,80,109,20],
    [105,77,105,20],[103,51,68,20],[102,22,30,20],[102,5,6,20]
  ],dome)
  loft('lens','forward',[
    [91,73,103,20],[109,80,109,20],[113,80,109,20],[116,77,108,20],
    [116,68,93,20],[116,55,74,20],[116,40,54,20],[116,26,34,20],
    [116,12,16,20],[116,3,4,20]
  ],dome)
  for(const s of [1,-1] as const){
    loft('shell','forward',[
      [-25,7,5,-19,s*62],[-6,11,15,-24,s*60],[33,12,18,-43,s*52],
      [55,11,16,-65,s*40],[70,10,13,-87,s*29],[80,5,5,-101,s*16],[81,3,3,-103,s*12]
    ],{steps:24,power:.72,warp:p=>{p[0]+=s*.32*(p[1]+20+p[2]*.78)}})
    loft('seal',s,[
      [72,34,34,-35,21],[81,38,38,-35,21],[87,37,37,-35,21],
      [89,34,34,-35,21],[89,29,29,-35,21],[85,27,27,-35,21]
    ],{steps:40})
    loft('graphite',s,[
      [84,26,26,-35,21],[89,28,28,-35,21],[91,27,27,-35,21],[92,22,22,-35,21]
    ],{steps:40})
  }
}

function runwayNeck(loft:Loft){
  loft('seal','up',[
    [-40,66,68],[-8,62,62],[36,51,53,4],[81,48,54,12],[116,52,58,18],[148,48,51,25]
  ],{steps:56})
  for(const s of [1,-1] as const){
    loft('graphite','up',[
      [-10,11,14,38,39*s],[3,14,15,35,38*s],[84,11,14,8,41*s],[122,10,13,4,39*s]
    ],{steps:32})
  }
}

function runwayChest(loft:Loft){
  loft('graphite','up',[
    [72,7,4,-84],[90,10,8,-91],[127,10,8,-100],[198,10,9,-101],
    [237,11,8,-97],[268,16,8,-84]
  ],{power:.82,steps:24})
  const arch:Shape={steps:80,power:.97,warp:(p,u,v)=>{
    p[1]+=Math.max(0,1-p[1]/125)*Math.max(0,1-u*u*1.3)**2*44
    if(v<0)p[2]+=Math.exp(-110*u*u)*8*Math.sin(Math.PI*p[1]/290)
  }}
  loft('seal','up',[
    [-16,94,67],[-11,114,76],[4,120,81],[35,125,82],[78,122,80]
  ],arch)
  loft('shell','up',[
    [0,106,72],[4,119,81],[16,124,84],[54,134,92,-1],[88,141,97,-1],[134,146,104,-2],
    [182,143,103,-5],[218,142,98,-7],[242,135,93,-8],[254,121,89,-7,0,-3],
    [266,102,84,-5,0,-6],[276,86,80,-3,0,-8],[279,82,78,-2,0,-9],[281,78,74,-2,0,-9]
  ],arch)
  loft('trim','up',[
    [255,80,74,-3,0,-9],[271,84,78,-3,0,-9],[276,86,80,-3,0,-9],
    [279,85,81,-2,0,-9],[294,65,65,0,0,-9],[295,56,56,0,0,-9]
  ],{steps:80,power:.97})
  for(const s of [1,-1] as const){
    loft('shell','up',[
      [118,24,6,94,50*s,-4,-3*s],[128,43,13,97,53*s,-4,-3*s],
      [150,56,20,100,55*s,-3,-2*s],[176,58,22,100,56*s,-2,-1*s],
      [202,56,18,95,57*s],[224,52,14,89,58*s],[240,44,10,83,58*s],
      [254,32,7,76,57*s],[264,18,4,66,55*s]
    ],{power:.94,steps:56,warp:(p)=>{p[2]-=p[0]*p[0]*.0024}})
    loft('shell','up',[
      [104,16,8,-108,61*s,0,5*s],[122,38,13,-111,61*s,0,8*s],
      [156,54,18,-111,60*s,0,7*s],[196,55,18,-108,60*s,0,4*s],
      [234,52,15,-103,60*s,0,7*s],[250,43,11,-98,58*s,0,6*s],
      [263,30,6,-91,55*s,0,4*s],[271,15,4,-83,50*s]
    ],{power:.78,steps:44,warp:(p)=>{p[2]+=p[0]*p[0]*.00215}})
  }
}

function runwayWaist(loft:Loft){
  loft('seal','up',[
    [-112,107,71],[-65,97,71,-1],[-25,87,69,-2],[20,85,68,-2],
    [68,93,70,-2],[108,103,70,2],[144,105,61,12],[168,97,50,22]
  ],{power:.94,steps:48})
  for(const [y,w,z] of [[-64,56,64],[0,64,63],[64,80,66]]){
    loft('shell','up',[
      [y,w*.7,6,z-3],[y+3,w*.9,10,z],[y+26,w,11.5,z],[y+65,w+8,11.5,z],[y+73,w+7,7.5,z]
    ],{power:.78,steps:56,warp:(p,u)=>{
      p[1]+=21*u*u
      p[2]-=.0025*p[0]*p[0]+4*u**6+(p[1]-y)*.03
    }})
  }
  for(const y of [-62,-15,32]){
    loft('graphite','up',[
      [y,48,6,-67],[y+3,65,9.5,-67],[y+34,74,10.5,-69],[y+46,70,8,-66],[y+52,56,4.5,-59]
    ],{power:.76,warp:(p,u)=>{p[1]+=22*u*u;p[2]+=.0022*p[0]*p[0]+5*Math.exp(-100*u*u)}})
  }
  for(const s of [1,-1] as const){
    loft('shell','up',[
      [-80,19,38,-8,88*s],[-46,22,54,-7,78*s],[10,20,51,-8,74*s],
      [60,22,49,-10,80*s],[92,19,43,-12,88*s],[104,10,28,-10,94*s]
    ],{power:.86,warp:(p,u,v)=>{p[0]-=s*16*v*v;p[1]+=12*s*u}})
  }
}

function runwayPelvis(loft:Loft){
  loft('seal','up',[
    [-152,38,44,7],[-124,84,82,-1],[-76,141,102,-9],[-28,147,100,-9],[18,124,84,-5],[36,104,72,-1]
  ],{power:.94,steps:48})
  loft('shell','up',[
    [-152,24,35,28],[-140,39,69,22],[-100,58,93,12],[-60,82,104,5],
    [-22,126,106,0],[-2,155,103,-3],[16,149,95,-4],[38,130,83,-5],[50,114,74,-4]
  ],{power:.92,steps:56,warp:(p,u,v)=>{p[1]+=24*u*u;p[2]-=Math.max(-v,0)*9}})
  loft('shell','up',[
    [-152,44,24,-62],[-130,94,50,-74],[-84,132,58,-82],
    [-34,152,50,-84],[12,138,34,-79],[38,112,18,-74]
  ],{power:.9,steps:56,warp:(p,u)=>{p[1]+=24*u*u;p[2]+=u*u*48}})
  for(const s of [1,-1] as const){
    loft('graphite','up',[
      [-150,42,46,15,82*s],[-122,58,78,13,82*s],[-62,67,87,10,83*s],
      [-32,66,84,9,83*s],[-18,58,77,9,83*s],[4,36,52,2,82*s]
    ],{power:.94,warp:(p,u)=>{p[1]+=u*36*s}})
  }
}

function runwayArm(loft:Loft,s:1|-1){
  loft('seal',s,[
    [-70,18,28],[-46,48,51],[-18,50,54],[18,46,50],[62,40,44],[118,34,37]
  ],{power:.94,steps:36,band:[-22,'shell']})
  loft('shell',s,[
    [56,29,34,0,1],[72,37,42,1,2],[126,38,44,3,3],
    [178,36,42,4,3],[220,32,37,2,2],[249,29,33,1,2,14],[258,24,28,0,1,16]
  ],{power:.95,steps:36})
  loft('shell',s,[
    [-40,15,24,-1,14],[-18,29,42,-2,19],[14,32,51,-3,19],
    [48,30,52,-3,20],[82,23,44,-1,25,1,8],[108,14,33,1,31,3,8],
    [122,7,21,3,33,3,5],[126,4,13,3,34,2,3]
  ],{power:.96,steps:40,warp:(p,_u,v)=>{p[1]-=12*v*v}})
}

function runwayForearm(loft:Loft,s:1|-1){
  loft('seal',s,[
    [-56,14,16],[-42,29,31],[-8,34,37],[27,33,35],[61,30,30],[86,23,23]
  ],{power:.92,warp:(p,u,v)=>{p[2]+=Math.max(-v,0)**6*9*Math.exp(-12*u*u)}})
  loft('graphite','up',[
    [25,16,16],[34,23,23],[39,21,21],[40,17,17],[38,15,15]
  ])
  loft('seal','up',[[36,12,12],[39,14,14],[41,11,11]])
  for(const x of [-28,-11,6,23]){
    const z=-35+.007*x*x
    loft('graphite',s,[
      [x-7,10,3,z],[x-5,14,4.5,z],[x+5,14,4.5,z],[x+7,10,3,z]
    ],{steps:20,power:.74,warp:(p,u)=>{p[2]+=7*u*u}})
  }
  loft('shell',s,[
    [32,24,24,-4,2,-9,-6],[38,35,34,-4,2,-11,-7],[70,38,39,-3,3],
    [104,35,36,-1,3],[168,28,29,0,1],[218,24,24],[246,24,25],[251,22,24]
  ],{power:.94,seams:[4,12],warp:(p,u)=>{p[1]+=Math.max(0,65-p[1])*u*u*.28}})
  loft('trim',s,[
    [227,23,23],[229,26,26],[248,27,27],[251,26,26],[252,21,22]
  ])
  loft('seal',s,[
    [240,17,18],[249,22,23],[265,21,21],[274,19,18],[283,11,13]
  ],{steps:24})
}

function runwayThigh(loft:Loft,s:1|-1){
  loft('shell','up',[
    [-394,40,46,-6,0,4,-9*s],[-390,49,55,-6,0,5,-9*s],
    [-344,52,58,-7,0,5,-5*s],[-274,64,73,-4,2*s],
    [-175,77,85,-1,3*s],[-95,84,91,-4,5*s,0,13*s],
    [-35,81,88,-6,6*s,0,26*s],[1,71,77,-6,7*s,0,36*s],
    [12,51,54,-5,7*s,0,30*s]
  ],{steps:52,power:.95,seams:[6*s,19*s],warp:(p,u,v)=>{
    p[1]+=Math.max(0,-320-p[1])*.36*Math.pow(Math.abs(v),10)
    p[2]+=Math.max(0,v)*3*Math.sin(-p[1]*Math.PI/400)*Math.cos((u*s+p[1]*.002)*3)
  }})
}

function runwayShin(loft:Loft,s:1|-1){
  loft('seal','up',[
    [-92,28,31,-5],[-61,40,44,-4],[-12,44,53,0],[36,44,51,0],[69,41,43],[94,25,27]
  ],{power:.9,warp:(p,u,v)=>{p[2]+=Math.max(-v,0)**6*11*Math.exp(-12*u*u)}})
  loft('graphite',s,[
    [34,22,25],[41,30,30],[47,27,27],[49,22,23],[47,19,19]
  ])
  loft('seal',s,[[45,14,14],[48,17,17],[50,15,15]])
  for(const y of [-56,-32,-8,16,40,64]){
    const z=-50+.0018*y*y
    loft('graphite','up',[
      [y-10,13,2.5,z],[y-8,17,4,z],[y+8,17,4,z],[y+10,13,2.5,z]
    ],{steps:24,power:.76,warp:(p,u)=>{p[2]+=6*u*u}})
  }
  loft('shell','up',[
    [-64,12,9,39],[-60,18,14,42],[-52,21,16,43],[-22,27,21,45],
    [-12,29,22,46],[0,30,22,46],[12,28,21,45],[35,24,17,43],
    [45,20,15,41],[50,14,11,39]
  ],{power:.62,steps:36,warp:(p,u)=>{p[2]-=Math.max(0,Math.abs(u)-.52)*18}})
  loft('shell','up',[
    [-403,31,34,-35,0,3],[-400,36,39,-35,0,3],
    [-365,34,38,-35],[-309,35,40,-36],[-240,42,54,-38,-1.5*s],
    [-173,55,70,-38,-3*s],[-121,57,69,-26,-3*s],[-78,51,57,-11],
    [-45,46,50,-3],[-37,37,40,-3]
  ],{steps:52,power:.95,seams:[7*s,18*s],warp:(p,_u,v)=>{
    p[1]-=Math.max(0,p[1]+106)*.48*Math.pow(Math.abs(v),7)
    p[2]+=Math.pow(Math.max(0,v),14)*5
  }})
  loft('seal','up',[
    [-441,20,23,-35],[-423,31,34,-35],[-392,31,34,-35],[-371,28,31,-35]
  ])
}
