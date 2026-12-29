import {BufferGeometry,Float32BufferAttribute,Matrix4,Quaternion,Vector3} from 'three'
import type {Draw,Mesh,MeshRange,SlotColor} from '@bungine/renderer'
import {createPose,forwardKinematics,type Pose} from '@bungine/renderer/animation'
import {createRig,type Kind} from './rig.ts'

// Millimetres in the joint frame. Horizontal sections run top to bottom,
// shoe sections run heel to toe and use the floor as the vertical datum.
type Section=[at:number,widthRadius:number,depthRadius:number,offset?:number,lateral?:number]
type Finish='shell'|'joint'|'trim'|'shoe'|'metal'

export function createCharacter(kind:Kind){
  const rig=createRig(kind),{skeleton,ball}=rig,pumps=kind==='female'
  const bind=forwardKinematics(skeleton.rest),world=createPose(skeleton)
  const positions:number[]=[],joints:number[]=[],weights:number[]=[],starts:number[]=[0]
  const faces:Record<Finish,number[]>={shell:[],joint:[],trim:[],shoe:[],metal:[]}
  const finishes:Record<Finish,SlotColor>={
    shell:{color:'#e8e6dc',roughness:.35},
    joint:{color:'#303840',roughness:.54},
    trim:{color:pumps?'#ea5837':'#2385ae',roughness:.31},
    shoe:{color:pumps?'#432b35':'#344959',roughness:pumps?.2:.52},
    metal:{color:'#88939c',roughness:.27,metallic:.72}
  }
  const rounded=(n:number)=>Math.sign(n)*Math.sqrt(Math.abs(n))
  function loft(bone:string,finish:Finish,sections:Section[],steps=24,shoe=false){
    const joint=skeleton.index(bone),indices=faces[finish]
    const tip=shoe?skeleton.index(bone.replace('Ankle','Toe')):joint
    const x=bind.translations[3*joint],y=bind.translations[3*joint+1],z=bind.translations[3*joint+2]
    for(const [row,[at,width,depth,offset=0,lateral=0]] of sections.entries()){
      const start=positions.length/3
      const toeWeight=shoe?Math.min(1,Math.max(0,(at-ball[2]*1000+12)/24)):0
      const cap=row===0||row===sections.length-1
      for(let j=0;j<steps+(cap?1:0);j++){
        const a=2*Math.PI*j/steps
        // Squarer trainer cross-sections seat the upper in the sole.
        const u0=Math.cos(a),v0=Math.sin(a),trainer=shoe&&!pumps
        const u=lateral+(j===steps?0:(trainer?rounded(u0):u0)*width)
        const v=offset+(j===steps?0:(trainer?rounded(v0):v0)*depth)
        positions.push(x+u/1000,shoe?v/1000:y+at/1000,z+(shoe?at:v)/1000)
        if(toeWeight<1){joints.push(joint);weights.push(1-toeWeight)}
        if(toeWeight>0){joints.push(tip);weights.push(toeWeight)}
        starts.push(joints.length)
        if(j===steps)break
        const i=start+j,k=start+(j+1)%steps
        if(row){
          const prev=steps+(row===1?1:0)
          indices.push(i-prev,k-prev,i,i,k-prev,k)
        }
        if(cap)indices.push(start+steps,...(row?[i,k]:[k,i]))
      }
    }
  }
  function hub(name:string,r:number){
    loft(name,'joint',Array.from({length:11},(_,i):Section=>{
      const a=Math.PI*(i+.25)/10.5
      return [r*Math.cos(a),r*Math.sin(a),r*Math.sin(a)]
    }),16)
  }

  loft('pelvis','shell',pumps?
    [[87,126,87],[81,137,95],[39,161,112,-6],[0,168,117,-11],[-43,154,105,-12],[-85,98,75],[-94,51,53]]:
    [[94,137,91],[85,150,98],[18,164,112,-8],[-36,153,107,-13],[-76,117,84],[-92,51,56]])
  loft('spine','joint',pumps?
    [[161,103,72],[119,119,88],[65,115,85],[16,107,79],[-44,120,86],[-90,119,82]]:
    [[177,121,82],[125,143,97],[48,131,91],[0,128,88],[-70,137,92]])
  loft('pelvis','trim',[[84,pumps?131:150,99],[72,pumps?144:155,102],[66,pumps?144:155,102]])
  loft('chest','shell',pumps?
    [[218,57,61],[206,89,72,-6],[181,157,85,-7],[157,168,91,-3],[118,155,108,8],[98,151,111,10],[83,145,111,11],[67,140,107,10],[52,135,102,8],[27,129,91],[0,119,88],[-22,109,84]]:
    [[238,68,73],[218,130,89,-6],[195,187,105,-7],[169,202,113,-4],[127,194,123,1],[90,184,123,4],[50,165,112],[5,147,101],[-24,139,94]])
  loft('neck','joint',[[127,43,48,4],[56,47,50,2],[0,55,56],[-24,59,59]])
  loft('neck','metal',[[17,57,56],[9,61,63],[1,62,64]])
  loft('head','shell',[[193,14,21,-11],[189,35,49,-10],[179,54,73,-9],[164,68,88,-8],
    [142,77,98,-8],[111,81,101,-7],[80,78,98,-4],[48,71,87,2],[25,61,70,14],[7,48,51,29],[-1,33,32,42]])
  loft('jaw','shell',[[35,57,37,14],[7,52,44,10],[-11,43,40,12],[-22,28,27,21],[-25,16,21,26]])
  loft('head','joint',[[103,76,77,19],[97,80,82,18],[69,79,84,16],[61,71,79,17]])
  for(const side of ['left','right']){
    const s=side==='left'?1:-1
    loft(side+'Eye','trim',[[6,7,4,14],[2,15,5,14],[-3,14,5,14],[-5,7,4,14]],12)
    const hip=side+'Hip',knee=side+'Knee',ankle=side+'Ankle'
    hub(hip,pumps?72:78)
    loft(hip,'shell',pumps?
      [[3,62,79,-10],[-32,78,96,-9],[-89,82,98,-5],[-145,79,94],[-238,70,80,6],[-340,54,64,6],[-404,47,55,4],[-420,41,46,4]]:
      [[4,72,82,-9],[-51,91,101,-8],[-122,93,104,-1],[-182,88,101,4],[-234,81,92,7],[-333,62,73,6],[-404,55,64,5],[-428,48,52,5]])
    hub(knee,pumps?47:54)
    loft(knee,'shell',pumps?
      [[-22,41,45],[-60,46,53,-4],[-121,54,64,-14],[-164,53,63,-17],[-220,45,54,-16],[-300,32,39,-10],[-370,26,30,-4],[-413,28,31]]:
      [[-21,49,53],[-68,55,60,-5],[-119,62,70,-13],[-162,63,72,-16],[-211,56,66,-17],[-277,42,50,-14],[-361,33,39,-6],[-408,35,37]])
    hub(ankle,pumps?31:37)

    const shoulder=side+'Shoulder',elbow=side+'Elbow',wrist=side+'Wrist'
    hub(shoulder,pumps?51:64)
    loft(shoulder,'shell',pumps?
      [[58,15,18],[49,42,49],[22,57,61,0,s*5],[-18,58,63,0,s*10],[-64,51,57,0,s*15],[-153,43,51,0,s*23],[-245,33,39,0,s*32],[-271,30,33,0,s*34]]:
      [[71,17,23],[59,51,55],[30,72,72,0,s*6],[-18,74,78,0,s*11],[-74,64,69,0,s*16],[-159,58,67,0,s*23],[-235,47,56,0,s*29],[-301,37,42,0,s*34]])
    hub(elbow,pumps?35:42)
    loft(elbow,'shell',pumps?
      [[-16,31,35],[-57,38,42,0,s*3],[-105,35,40,1,s*5],[-186,24,32,0,s*9],[-226,20,27,0,s*11]]:
      [[-18,38,42],[-63,47,52,1,s*3],[-106,44,50,3,s*5],[-208,29,37,0,s*9],[-248,24,31,0,s*11]])
    loft(wrist,'trim',[[31,26,32],[15,25,31],[12,23,29]])
    hub(wrist,23)
    loft(wrist,'shell',[[1,17,24],[-24,21,33],[-59,21,43],[-86,15,39],[-94,12,34]],16)
    loft(side+'Thumb','shell',[[7,11,12],[-19,11,12,12,-s*4],[-46,9,9,20,-s*7],[-54,4,4,21,-s*8]],12)
    for(const [i,finger] of ['Index','Middle','Ring','Little'].entries()){
      const name=side+finger,len=[37,43,38,25][i]
      loft(name,'shell',[[9,8,9],[-12,9,9],[-39,8,8,0,-s*3]],12)
      loft(name+'Tip','shell',[[3,8,8,0,-s*3],[-len+5,7,7,0,-s*12],[-len,3,4,0,-s*14]],12)
    }

    if(pumps){
      loft(ankle,'shell',[[-37,15,12,129],[-23,29,30,127],[2,33,41,126],[30,32,38,108],
        [62,34,30,79],[98,42,23,47],[130,44,14,28],[169,23,9,21]],24,true)
      loft(ankle,'shoe',[[-46,9,15,122],[-40,24,27,120],[-20,35,29,117],[1,36,19,105],
        [40,32,9,75],[78,38,8,35],[108,46,10,15],[127,48,17,17],[145,44,19,19],[173,30,15,15],
        [208,9,7,7],[215,3,4,8]],24,true)
      loft(ankle,'trim',[[-57,30,27,-16],[-76,20,19,-16],[-98,10,11,-17],[-136,5,6,-17],[-156,5,5,-17]],16)
    }else{
      loft(ankle,'shoe',[[-73,11,25,61],[-60,39,44,65],[-30,50,48,70],[0,52,49,70],[39,51,47,68],
        [94,55,33,50],[143,58,27,42],[184,51,23,40],[211,31,19,39],[219,9,9,36]],24,true)
      loft(ankle,'trim',[[-77,11,6,23],[-59,43,17,17],[-12,55,17,17],[70,53,12,17],[118,60,15,15],
        [143,60,15,15],[185,54,15,15],[218,24,15,15],[223,9,6,16]],24,true)
    }
  }

  const ranges:MeshRange[]=[],indices:number[]=[]
  for(const [slot,list] of Object.entries(faces)){
    ranges.push({slot,firstIndex:indices.length,indexCount:list.length})
    for(const index of list)indices.push(index)
  }
  const geometry=new BufferGeometry()
  geometry.setAttribute('position',new Float32BufferAttribute(positions,3))
  geometry.setIndex(indices)
  geometry.computeVertexNormals()
  const normals=geometry.getAttribute('normal').array
  const rest=new Float32Array(positions.length*2)
  for(let i=0;i<positions.length;i+=3){
    rest.set(positions.slice(i,i+3),2*i)
    rest.set(normals.subarray(i,i+3),2*i+3)
  }
  const source={rest,starts:new Uint32Array(starts),weights:new Float32Array(weights),joints:new Uint16Array(joints),stride:6}
  const palette=new Float32Array(16*skeleton.names.length),id='study-'+kind
  const mesh:Mesh={id,skin:{source,palette,center:[0,0,0],span:1},vertices:new Float32Array(),
    mobility:'dynamic',deformation:'skeletal',castShadow:true,revision:0,
    slots:Object.keys(faces),size:[1,2,1],center:[0,1,0],
    lods:[{indices:new Uint32Array(indices),ranges,error:0}]}
  const draw:Draw={id,mesh:id,p:[0,0,0],s:[1,1,1],color:'#ffffff',slotColors:finishes}
  const matrix=new Matrix4(),q=new Quaternion(),p=new Vector3(),scale=new Vector3()
  const inverseBind=skeleton.names.map((_,i)=>new Matrix4().makeTranslation(p.fromArray(bind.translations,i*3).negate()))
  function update(pose:Pose){
    forwardKinematics(pose,world)
    for(let i=0;i<inverseBind.length;i++){
      p.fromArray(world.translations,i*3)
      q.fromArray(world.rotations,i*4)
      scale.fromArray(world.scales,i*3)
      matrix.compose(p,q,scale).multiply(inverseBind[i]).toArray(palette,i*16)
    }
    mesh.revision!++
  }
  update(skeleton.rest)
  return {...rig,mesh,draw,update,model:world}
}
