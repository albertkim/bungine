import type {Chart} from '../../../runtime/renderer/src/bakedLighting.ts'
import type {Sample} from './solver.ts'

type Tile={w:number,h:number,chart:Chart,x:number,y:number,paint:(put:(x:number,y:number,sample:Sample)=>void)=>void}
const gutter=2
export function atlas(limit:number){
  const tiles:Tile[]=[]
  let area=0
  function add(w:number,h:number,paint:Tile['paint']){
    area+=(w+2*gutter)*(h+2*gutter)
    if(!Number.isSafeInteger(area)||w<2||h<2||area>limit*limit||Math.max(w,h)+2*gutter>limit)
      throw Error('Lightmap budget exceeded. Reduce texel density or split the scene.')
    const chart:Chart=[0,0,0,0]
    tiles.push({w,h,paint,chart,x:0,y:0})
    return chart
  }
  function render(r8:boolean){
    tiles.sort((a,b)=>b.h-a.h||b.w-a.w)
    let width=Math.max(1,Math.ceil(Math.sqrt(area)))
    for(const tile of tiles)width=Math.max(width,tile.w+2*gutter)
    let height=1
    for(;;){
      let x=0,y=0,row=0
      for(const t of tiles){
        if(x+t.w+2*gutter>width){y+=row;x=row=0}
        t.x=x+gutter
        t.y=y+gutter
        x+=t.w+2*gutter
        row=Math.max(row,t.h+2*gutter)
      }
      height=Math.max(1,y+row)
      if(height<=limit)break
      if(width===limit)throw Error('Cannot pack lightmap atlas within budget')
      width=Math.min(limit,width*2)
    }
    const channels=r8?1:4
    const pixels=r8?new Uint8Array(width*height).fill(255):new Uint16Array(width*height*4)
    const hdr=pixels instanceof Uint16Array?new Float16Array(pixels.buffer):undefined
    // Fully occluded texels are valid even when every channel is zero.
    const covered=new Uint8Array(width*height)
    for(const t of tiles){
      const {x,y,w,h,chart}=t
      chart[0]=(w-1)/width
      chart[1]=(h-1)/height
      chart[2]=(x+.5)/width
      chart[3]=(y+.5)/height
      t.paint((u,v,{color:c,visibility})=>{
        const pixel=(v+y)*width+u+x
        covered[pixel]=1
        if(!hdr){
          pixels[pixel]=Math.round(visibility*255)
          return
        }
        const i=4*pixel
        for(let k=0;k<3;k++){
          if(!Number.isFinite(c[k]))throw Error('Nonfinite lighting sample')
          hdr[i+k]=Math.min(65504,Math.max(0,c[k]))
        }
        hdr[i+3]=visibility
      })
      // Grow each UV island into empty texels one ring per pass, including the outer gutter.
      for(let pass=0;pass<gutter;pass++){
        const copies:number[]=[]
        for(let v=y-gutter;v<y+h+gutter;v++)for(let u=x-gutter;u<x+w+gutter;u++){
          const i=v*width+u
          if(covered[i])continue
          for(let dy=-1;dy<=1;dy++)for(let dx=-1;dx<=1;dx++){
            if(u+dx<x-gutter||u+dx>=x+w+gutter||v+dy<y-gutter||v+dy>=y+h+gutter)continue
            const j=i+dy*width+dx
            if(covered[j]){copies.push(i,j);dy=2;break}
          }
        }
        for(let k=0;k<copies.length;k+=2){
          const i=copies[k],j=copies[k+1]
          covered[i]=1
          pixels.copyWithin(i*channels,j*channels,(j+1)*channels)
        }
      }
    }
    return {width,height,pixels}
  }
  return {add,render}
}
