export type Group={name:string,start:number,end:number,raw?:boolean}
type SearchOptions={
  eligible?:(index:number)=>boolean
  continuation?:number
  transitionCost?:number
  diagnostics?:boolean
}
type Result={index:number,cost:number,costs?:Record<string,number>}

// Normalize by total group variance. Ignore constant groups and cap the influence of noise.
function inverseVariance(data:Float32Array,stride:number,start:number,end:number){
  let sum=0
  for(let i=start;i<end;i++){
    let mean=0,count=0
    for(let j=i;j<data.length;j+=stride){
      const delta=data[j]-mean
      count++
      mean+=delta/count
      sum+=delta*(data[j]-mean)
    }
  }
  return sum>0?Math.min(data.length/stride/sum,1e6):0
}

function distance(data:Float32Array,row:number,query:Float32Array,start:number,end:number){
  let sum=0
  for(let i=start;i<end;i++){
    const delta=data[row+i]-query[i]
    sum+=delta*delta
  }
  return sum
}

export function weight(value=1){
  if(!Number.isFinite(value)||value<0)throw new RangeError('Motion weights must be finite and nonnegative')
  return value
}

// Bound consecutive frames. A query outside a block pays at least its distance to the box.
function frameBounds(data:Float32Array,stride:number,block:number){
  const bounds=new Float32Array(2*stride*Math.ceil(data.length/stride/block))
  for(let start=0;start<data.length;start+=block*stride){
    const base=2*start/block
    const end=Math.min(start+block*stride,data.length)
    for(let j=0;j<stride;j++){
      let min=Infinity,max=-Infinity
      for(let k=start+j;k<end;k+=stride){
        min=Math.min(min,data[k])
        max=Math.max(max,data[k])
      }
      bounds[base+j]=min
      bounds[base+j+stride]=max
    }
  }
  return bounds
}

export function createScorer(data:Float32Array,stride:number,groups:readonly Group[],indexed=false){
  const size=data.length/stride
  const scales=groups.map(({start,end,raw})=>raw?1:inverseVariance(data,stride,start,end))
  const factors=new Float64Array(groups.length)
  const block=16,large=block*8
  const smallBoxes=indexed?frameBounds(data,stride,block):null
  const largeBoxes=indexed?frameBounds(data,stride,large):null
  function skip(boxes:Float32Array,base:number,query:Float32Array,total:number,best:number){
    for(let g=0;g<groups.length;g++){
      if(!factors[g])continue
      const {start,end}=groups[g]
      let sum=0
      for(let j=start;j<end;j++){
        const x=query[j]
        const d=Math.max(0,boxes[base+j]-x,x-boxes[base+j+stride])
        sum+=d*d
      }
      total+=sum*factors[g]
      if(total>=best)return true
    }
    return false
  }
  function score(query:Float32Array,row:number,total:number,limit:number,costs?:Record<string,number>){
    for(let g=0;g<groups.length;g++){
      const {name,start,end}=groups[g]
      const cost=factors[g]?distance(data,row,query,start,end)*factors[g]:0
      if(costs)costs[name]=cost
      total+=cost
      if(total>=limit&&!costs)break
    }
    return total
  }
  return {
    search(query:Float32Array,weights:Readonly<Record<string,number|undefined>>,options:SearchOptions={}):Result|null{
      const {eligible,continuation,transitionCost=0,diagnostics}=options
      const penalty=weight(transitionCost)
      for(let g=0;g<groups.length;g++){
        factors[g]=weight(weights[groups[g].name])*scales[g]
        if(!Number.isFinite(factors[g]))throw new RangeError('Motion weight overflow')
      }
      // Score the continuation first so strict comparisons preserve it on ties.
      const current=continuation!==undefined&&continuation>=0&&continuation<size&&
        (!eligible||eligible(continuation))?continuation:-1
      const transition=current<0?0:penalty
      let index=current,cost=current<0?Infinity:score(query,current*stride,0,Infinity)
      for(let i=0;i<size&&cost>transition;i++){
        if(smallBoxes&&largeBoxes&&i%block===0&&cost<Infinity){
          if(i%large===0&&skip(largeBoxes,2*i*stride/large,query,transition,cost)){
            i+=large-1
            continue
          }
          if(skip(smallBoxes,2*i*stride/block,query,transition,cost)){
            i+=block-1
            continue
          }
        }
        if(i===continuation||eligible&&!eligible(i))continue
        const candidate=score(query,i*stride,transition,cost)
        if(index<0||candidate<cost){
          index=i
          cost=candidate
        }
      }
      if(index<0)return null
      if(!Number.isFinite(cost))throw new RangeError('Motion cost overflow')
      if(!diagnostics)return {index,cost}
      const costs={transition:index===current?0:transition}
      score(query,index*stride,costs.transition,Infinity,costs)
      return {index,cost,costs}
    },
  }
}
