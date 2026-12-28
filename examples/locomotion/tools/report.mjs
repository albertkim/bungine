export function report({fps,frames,issues}){
  // Store each metric once with its samples, including holes in sparse captures.
  const keys=new Set()
  for(const {values} of frames)for(const key of Object.keys(values))keys.add(key)
  const columns=Array.from(keys,key=>[key,frames.map(frame=>frame.values[key])])
  const data=JSON.stringify({fps,clips:frames.map(frame=>frame.clip),columns,issues}).replaceAll('<','\\u003c')
  return `<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<link rel="icon" href="data:,">
<title>Locomotion diagnostics · Bungine</title>
<style>
* { box-sizing:border-box }
:root { color-scheme:dark; background:#0c1b31; color:#bbcade; font:600 14px/1.4 system-ui,sans-serif; font-variant-numeric:tabular-nums; --gold:#ffda71; --coral:#ff7652 }
body { max-width:1500px; margin:auto; padding:clamp(12px,3vw,44px) }
small { text-transform:uppercase; letter-spacing:.16em }
h1 { margin:2px 0 12px; color:white; letter-spacing:-.05em; font-size:clamp(24px,3vw,38px) }
h1::before { content:""; display:inline-block; margin:0 .54em 0 .12em; background:var(--coral); width:.16em; height:.75em; transform:skew(-19deg); box-shadow:.24em 0 var(--coral) }
header { position:sticky; top:0; z-index:1; background:#0c1b31; padding:10px 0 }
nav,section,div { display:flex; flex-wrap:wrap; align-items:center; gap:8px }
nav { margin-bottom:10px }
input,select { color:white; background:#203552; border:0; border-radius:5px; padding:8px; font:inherit; min-height:38px; max-width:100% }
select,input[type=range] { cursor:pointer }
:focus-visible { outline:2px solid var(--gold); outline-offset:2px }
#issue { flex:1; min-width:100px; color:var(--gold) }
#group { margin-right:auto }
#frame { width:6em }
#scrub { flex-basis:100%; padding:0; margin:0; accent-color:var(--coral) }
#clip { color:white; overflow-wrap:anywhere }
article { border-top:1px solid #304561; padding:10px 0; color:white }
output { color:var(--gold); margin-left:auto; font-size:16px }
canvas { display:block; width:100%; height:108px; touch-action:pan-y; cursor:crosshair }
figure { position:relative; margin:0 }
figure::after { content:""; position:absolute; left:var(--cursor); inset-block:8px 22px; width:1px; background:var(--gold); pointer-events:none }
p { font-weight:400; margin:6px 0; max-width:85ch }
@media(max-width:600px) { #group { width:100% } }
</style>
<small>Bungine · Locomotion Lab</small>
<h1>Motion diagnostics</h1>
<div id="summary"></div>
<p>Drag across a plot to inspect a frame. Jump to issue selects the peak of a flagged interval. Each plot has its own scale. Gaps indicate missing samples.</p>
<p>Estimated overlap uses capsule proxies for body parts. The estimated body centre approximates the centre of mass.</p>
<header>
  <nav>
    <select id="group" aria-label="Metric group"></select>
    <select id="issue" aria-label="Jump to issue"></select>
    <label>Zoom <select id="zoom"><option value="0">Full run</option><option value="10">10 s</option><option value="2">2 s</option><option value="0.5">0.5 s</option></select></label>
  </nav>
  <section>
    <label>Frame <input type="number" min="0" id="frame"></label>
    <span id="time"></span><span id="clip"></span>
    <input type="range" min="0" id="scrub" aria-label="Selected frame">
  </section>
</header>
<main id="plots"></main>
<script>(${inspectMotion})(${data})</script>
</html>`
}

function inspectMotion({fps,clips,columns,issues}){
  const el=id=>document.getElementById(id)
  const group=el('group'),issue=el('issue'),zoom=el('zoom'),plots=el('plots')
  const scrub=el('scrub'),frame=el('frame'),last=clips.length-1
  const format=n=>n==null?'No sample':String(+n.toPrecision(5))
  frame.max=scrub.max=last
  const groups=Map.groupBy(columns,([key])=>key.split(' / ')[0])
  for(const name of groups.keys())group.add(new Option(name,name))
  if(groups.has('Support'))group.value='Support'
  issue.add(new Option(issues.length?'Jump to issue':'No issues',''))
  issue.disabled=!issues.length
  issues.sort((a,b)=>a.frame-b.frame)
  // Jump to the worst frame of each continuous run, keeping the raw samples in JSON.
  const runs=[],latest=new Map()
  for(const item of issues){
    const key=item.kind+' '+item.bone
    let run=latest.get(key)
    if(!run||item.frame>run.end+1){
      run={end:item.frame,peak:item}
      latest.set(key,run)
      runs.push(run)
    }
    run.end=item.frame
    if(item.value>run.peak.value)run.peak=item
  }
  const peaks=runs.map(r=>r.peak).sort((a,b)=>a.frame-b.frame)
  el('summary').textContent=[clips.length+' frames',fps+' fps',columns.length+' metrics',peaks.length+' flagged intervals'].join(' · ')
  peaks.forEach(({frame,kind,bone,value,limit},i)=>{
    issue.add(new Option(`#${frame} · ${kind} · ${bone} · ${format(value)} (limit ${format(limit)})`,i))
  })

  let current=0,start=0,end=last,rows=[]
  const left=74,right=24
  const fraction=i=>(i-start)/Math.max(1,end-start)
  function draw({canvas,samples},width){
    const height=canvas.clientHeight,scale=devicePixelRatio
    canvas.width=width*scale
    canvas.height=height*scale
    const ctx=canvas.getContext('2d')
    ctx.scale(scale,scale)
    const x=i=>left+fraction(i)*(width-left-right)
    const values=samples.slice(start,end+1).filter(Number.isFinite)
    const low=Math.min(...values),high=Math.max(...values)
    const y=n=>high===low?height/2-7:height-24-(n-low)/(high-low)*(height-34)
    ctx.font='12px system-ui'
    const ticks=Math.max(1,Math.min(end-start,Math.floor((width-left-right)/100)))
    for(let t=0;t<=ticks;t++){
      const i=Math.round(start+(end-start)*t/ticks)
      ctx.fillStyle='#273b55'
      ctx.fillRect(x(i),8,1,height-30)
      ctx.fillStyle='#bbcade'
      ctx.textAlign=t===ticks?'right':'center'
      ctx.fillText((i/fps).toFixed(2)+' s',x(i),height-4)
    }
    if(!values.length)return
    ctx.textAlign='right'
    for(const n of new Set([high,low])){
      ctx.fillText(format(n),left-8,y(n)+4,left-10)
      ctx.fillStyle='#273b55'
      ctx.fillRect(left,y(n),width-left-right,1)
      ctx.fillStyle='#bbcade'
    }
    ctx.strokeStyle='#67dfda'
    ctx.lineWidth=1.6
    ctx.lineCap='round'
    ctx.beginPath()
    for(let i=start;i<=end;i++){
      const n=samples[i]
      if(n==null)continue
      if(i===start||samples[i-1]==null)ctx.moveTo(x(i),y(n))
      ctx.lineTo(x(i),y(n))
    }
    ctx.stroke()
  }

  // Reuse the plotted curves while scrubbing inside the visible window.
  function select(i,recenter=false){
    current=Math.max(0,Math.min(last,Math.round(i)))
    scrub.value=frame.value=current
    el('clip').textContent=clips[current]
    el('time').textContent=(current/fps).toFixed(3)+' s'
    if(peaks[issue.value]?.frame!==current)issue.value=''
    const width=plots.clientWidth
    if(recenter||current<start||current>end){
      const span=Math.min(last,Math.round(+zoom.value*fps)||last)
      start=Math.max(0,Math.min(last-span,current-Math.floor(span/2)))
      end=start+span
      for(const row of rows)draw(row,width)
    }
    plots.style.setProperty('--cursor',left+fraction(current)*(width-left-right)+'px')
    for(const row of rows)row.output.textContent=format(row.samples[current])
  }

  function showGroup(i){
    plots.replaceChildren()
    rows=groups.get(group.value).map(([key,samples])=>{
      const article=document.createElement('article')
      article.innerHTML='<div><span></span><output></output></div><figure><canvas></canvas></figure>'
      const canvas=article.querySelector('canvas'),output=article.querySelector('output')
      const name=key.slice(group.value.length+3)
      article.querySelector('span').textContent=name
      canvas.setAttribute('aria-label',name)
      function point(e){
        const rect=canvas.getBoundingClientRect()
        const f=Math.min(1,Math.max(0,(e.clientX-rect.left-left)/(rect.width-left-right)))
        select(start+f*(end-start))
      }
      canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);point(e)}
      canvas.onpointermove=e=>{if(canvas.hasPointerCapture(e.pointerId))point(e)}
      plots.append(article)
      return {canvas,output,samples}
    })
    select(i,true)
  }
  group.onchange=()=>showGroup(current)
  zoom.onchange=()=>select(current,true)
  frame.onchange=()=>select(+frame.value)
  scrub.oninput=()=>select(+scrub.value)
  issue.onchange=()=>{
    const item=peaks[issue.value]
    if(!item)return
    const name=item.kind==='estimated overlap'?'Estimated overlap':
      ['penetration','slide','drift'].includes(item.kind)?'Contacts':item.bone
    if(groups.has(name)){
      group.value=name
      showGroup(item.frame)
    }else{
      select(item.frame,true)
    }
  }
  window.onresize=()=>select(current,true)
  showGroup(0)
}
