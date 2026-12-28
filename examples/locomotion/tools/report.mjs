import {buildSync} from 'esbuild'
import {fileURLToPath} from 'node:url'
import {gzipSync} from 'node:zlib'

// Bundle once for all scenarios. The report opens directly from disk.
const viewer=buildSync({entryPoints:[fileURLToPath(new URL('./strip.mjs',import.meta.url))],
  bundle:true,write:false,minify:true,format:'iife',globalName:'poseStrip'}).outputFiles[0].text

export function report({style,fps,frames,incidents,scenario,scenarios},poses){
  // Store each metric once with its samples, including holes in sparse captures.
  const keys=new Set()
  for(const {values} of frames)for(const key of Object.keys(values))keys.add(key)
  const columns=Array.from(keys,key=>[key,frames.map(frame=>frame.values[key])])
  const timeline=frames.map(({clip,support,events,prop})=>({clip,support,events,prop}))
  const data=JSON.stringify({style,fps,timeline,columns,incidents,scenario,scenarios}).replaceAll('<','\\u003c')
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
a { color:#67dfda }
a[aria-current] { color:var(--gold); text-decoration:none }
input,select { color:white; background:#203552; border:0; border-radius:5px; padding:8px; font:inherit; min-height:38px; max-width:100% }
select,input[type=range] { cursor:pointer }
:focus-visible { outline:2px solid var(--gold); outline-offset:2px }
#issue { flex:1; min-width:180px; color:var(--gold) }
#evidence { color:white; font-weight:600; max-width:none; overflow-wrap:anywhere }
#group { margin-right:auto }
#frame { width:6em }
#scrub { flex-basis:100%; padding:0; margin:0; accent-color:var(--coral) }
#clip,#contacts { color:white; overflow-wrap:anywhere }
article { border-top:1px solid #304561; padding:10px 0; color:white }
output { color:var(--gold); margin-left:auto; font-size:16px }
canvas { display:block; width:100%; height:108px; touch-action:pan-y; cursor:crosshair }
figure { position:relative; margin:0 }
figure::after { content:""; position:absolute; left:var(--cursor); inset-block:8px 22px; width:1px; background:var(--gold); pointer-events:none }
p { font-weight:400; margin:6px 0; max-width:85ch }
@media(max-width:600px) { #issue { flex-basis:100%; order:-1 } }
@media(max-height:520px),(max-width:600px) { header { position:static } }
#strip { overflow-x:auto; margin:10px 0 14px }
#strip canvas { width:100%; min-width:840px; height:auto; cursor:pointer; touch-action:auto }
#angles { margin-top:12px }
#angles label { display:flex; align-items:center; gap:5px }
#angles a { margin-left:auto }
#angles span { color:#67dfda }
#angles b { color:#ff927e }
</style>
<small>Bungine · Locomotion Lab · ${style==='heels'?'Runway':'Athletic'}</small>
<h1>Motion diagnostics</h1>
<nav id="scenarios" aria-label="Scenarios"></nav>
<div id="summary"></div>
<p>Choose a type to jump to its highest peak. Scores are threshold multiples. Coordination adds the fraction of expected response missing. Stage changes are clues to investigate. Gold shading marks the interval. Select a pose or drag across a plot to inspect nearby frames. Each plot has its own scale. Gaps indicate missing samples.</p>
<p>The strip uses the runner mesh and simplified scenery. Ground clearance and speed suggest support. Body overlap and balance are estimates.</p>
<header>
  <nav>
    <select id="group" aria-label="Metric group"></select>
    <select id="kind" aria-label="Incident type"><option value="">All types</option></select>
    <select id="issue" aria-label="Ranked incidents"></select>
    <label>Zoom <select id="zoom"><option value="0">Full run</option><option value="10">10 s</option><option value="2">2 s</option><option value="0.5">0.5 s</option></select></label>
  </nav>
  <section>
    <label>Frame <input type="number" min="0" id="frame"></label>
    <span id="time"></span><span id="clip"></span><span id="contacts"></span>
    <input type="range" min="0" id="scrub" aria-label="Selected frame">
  </section>
</header>
<section id="angles">
  <label>View <select id="angle"><option value="-70">Three-quarter</option><option value="-90">Side</option><option value="90">Opposite side</option><option value="0">Front</option><option value="180">Back</option></select></label>
  <label>Spacing <select id="spacing"><option value="1">1 frame</option><option value="3" selected>3 frames</option><option value="6">6 frames</option></select></label>
  <label><input id="bones" type="checkbox" checked> Skeleton</label>
  <span>Left</span><b>Right</b>
  <label><input id="balance" type="checkbox" checked> Balance</label>
  <a id="save" hidden>Save PNG</a>
</section>
<div id="strip"><canvas id="poses" aria-label="Pose samples around the selected frame"></canvas></div>
<p>Gold marks the estimated centre of mass including the carried load. The dotted line drops to the support plane. The white ring shows where momentum carries the centre in a simple pendulum model. Select Balance for velocities and margins. A negative margin during a step can be normal.</p>
<p>Coordination compares joint excursions with extra time for anticipation and follow-through. A braced hold can intentionally limit the response.</p>
<p id="notice" role="status"></p>
<p id="evidence" aria-live="polite"></p>
<figure><canvas id="timeline" aria-label="Clips, support and contact changes"></canvas></figure>
<nav id="nearby" aria-label="Related incidents"></nav>
<main id="plots"></main>
<script>${viewer.replaceAll('</script','<\\/script')}</script>
<script>(${inspectMotion})(${data},'${gzipSync(poses).toString('base64')}')</script>
</html>`
}

function inspectMotion({style,fps,timeline,columns,incidents=[],scenario,scenarios=[]},poses){
  const el=id=>document.getElementById(id)
  const group=el('group'),issue=el('issue'),zoom=el('zoom'),plots=el('plots')
  const scrub=el('scrub'),frame=el('frame'),last=timeline.length-1
  const track=el('timeline'),supports=[...new Set(timeline.flatMap(t=>t.support??[]))].sort()
  track.style.height=94+supports.length*20+'px'
  for(const {name,href} of scenarios){
    const link=document.createElement('a')
    link.textContent=name
    link.href=href
    if(name===scenario)link.setAttribute('aria-current','page')
    el('scenarios').append(link)
  }
  const format=n=>n==null?'No sample':String(+n.toPrecision(5))
  frame.max=scrub.max=last
  const groups=Map.groupBy(columns,([key])=>key.split(' / ')[0])
  for(const name of groups.keys())group.add(new Option(name,name))
  if(groups.has('Motion'))group.value='Motion'
  issue.add(new Option(incidents.length?'Jump to incident':'No incidents',''))
  issue.disabled=!incidents.length
  el('summary').textContent=[scenario,timeline.length+' frames',fps+' fps',columns.length+' metrics',incidents.length+' incidents'].filter(Boolean).join(' · ')
  const filter=el('kind')
  for(const [kind,list] of Map.groupBy(incidents,i=>i.kind))filter.add(new Option(kind+' ('+list.length+')',kind))
  filter.onchange=()=>{
    let first=''
    for(const option of Array.from(issue.options).slice(1)){
      option.hidden=!!filter.value&&incidents[+option.value-1].kind!==filter.value
      if(!option.hidden&&!first)first=option.value
    }
    if(first)location.hash='incident='+first
  }
  incidents.forEach(({frame,kind,bone,score,clip},i)=>{
    issue.add(new Option(['#'+(i+1),kind,bone,format(score)+(kind==='low coordination'?' score':'×'),clip,'frame '+frame].join(' · '),i+1))
  })

  let current=0,start=0,end=last,rows=[]
  let updateStrip
  poseStrip.create(poses,timeline,scenario,i=>select(i),new Map(columns),style).then(update=>{
    updateStrip=update
    update(current)
  }).catch(error=>{el('notice').textContent='Could not draw poses. '+error.message})
  const left=74,right=24
  const fraction=i=>(i-start)/Math.max(1,end-start)
  function drawTimeline(ctx,x){
    const labels=['Clip',...supports,'Touchdown','Liftoff']
    labels.forEach((label,row)=>{
      ctx.fillStyle='#bbcade'
      ctx.fillText(label,0,21+row*20,left-6)
      ctx.fillStyle='#203552'
      ctx.fillRect(left,8+row*20,x(end)-left,16)
    })
    const edge=i=>i<=start?left:i>end?x(end):Math.round((x(i)+x(i-1))/2)
    for(let i=start,first=start,band=0;i<=end;i++){
      const {clip,support,events}=timeline[i]
      if(i===end||clip!==timeline[i+1].clip){
        const w=edge(i+1)-edge(first)
        ctx.fillStyle=band++%2?'#31516f':'#48678b'
        ctx.fillRect(edge(first),8,w,16)
        ctx.fillStyle='white'
        if(ctx.measureText(clip).width+6<w)ctx.fillText(clip,edge(first)+3,21)
        first=i+1
      }
      ctx.fillStyle='#67dfda'
      for(const name of support??[])ctx.fillRect(edge(i),28+supports.indexOf(name)*20,Math.max(1,edge(i+1)-edge(i)),16)
      for(const event of events??[]){
        const down=event.kind==='touchdown'
        ctx.fillStyle=down?'#67dfda':'#ff7652'
        ctx.fillRect(x(i)-1.5,28+supports.length*20+(down?0:20),3,16)
      }
    }
  }
  function draw({canvas,samples},width){
    const height=canvas.clientHeight,scale=devicePixelRatio
    canvas.width=width*scale
    canvas.height=height*scale
    const ctx=canvas.getContext('2d')
    ctx.scale(scale,scale)
    const x=i=>left+fraction(i)*(width-left-right)
    ctx.font='12px system-ui'
    if(canvas===track)drawTimeline(ctx,x)
    const selected=incidents[Number(issue.value)-1]
    if(selected&&selected.end>=start&&selected.start<=end){
      const a=x(Math.max(start,selected.start-.5)),b=x(Math.min(end,selected.end+.5))
      ctx.fillStyle='rgba(255,218,113,.2)'
      ctx.fillRect(a,8,Math.max(2,b-a),height-30)
    }
    const ticks=Math.max(1,Math.min(end-start,Math.floor((width-left-right)/100)))
    for(let t=0;t<=ticks;t++){
      const i=Math.round(start+(end-start)*t/ticks)
      ctx.fillStyle='#273b55'
      ctx.fillRect(x(i),8,1,height-30)
      ctx.fillStyle='#bbcade'
      ctx.textAlign=t===ticks?'right':'center'
      ctx.fillText((i/fps).toFixed(2)+' s',x(i),height-4)
    }
    if(canvas===track)return
    const values=samples.slice(start,end+1).filter(Number.isFinite)
    if(!values.length)return
    const low=Math.min(...values),high=Math.max(...values)
    const y=n=>high===low?height/2-7:height-24-(n-low)/(high-low)*(height-34)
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
    updateStrip?.(current)
    const {clip,support,events}=timeline[current]
    el('clip').textContent=clip
    const contacts=support?['Inferred support '+(support.join(' + ')||'none')]:[]
    for(const event of events??[])contacts.push(event.name+' '+event.kind)
    el('contacts').textContent=contacts.join(' · ')
    el('time').textContent=(current/fps).toFixed(3)+' s'
    const width=plots.clientWidth
    if(recenter||current<start||current>end){
      const span=Math.min(last,Math.round(+zoom.value*fps)||last)
      start=Math.max(0,Math.min(last-span,current-Math.floor(span/2)))
      end=start+span
      draw({canvas:track},width)
      for(const row of rows)draw(row,width)
    }
    document.body.style.setProperty('--cursor',left+fraction(current)*(width-left-right)+'px')
    for(const row of rows)row.output.textContent=format(row.samples[current])
  }

  function enableScrub(canvas){
    function point(e){
      const rect=canvas.getBoundingClientRect()
      const f=Math.min(1,Math.max(0,(e.clientX-rect.left-left)/(rect.width-left-right)))
      select(start+f*(end-start))
    }
    canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);point(e)}
    canvas.onpointermove=e=>{if(canvas.hasPointerCapture(e.pointerId))point(e)}
  }
  enableScrub(track)
  function showGroup(i){
    plots.replaceChildren()
    rows=(groups.get(group.value)??[]).map(([key,samples])=>{
      const article=document.createElement('article')
      article.innerHTML='<div><span></span><output></output></div><figure><canvas></canvas></figure>'
      const canvas=article.querySelector('canvas'),output=article.querySelector('output')
      const name=key.slice(group.value.length+3)
      article.querySelector('span').textContent=name
      canvas.setAttribute('aria-label',name)
      enableScrub(canvas)
      plots.append(article)
      return {canvas,output,samples}
    })
    select(i,true)
  }
  group.onchange=()=>showGroup(current)
  zoom.onchange=()=>select(current,true)
  frame.onchange=()=>select(+frame.value)
  scrub.oninput=()=>select(+scrub.value)
  function jump(){
    const rank=new URLSearchParams(location.hash.slice(1)).get('incident')??(incidents.length&&!location.hash?'1':'')
    const item=incidents[Number(rank)-1]
    if(item&&filter.value&&item.kind!==filter.value){
      filter.value=''
      for(const option of issue.options)option.hidden=false
    }
    issue.value=item?rank:''
    const evidence=el('evidence')
    evidence.textContent=''
    const nearby=el('nearby')
    nearby.replaceChildren()
    if(!item)return showGroup(0)
    const {start,end,frame,value,unit,limit,stage,stages}=item
    const details=['Incident #'+rank,'Frames '+start+'–'+end,'Peak at '+frame+' · '+format(value)+' '+unit,'Limit '+format(limit)+' '+unit]
    if(item.coordination){
      const {first,last,from,to,ratio,evidence}=item.coordination
      details.splice(2)
      const [driver,response]=evidence.final
      details.push('Frame '+frame,format(driver)+'° → '+format(response)+'°')
      details.push(item.bone,'Driver ≥ '+limit+'° over frames '+first+'–'+last,
        'Response below '+Math.round(ratio*100)+'% over frames '+from+'–'+to,
        'Driver → response by stage')
      let previous=''
      for(const [name,[a,b]] of Object.entries(evidence)){
        const pair=format(a)+'° → '+format(b)+'°'
        if(pair!==previous)details.push(name+' '+pair)
        previous=pair
      }
    }
    if(stage)details.push('Largest increase at '+stage)
    for(const [name,n] of Object.entries(stages??{}))details.push(name+' '+format(n)+' '+unit)
    evidence.textContent=details.join(' · ')
    incidents.forEach((other,i)=>{
      if(other===item||Math.abs(other.frame-frame)>3||nearby.childElementCount>=6)return
      const link=document.createElement('a')
      link.href='#incident='+(i+1)
      link.textContent=other.bone+' '+other.kind+' · '+other.frame
      nearby.append(link)
    })
    if(groups.has(item.group))group.value=item.group
    if(zoom.value==='0')zoom.value='2'
    showGroup(frame)
  }
  issue.onchange=()=>{location.hash=issue.value?'incident='+issue.value:'overview'}
  window.onhashchange=jump
  window.onresize=()=>select(current,true)
  jump()
}
