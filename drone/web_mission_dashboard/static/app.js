const $ = id => document.getElementById(id)
const states={ready:'等待開始', running:'巡檢中', paused:'已暫停', landing:'提前降落中', aborted:'已中止', done:'已完成'}
const ops={start:'▶　開始任務',pause:'Ⅱ　暫停',resume:'▶　繼續',land:'提前降落',reset:'重新設定'}
const buttons={ready:['start'],running:['pause','land'],paused:['resume','land','reset'],done:['reset'],aborted:['reset']}
const clock=t=>String(Math.floor(t/60)).padStart(2,'0')+':'+String(Math.floor(t%60)).padStart(2,'0')
const fmt=n=>n==null?'—':n.toFixed(2)
let lastState,trail=[],watchdog,revision
function draw(d,demo){
  if(!demo){
    if(revision!==d.revision){trail=[];revision=d.revision}
    if(!d.pos) trail=[]
    else if(!trail.length || Math.hypot(...d.pos.slice(0,2).map((v,i)=>v-trail.at(-1)[i]))>.02) trail=[...trail.slice(-599),d.pos]
  }
  const scale=demo?38:Math.min(38,185/Math.max(1,...[...trail,...(d.global_path||[]),...(d.local_path||[]),d.target||[]].flatMap(p=>p.slice(0,2).map(Math.abs))))
  const x=e=>450+(e-(demo?11:0))*scale,y=n=>229-(n-(demo?5:0))*scale
  const pt=([e,n])=>x(e)+','+y(n)
  let svg='<defs><pattern id="grid" width="38" height="38" x="32" y="1" patternUnits="userSpaceOnUse"><path d="M38 0H0V38" fill="none" stroke="#23394a"/></pattern></defs><rect width="900" height="458" fill="url(#grid)"/>'
  const text=(a,b,s,c='#98afc4')=>'<text x="'+a+'" y="'+b+'" font-family="monospace" font-size="16" fill="'+c+'">'+s+'</text>'
  const path=(points,attr)=>'<polyline points="'+points.map(pt).join(' ')+'" fill="none" stroke-linejoin="round" '+attr+'/>'
  svg+=text(855,33,'N')+'<path d="M860 40l-10 26 10-5 10 5Z" fill="#d4e4ee"/>'
  if(demo){
    svg+=editorUI.items(d,pt)
    svg+='<g pointer-events="none">'
    svg+=path(d.route,'stroke="#91aeca" stroke-width="3" stroke-dasharray="10 8"')
    svg+=path(d.trail,'stroke="#54efd0" stroke-width="5"')
    for(let [e,n,s] of [[2,2,'START'],[2,8,'A'],[20,8,'B'],[20,2,'TAG']]){
      svg+='<circle cx="'+x(e)+'" cy="'+y(n)+'" r="9" fill="#102d3e" stroke="#b7cee4" stroke-width="3"/>'+text(x(e)-s.length*5,y(n)+(n===2?34:-21),s)
    }
    svg+='<g transform="translate('+pt([11,d.truck])+')"><rect x="-25" y="-30" width="50" height="58" rx="6" fill="#eb9339"/><path stroke="#ffc886" stroke-width="5" d="M-13 -47v17M13 -47v17"/><rect x="-19" y="-18" width="38" height="29" fill="#563c26"/></g></g>'
  }else{
    if(d.global_path?.length)svg+=path(d.global_path,'stroke="#91aeca" stroke-width="3" stroke-dasharray="10 8"')
    if(d.local_path?.length)svg+=path(d.local_path,'stroke="#ffae45" stroke-width="3"')
    if(d.target)svg+='<circle cx="'+x(d.target[0])+'" cy="'+y(d.target[1])+'" r="10" fill="none" stroke="#ed89ee" stroke-width="3"/>'
    svg+=path(trail,'stroke="#54efd0" stroke-width="4"')+text(22,34,'GRID '+fmt(38/scale)+' m')
    if(!d.pos)svg+=text(370,225,'等待有效定位資料')
  }
  if(d.pos)svg+='<g transform="translate('+pt(d.pos)+')"><circle r="40" fill="#54efd01d" stroke="#54efd0"/><path stroke="white" stroke-width="6" d="M-15 -15L15 15M-15 15L15 -15"/>'+[-15,15].flatMap(a=>[-15,15].map(b=>'<circle cx="'+a+'" cy="'+b+'" r="10" fill="#092232" stroke="#54efd0" stroke-width="3"/>')).join('')+'<circle r="7" fill="white"/></g>'
  $('view').innerHTML=svg
  $('coords').textContent=d.pos?'E '+fmt(d.pos[0])+'   N '+fmt(d.pos[1])+' m':'—'
}
function render(d){
  const demo=d.source==='demo'
  editorUI.sync(d)
  topicUI.refresh(d)
  $('source').textContent=demo?'DEMO · 合成資料':'ROS 2 · 唯讀'
  $('subtitle').textContent=demo?'WAREHOUSE   /   WH-01':'ROS 2   /   '+d.frame
  $('mission').textContent=demo?'倉儲自主巡檢':'局部位置監控'
  document.querySelectorAll('.demo').forEach(el=>el.hidden=!demo)
  if(lastState!==d.state){
    $('controls').innerHTML=(buttons[d.state]||[]).map(k=>'<button data-op="'+k+'">'+ops[k]+'</button>').join('')
    lastState=d.state
  }
  const stage=d.stage
  const metrics=[['任務狀態',demo?(d.blocked&&d.state==='running'&&stage>0?'封路懸停':states[d.state]):d.pos?'定位有效':'等待定位',''],['相對高度',fmt(d.pos?.[2]),'m'],['移動速度',fmt(d.speed),'m/s'],
    ...(demo?[['任務時間',clock(d.t),''],['A* 路徑',d.blocked?'受阻':d.stage===4?'抵達':'可通行','']]:[['東向',fmt(d.pos?.[0]),'m'],['北向',fmt(d.pos?.[1]),'m']])]
  $('metrics').innerHTML=metrics.map(([s,v,u])=>'<div>'+s+'<p>'+v+' <small>'+u+'</small></p></div>').join('')
  $('heading').textContent=demo?'任務階段':'資料來源'
  $('steps').innerHTML=demo?d.stages.map((label,i)=>{
    const cls=d.state==='done'||i<stage?'past':i===stage&&['running','paused'].includes(d.state)?'active':''
    return '<article class="'+cls+'"><label>'+(cls==='past'?'✓':i+1)+'</label>'+label+'<small>'+(cls==='active'?(d.state==='paused'?'暫停':d.blocked&&stage?'等待':'進行中'):'')+'</small></article>'
  }).join(''):'<article>nav_state　'+(d.nav??'—')+'</article><article>電池　'+(d.battery==null?'—':d.battery+' %')+'</article><article>全域路徑 · 藍色虛線</article><article>局部路徑 · 橘色實線</article><article>降落目標 · 紫色圓圈</article>'
  $('logTitle').textContent=demo?'任務事件':'接收狀態'
  $('events').innerHTML=demo?d.events.map(([t,s])=>'<article><small>'+clock(t)+'</small>'+s+'</article>').join(''):'<article>定位　'+(d.pos?'有效':'無效或逾時')+'</article><article>模式　'+(d.nav!=null?'收到':'未收到或逾時')+'</article>'
  $('note').textContent=demo?'合成場景採用 0.5 m 格點與 2D A*。堆高機於任務中往返，封路時無人機懸停。所有操作僅影響本機示範，不會發送飛控指令。':'ROS 2 唯讀　·　Topic Manager 可切換資料來源　·　位置超過 300 ms、模式超過 1.5 s 未收到即隱藏。'
  draw(d,demo)
}
$('controls').onclick=async e=>{
  const op=e.target.dataset.op
  if(!op)return
  $("controls").querySelectorAll("button").forEach(b=>b.disabled=true)
  try{
    const res=await fetch('/api/'+op,{method:'POST'})
    if(!res.ok)throw Error()
  }catch{lastState=null;$('connection').textContent='操作未成功'}
}
function connect(){
  const ws=new WebSocket('ws://'+location.host+'/ws')
  ws.onmessage=e=>{
    clearTimeout(watchdog)
    watchdog=setTimeout(()=>ws.close(),2000)
    $('connection').textContent='● 已連線'
    $('connection').className='ok'
    render(JSON.parse(e.data))
  }
  ws.onclose=()=>{
    clearTimeout(watchdog)
    $('connection').className=''
    $('connection').textContent='離線 · 重連中'
    editorUI.sync(null)
    topicUI.refresh(null)
    lastState=null
    trail=[]
    for(let k of ['controls','metrics','view','coords','steps','events'])$(k).replaceChildren()
    setTimeout(connect,1200)
  }
}
connect()
