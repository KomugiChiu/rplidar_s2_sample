const $ = id => document.getElementById(id)
const states={ready:'等待開始', running:'巡檢中', paused:'已暫停', landing:'提前降落中', aborted:'已中止', done:'已完成'}
const ops={start:'▶　開始任務',pause:'Ⅱ　暫停',resume:'▶　繼續',land:'提前降落',reset:'重新設定'}
const buttons={ready:['start'],running:['pause','land'],paused:['resume','land','reset'],done:['reset'],aborted:['reset']}
const clock=t=>'0'+Math.floor(t/60)+':'+String(Math.floor(t%60)).padStart(2,'0')
const fmt=n=>n==null?'—':n.toFixed(2)
let lastState,trail=[],watchdog
function draw(d,demo){
  if(!demo){
    if(!d.pos) trail=[]
    else if(!trail.length || Math.hypot(...d.pos.slice(0,2).map((v,i)=>v-trail.at(-1)[i]))>.02) trail=[...trail.slice(-599),d.pos]
  }
  const scale=demo?38:Math.min(38,185/Math.max(1,...trail.flatMap(p=>p.slice(0,2).map(Math.abs))))
  const x=e=>450+(e-(demo?11:0))*scale,y=n=>229-(n-(demo?5:0))*scale
  const pt=([e,n])=>x(e)+','+y(n)
  let svg='<defs><pattern id="grid" width="38" height="38" x="32" y="1" patternUnits="userSpaceOnUse"><path d="M38 0H0V38" fill="none" stroke="#23394a"/></pattern></defs><rect width="900" height="458" fill="url(#grid)"/>'
  const text=(a,b,s,c='#98afc4')=>'<text x="'+a+'" y="'+b+'" font-family="monospace" font-size="16" fill="'+c+'">'+s+'</text>'
  const path=(points,attr)=>'<polyline points="'+points.map(pt).join(' ')+'" fill="none" stroke-linejoin="round" '+attr+'/>'
  svg+=text(855,33,'N')+'<path d="M860 40l-10 26 10-5 10 5Z" fill="#d4e4ee"/>'
  if(demo){
    for(let col of [4,16])for(let row of [1,4]){
      svg+='<g transform="translate('+pt([col,row+2.4])+')"><rect width="92" height="92" rx="4" fill="#263f52" stroke="#66849b"/>'
      for(let i=0;i<3;i++)for(let j=0;j<3;j++)svg+='<rect x="'+(6+i*28)+'" y="'+(6+j*28)+'" width="24" height="24" fill="#35566e" stroke="#4a7189"/>'
      svg+='</g>'
    }
    svg+=text(194,43,'ZONE A')+text(652,43,'ZONE B')
    svg+=path(d.route.map(r=>r.slice(1)),'stroke="#91aeca" stroke-width="3" stroke-dasharray="10 8"')
    svg+=path([...d.route.filter(r=>r[0]<=d.t).map(r=>r.slice(1)),d.pos],'stroke="#54efd0" stroke-width="5"')
    for(let [e,n,s] of [[2,2,'START'],[2,8,'A'],[20,8,'B'],[20,2,'TAG']]){
      svg+='<circle cx="'+x(e)+'" cy="'+y(n)+'" r="9" fill="#102d3e" stroke="#b7cee4" stroke-width="3"/>'+text(x(e)-s.length*5,y(n)+(n===2?34:-21),s)
    }
    svg+='<g transform="translate(450 115)"><circle r="68" fill="#ffae4510" stroke="#ffae45" stroke-dasharray="5 6"/><rect x="-28" y="-20" width="48" height="40" rx="6" fill="#eb9339"/><path stroke="#ffc886" stroke-width="5" d="M22 -13h26M22 13h26"/><rect x="-11" y="-16" width="24" height="32" fill="#563c26"/>'+text(-39,96,'堆高機','#ffbb6f')+'</g>'
  }else{
    svg+=path(trail,'stroke="#54efd0" stroke-width="4"')+text(22,34,'GRID '+fmt(38/scale)+' m')
    if(!d.pos)svg+=text(370,225,'等待有效定位資料')
  }
  if(d.pos)svg+='<g transform="translate('+pt(d.pos)+')"><circle r="40" fill="#54efd01d" stroke="#54efd0"/><path stroke="white" stroke-width="6" d="M-15 -15L15 15M-15 15L15 -15"/>'+[-15,15].flatMap(a=>[-15,15].map(b=>'<circle cx="'+a+'" cy="'+b+'" r="10" fill="#092232" stroke="#54efd0" stroke-width="3"/>')).join('')+'<circle r="7" fill="white"/></g>'
  $('view').innerHTML=svg
  $('coords').textContent=d.pos?'E '+fmt(d.pos[0])+'   N '+fmt(d.pos[1])+' m':'—'
}
function render(d){
  const demo=d.source==='demo'
  $('source').textContent=demo?'DEMO · 合成資料':'ROS 2 · 唯讀'
  $('subtitle').textContent=demo?'WAREHOUSE   /   WH-01':'PX4   /   LAB_X500'
  $('mission').textContent=demo?'倉儲自主巡檢':'局部位置監控'
  document.querySelectorAll('.demo').forEach(el=>el.hidden=!demo)
  if(lastState!==d.state){
    $('controls').innerHTML=(buttons[d.state]||[]).map(k=>'<button data-op="'+k+'">'+ops[k]+'</button>').join('')
    lastState=d.state
  }
  const stage=demo?d.stages.filter(([t])=>d.t>=t).length-1:0
  const metrics=[['任務狀態',demo?states[d.state]:d.pos?'定位有效':'等待定位',''],['相對高度',fmt(d.pos?.[2]),'m'],['移動速度',fmt(d.speed),'m/s'],
    ...(demo?[['航線時間',clock(d.t),'/ 01:00'],['任務進度',Math.floor(d.t/60*100),'%']]:[['東向',fmt(d.pos?.[0]),'m'],['北向',fmt(d.pos?.[1]),'m']])]
  $('metrics').innerHTML=metrics.map(([s,v,u])=>'<div>'+s+'<p>'+v+' <small>'+u+'</small></p></div>').join('')
  $('heading').textContent=demo?'任務階段':'資料來源'
  $('steps').innerHTML=demo?d.stages.map(([t,label],i)=>{
    const cls=d.state==='done'||i<stage?'past':i===stage&&['running','paused'].includes(d.state)?'active':''
    return '<article class="'+cls+'"><label>'+(cls==='past'?'✓':i+1)+'</label>'+label+'<small>'+clock(t)+'</small></article>'
  }).join(''):'<article>vehicle_local_position</article><article>vehicle_status</article><article>nav_state　'+(d.nav??'—')+'</article>'
  $('logTitle').textContent=demo?'任務事件':'接收狀態'
  $('events').innerHTML=demo?d.events.map(([t,s])=>'<article><small>'+clock(t)+'</small>'+s+'</article>').join(''):'<article>定位　'+(d.pos?'有效':'無效或逾時')+'</article><article>模式　'+(d.nav!=null?'收到':'未收到或逾時')+'</article>'
  $('note').textContent=demo?'示範模式使用預設航線與合成遙測。所有操作僅影響本機示範，不會發送飛控指令。':'唯讀訂閱 /lab_x500/fmu/out/　·　NED → ENU　·　位置超過 300 ms、模式超過 1.5 s 未收到即隱藏。'
  draw(d,demo)
}
$('controls').onclick=async e=>{
  const op=e.target.dataset.op
  if(!op)return
  try{
    const res=await fetch('/api/'+op,{method:'POST'})
    if(!res.ok)throw Error()
  }catch{$('connection').textContent='操作未成功'}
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
    lastState=null
    trail=[]
    for(let k of ['controls','metrics','view','coords','steps','events'])$(k).replaceChildren()
    setTimeout(connect,1200)
  }
}
connect()
