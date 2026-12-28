const $ = id => document.getElementById(id)
const states={fault:'異常停止',ready:'等待開始', running:'巡檢中', paused:'已暫停', landing:'提前降落中', aborted:'已中止', done:'已完成'}
const ops={return:'返航',start:'▶　開始任務',pause:'Ⅱ　暫停',resume:'▶　繼續',land:'提前降落',reset:'重新設定'}
const buttons={fault:['reset'],ready:['start'],running:['pause','return','land'],paused:['resume','return','land','reset'],done:['reset'],aborted:['reset']}
const clock=t=>String(Math.floor(t/60)).padStart(2,'0')+':'+String(Math.floor(t%60)).padStart(2,'0')
const fmt=n=>n==null?'—':n.toFixed(2)
let sending=false,lastState,watchdog
function setText(el,value){
  if(el.textContent!==value)el.textContent=value
}
const htmlCache=new WeakMap()
function setHTML(el,value){
  if(htmlCache.get(el)===value)return
  el.innerHTML=value
  htmlCache.set(el,value)
}
function metricsUI(rows){
  const box=$('metrics')
  if(!box.childElementCount){
    for(const [name,,unit] of rows){
      const cell=document.createElement('div'),p=document.createElement('p'),small=document.createElement('small')
      small.textContent=unit
      p.append(document.createElement('span'),' ',small)
      cell.append(name,p)
      box.append(cell)
    }
  }
  rows.forEach(([,value],i)=>setText(box.children[i].lastChild.firstChild,value))
}
function render(d){
  const demo=d.source==='demo'
  editorUI.sync(d)
  topicUI.refresh(d)
  setText($('source'),demo?'DEMO · 合成資料':'ROS 2 · 唯讀')
  setText($('subtitle'),demo?({connecting:'Gazebo 連線中',offline:'Gazebo 未同步',gazebo:'ROS 2 · Gazebo 場景同步',ros:'ROS 2 · 倉庫場景'}[d.warehouse]||'WAREHOUSE   /   WH-01'):'ROS 2   /   '+d.frame+(d.recording===undefined?'':d.recording?'  ·  rosbag2 錄製程序運行中':'  ·  rosbag2 已退出'))
  setText($('mission'),demo?'倉儲自主巡檢':'局部位置監控')
  document.querySelectorAll('.demo').forEach(el=>el.hidden=!demo)
  if(lastState!==d.state){
    $('controls').innerHTML=(buttons[d.state]||[]).map(k=>'<button data-op="'+k+'">'+ops[k]+'</button>').join('')
    lastState=d.state
  }
  const stage=d.stage
  const back=document.querySelector('[data-op=return]')
  if(back)back.hidden=stage===0||stage>=d.stages.length-2
  const start=document.querySelector('[data-op=start]')
  if(start){start.disabled=!!d.failure||sending;start.title=d.failure?'無法抵達 '+d.failure:''}
  const metrics=[['任務狀態',demo?(({blocked:'封路懸停',approval:'等待核准',return:'返航中',descent:'降落中',dwell:'航點停留'})[d.phase]||states[d.state]):d.pos?'定位有效':'等待定位',''],['相對高度',fmt(d.pos?.[2]),'m'],['移動速度',fmt(d.speed),'m/s'],
    ...(demo?[['任務時間',clock(d.t),''],['A* 路徑',d.failure?'受阻':d.stage===d.stages.length-1?'抵達':'可通行','']]:[['東向',fmt(d.pos?.[0]),'m'],['北向',fmt(d.pos?.[1]),'m']])]
  metricsUI(metrics)
  setText($('heading'),demo?'任務階段':'資料來源')
  setHTML($('steps'),demo?d.stages.map((label,i)=>{
    if(d.skipped?.includes(i))return '<article><label>–</label>'+label+'<small>略過</small></article>'
    const cls=d.state==='done'||i<stage?'past':i===stage&&['running','paused'].includes(d.state)?'active':''
    return '<article class="'+cls+'"><label>'+(cls==='past'?'✓':i+1)+'</label>'+label+'<small>'+(cls==='active'?(d.state==='paused'?'暫停':d.blocked&&stage?'等待':'進行中'):'')+'</small></article>'
  }).join(''):'<article>nav_state　'+(d.nav??'—')+'</article><article>電池　'+(d.battery==null?'—':d.battery+' %')+'</article><article>全域路徑 · 藍色虛線</article><article>局部路徑 · 橘色實線</article><article>降落目標 · 紫色圓圈</article>')
  missionEvents.update(d)
  setText($('note'),demo?'合成場景採用 0.5 m 格點與 2D A*。堆高機於任務中往返，封路時無人機懸停。所有操作僅影響本機示範，不會發送飛控指令。':'ROS 2 唯讀　·　Topic Manager 可切換資料來源　·　位置超過 300 ms、模式超過 1.5 s 未收到即隱藏。')
  warehouseMap.draw(d)
}
$('controls').onclick=async e=>{
  const op=e.target.dataset.op
  if(!op)return
  sending=true
  $("controls").querySelectorAll("button").forEach(b=>b.disabled=true)
  try{
    const res=await fetch('/api/'+op,{method:'POST'})
    if(!res.ok)throw Error((await res.json()).detail)
  }catch(e){lastState=null;editorUI.say(e.message,true)}finally{sending=false;lastState=null}
}
function connect(){
  const ws=new WebSocket('ws://'+location.host+'/ws?delta=1&managed=1')
  let snapshot={}
  ws.onopen=()=>perfUI.start(ws)
  ws.onmessage=e=>{
    perfUI.count(e.data)
    clearTimeout(watchdog)
    watchdog=setTimeout(()=>ws.close(),2000)
    setText($('connection'),'● 已連線')
    if($('connection').className!=='ok')$('connection').className='ok'
    const changes=JSON.parse(e.data)
    if(changes.viewError){setText($('perfNotice'),changes.viewError);return}
    if(Object.keys(changes).length||lastState===null){
      snapshot={...snapshot,...changes}
      if(!document.hidden&&(lastState===null||Object.keys(changes).some(k=>!['stats','samples','replay'].includes(k))))render(snapshot)
      perfUI.update(snapshot,changes)
    }
  }
  function visible(){
    if(!document.hidden&&snapshot.source){render(snapshot);perfUI.update(snapshot,snapshot)}
  }
  document.addEventListener('visibilitychange',visible)
  ws.onclose=()=>{
    document.removeEventListener('visibilitychange',visible)
    clearTimeout(watchdog)
    $('connection').className=''
    setText($('connection'),'離線 · 重連中')
    perfUI.update(null)
    editorUI.sync(null)
    topicUI.refresh(null)
    lastState=null
    warehouseMap.clear()
    missionEvents.update(null)
    htmlCache.delete($('steps'))
    htmlCache.delete($('events'))
    for(let k of ['controls','metrics','view','coords','steps','events'])$(k).replaceChildren()
    setTimeout(connect,1200)
  }
}
connect()
