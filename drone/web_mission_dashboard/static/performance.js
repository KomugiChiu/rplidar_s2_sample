// A tab owns its display preferences. Only the explicit replay switch is shared.
const perfUI=(()=>{
  const el=id=>document.getElementById(id)
  const panel=el('perfPanel'), root=el('sensors')
  const labels={global_path:'全域路徑',local_path:'局部路徑',target:'降落目標',
    scan:'雷射掃描',cloud:'3D 點雲',camera:'前視相機',depth:'深度影像',imu:'IMU 加速度',
    map:'地圖資訊',diagnostics:'診斷摘要'}
  const normal=['global_path','local_path','target','scan']
  const switches={smooth:true,autoNodes:true,showCharts:true,showStats:false,use3d:false,
                  perfTrail:true,perfPath:true,perfCells:false,perfMargin:false}
  const layers={perfTrail:'trail',perfPath:'path',perfMargin:'margin',perfCells:'cells'}
  const presets={
    standard:{...switches,fpsLimit:15,wsLimit:10,sensorLimit:5,keys:normal},
    eco:{...switches,fpsLimit:5,wsLimit:2,sensorLimit:2,smooth:false,autoNodes:false,
         showCharts:false,perfTrail:false,keys:normal.slice(0,3)},
    show:{...switches,fpsLimit:30,wsLimit:20,sensorLimit:10,use3d:true,keys:Object.keys(labels)}
  }
  let socket, latest, mode, kind, stats, savedView, timer, interval, recording=false
  let paints=0, bytes=0, last=performance.now(), fps='—', net='—'
  const encoder=new TextEncoder(), cards=new Map()
  const selected=()=>Object.keys(labels).filter(k=>el('want-'+k).checked)
  const quality={eco:40,standard:55,show:70}
  const sliders=['fpsLimit','wsLimit','sensorLimit','jpegQuality']
  function config(){
    const settings={keys:selected()}
    for(const id of sliders)settings[id]=+el(id).value
    for(const id of Object.keys(switches))settings[id]=el(id).checked
    return settings
  }
  function mark(name){
    mode=name
    el('jpegQuality').max=name==='custom'?100:70
    if(name!=='custom')el('jpegQuality').value=quality[name]
    for(const b of el('presets').children)b.setAttribute('aria-pressed',String(b.dataset.preset===mode))
  }
  function transmit(){
    if(socket?.readyState!==WebSocket.OPEN)return
    const c=config(), hidden=document.hidden
    const geometry=[]
    if(c.perfPath)geometry.push('path')
    if(c.perfCells)geometry.push('cells')
    if(c.perfTrail)geometry.push(c.use3d?'track':'trail')
    const raw=JSON.stringify({mode,quality:c.jpegQuality,hz:hidden?1:c.wsLimit,sensor_hz:Math.min(c.sensorLimit,c.wsLimit),
      layers:hidden?[]:geometry,keys:hidden?[]:c.keys,stats:!hidden&&(panel.open||c.showStats)})
    if(raw!==savedView){socket.send(raw);savedView=raw}
  }
  function refresh(){
    el('qualityLabel').textContent=el('jpegQuality').value
    el('fpsLabel').textContent=el('fpsLimit').value+' FPS'
    el('hzLabel').textContent=el('wsLimit').value+' Hz'
    el('sensorLabel').textContent=Math.min(+el('sensorLimit').value,+el('wsLimit').value)+' Hz'
    el('perfBar').hidden=!el('showStats').checked
    try{sessionStorage.setItem('flightdeck.view.v1',JSON.stringify({mode,...config()}))}catch{}
    clearTimeout(timer)
    timer=setTimeout(transmit,60)
    monitor()
  }
  function view(){
    if(kind!=='demo')return
    const space=el('use3d').checked
    if(space!==!!editorUI.world())el(space?'space':'flat').click()
  }
  function load(name,c){
    mark(name)
    for(const id of sliders)if(id!=='jpegQuality'||name==='custom')el(id).value=c[id]??55
    for(const id of Object.keys(switches))el(id).checked=c[id]
    for(const key of Object.keys(labels))el('want-'+key).checked=c.keys.includes(key)
    for(const [id,key] of Object.entries(layers)){
      editorUI.layers[key]=el('show-'+key).checked=el(id).checked
    }
    view()
    refresh()
  }
  for(const [key,title] of Object.entries(labels)){
    const label=document.createElement('label'),input=document.createElement('input')
    input.type='checkbox'
    input.id='want-'+key
    const count=document.createElement('span')
    count.id='refs-'+key
    label.append(input,title,count)
    el('demands').append(label)
  }
  for(const [id,key] of Object.entries(layers)){
    el('show-'+key).addEventListener('change',e=>{
      el(id).checked=e.target.checked
      mark('custom')
      refresh()
    })
  }
  function world(value){
    if(el('use3d').checked===value)return
    el('use3d').checked=value
    mark('custom')
    refresh()
  }
  panel.addEventListener('input',e=>{
    const id=e.target.id
    if(id==='recordReplay')return
    if(id in layers)editorUI.layers[layers[id]]=el('show-'+layers[id]).checked=e.target.checked
    if(id==='use3d')view()
    mark('custom')
    refresh()
  })
  for(const b of el('presets').children)b.onclick=()=>{
    const name=b.dataset.preset
    if(name==='custom'){mark(name);refresh()}
    else load(name,presets[name])
  }
  function updateStats(){
    const now=performance.now(), elapsed=(now-last)/1000
    if(elapsed>=.9){
      fps=(paints/elapsed).toFixed(1)+' FPS'
      net=(bytes/elapsed/1024).toFixed(1)+' KiB/s'
      last=now; paints=bytes=0
    }
    const cpu=stats?.cpu==null?'—':stats.cpu+' %',ram=stats?.rss==null?'—':stats.rss+' MiB'
    el('perfCPU').textContent=cpu;el('perfRAM').textContent=ram
    el('perfFPS').textContent=fps;el('perfNet').textContent=net
    el('perfBar').textContent='CPU '+cpu+'　RAM '+ram+'　主圖 '+fps+'　接收 '+net
    el('refStatus').textContent=stats?.active!=null?'DDS 訂閱 '+stats.active:''
    for(const k of Object.keys(labels)){
      const n=stats?.refs?.[k]
      el('refs-'+k).textContent=n==null?'未綁定':stats.pending.includes(k)?'待釋放':n+' 頁'
    }
  }
  function monitor(){
    if(!document.hidden&&(panel.open||el('showStats').checked)){
      if(!interval){
        last=performance.now();paints=bytes=0
        interval=setInterval(updateStats,1000)
      }
      updateStats()
    }else{
      clearInterval(interval);interval=null
      stats=null
      fps=net='—'
    }
  }
  el('perf').onclick=()=>{
    panel.showModal()
    monitor()
    transmit()
  }
  el('perfClose').onclick=()=>panel.close()
  panel.onclose=()=>{monitor();transmit()}
  document.addEventListener('visibilitychange',()=>{
    monitor()
    transmit()
    if(document.hidden)clearCards()
    else if(latest?.health)sensors(latest)
  })
  el('recordReplay').onchange=async e=>{
    const box=e.target
    recording=true
    box.disabled=true
    try{
      const r=await fetch('/api/replay',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({session:latest.replay.session,enabled:box.checked})})
      if(!r.ok)throw Error()
      el('perfNotice').textContent=''
    }catch{
      el('perfNotice').textContent='未更新錄製設定，請確認連線及任務狀態。'
      box.checked=!!latest?.replay?.enabled
    }finally{
      recording=false
      box.disabled=!latest?.replay
    }
  }

  function clearCards(){
    cards.clear()
    root.replaceChildren()
    root.hidden=true
  }
  function sensors(d){
    const wanted=new Set()
    for(const [k,h] of Object.entries(d.health)){
      if(presets.eco.keys.includes(k)||!Object.hasOwn(labels,k)||h.state==='off'||!el('want-'+k).checked)continue
      wanted.add(k)
      if(!cards.has(k)){
        const section=document.createElement('section'),title=document.createElement('h3')
        const info=document.createElement('small'),body=document.createElement('div')
        title.textContent=labels[k]
        section.append(title,info,body)
        cards.set(k,{section,info,body,series:[]})
        root.append(section)
      }
      const card=cards.get(k),sample=d.samples?.[k]
      const status=({waiting:'等待資料',stale:'逾時',invalid:'資料無效'})[h.state]
      if(status||!sample||sample.error){
        card.body.replaceChildren()
        card.series=[]
        card.info.textContent=status||sample?.error||'等待預覽'
        card.last=null
      }else{
        if(sample!==card.last){
          card.last=sample
          card.note=paintSensor(card,sample)
        }
        setText(card.info,(h.hz==null?'收到資料':h.hz+' Hz')+' · '+card.note)
      }
    }
    for(const [key,card] of cards)if(!wanted.has(key)){card.section.remove();cards.delete(key)}
    root.hidden=!cards.size
  }
  function update(d,changes){
    latest=d
    if(!d){
      socket=null;kind=null;stats=null
      el('recordReplay').disabled=true
      clearCards()
      return
    }
    if(kind!==d.source&&!document.hidden){
      kind=d.source
      el('demoPerf').hidden=kind!=='demo'
      el('rosPerf').hidden=kind!=='ros'
      el('showCharts').parentElement.hidden=kind==='ros'
      view()
    }
    if(d.replay&&!recording){
      el('recordReplay').disabled=false
      el('recordReplay').checked=d.replay.enabled
    }
    if(d.health&&!document.hidden&&(changes.health||changes.samples||changes.revision!=null))sensors(d)
    if(changes.stats){stats=changes.stats;updateStats()}
  }
  function start(ws){
    el('perfNotice').textContent=''
    socket=ws;savedView=null
    transmit()
  }
  let pref
  try{pref=JSON.parse(sessionStorage.getItem('flightdeck.view.v1'))}catch{}
  if(pref&&Array.isArray(pref.keys))load(pref.mode,pref)
  else load('standard',presets.standard)
  return {start,update,world,paint:()=>{if(interval)paints++},
    count:s=>{if(interval)bytes+=encoder.encode(s).length},
    fps:()=>+el('fpsLimit').value,smooth:()=>el('smooth').checked}
})()
