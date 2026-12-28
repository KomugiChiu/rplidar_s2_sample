;(()=>{
  const el=id=>document.getElementById(id)
  const panel=el('nodePanel'), list=el('nodeList'), body=el('nodeBody')
  const known=new Map()
  let socket, timer, watchdog, selected, data, graph=false
  const make=(tag,text,cls='')=>{
    const e=document.createElement(tag)
    e.className=cls
    e.textContent=text
    return e
  }
  const visible=p=>el('nodeSystem').checked||!['/rosout','/parameter_events'].includes(p.topic)
  const same=(a,b)=>a.topic===b.topic&&a.type===b.type
  const indicators=new Map()
  function observation(p){
    const span=make('span','')
    indicators.set(span,p)
    refreshIndicator(span,p)
    return span
  }
  function refreshIndicator(span,p){
    const f=data.observations.find(o=>same(o,p))
    if(!f){span.textContent='未監測';span.className='';return}
    const state={ok:'收到資料',waiting:'等待資料',stale:'資料逾時',invalid:'資料無效'}[f.state]
    const text=state+(f.hz==null?'':' · '+f.hz+' Hz')
    if(span.textContent!==text){
      span.textContent=text
      span.className=f.state==='ok'?'nodeOk':'nodeWarn'
    }
  }
  function choose(name){
    if(!name.toLowerCase().includes(el('nodeSearch').value.trim().toLowerCase()))el('nodeSearch').value=''
    selected=name
    draw()
  }
  function link(name){
    const b=make('button',name,'nodeLink')
    b.onclick=()=>choose(name)
    return b
  }
  function topology(row){
    body.append(make('p','僅列出同名、同型別的直接連線。點選相鄰節點可繼續探索。實際通訊仍取決於 QoS。'))
    const seen=new Set()
    for(const role of ['subscribers','publishers']){
      const input=role==='subscribers'
      const peers=new Map()
      for(const peer of data.nodes){
        for(const q of peer[input?'publishers':'subscribers']){
          const key=q.topic+'|'+q.type
          if(!peers.has(key))peers.set(key,[])
          peers.get(key).push(peer)
        }
      }
      for(const p of row[role].filter(visible)){
        for(const peer of peers.get(p.topic+'|'+p.type)||[]){
          const from=input?peer.name:row.name, to=input?row.name:peer.name
          const key=[from,p.topic,p.type,to].join('|')
          if(seen.has(key))continue
          seen.add(key)
          const edge=make('div','','nodeEdge')
          const topic=make('div',p.topic)
          topic.append(make('small',p.type),observation(p))
          edge.append(link(from),make('i','→'),topic,make('i','→'),link(to))
          body.append(edge)
        }
      }
    }
    if(!seen.size)body.append(make('p','目前沒有符合條件的連線。'))
  }
  function details(row){
    for(const [role,label] of [['publishers','發布 Publisher'],['subscribers','訂閱 Subscriber'],['services','服務 Service']]){
      const ports=role==='services'?row.services:row[role].filter(visible)
      body.append(make('h4',label+' · '+ports.length))
      for(const p of ports){
        const port=make('div','','nodePort')
        if(role==='services'){
          port.append(make('code',p[0]),make('small',p[1].join(', ')))
        }else{
          port.append(make('code',p.topic),observation(p),make('small',p.type+' · '+p.reliability+' · '+p.durability))
        }
        body.append(port)
      }
    }
  }
  function draw(){
    if(!data||data.error||data.mode==='demo')return
    const query=el('nodeSearch').value.trim().toLowerCase()
    const rows=[...known.values()].filter(r=>r.name.toLowerCase().includes(query))
    if(!rows.some(r=>r.name===selected))selected=rows[0]?.name
    const focused=list.contains(document.activeElement)
    list.replaceChildren()
    for(const row of rows){
      const b=link(row.name)
      b.setAttribute('aria-pressed',String(row.name===selected))
      const state=row.offline?'已離線':row.count>1?'同名 × '+row.count:'已探索'
      b.append(make('span',state,row.offline||row.count>1?'nodeWarn':'nodeOk'))
      list.append(b)
      if(focused&&row.name===selected)b.focus({preventScroll:true})
    }
    if(!rows.length)list.append(make('p','沒有符合的節點'))
    indicators.clear()
    const row=known.get(selected)
    el('nodeDetail').hidden=!row
    if(!row)return
    el('nodeName').textContent=row.name
    el('nodePorts').classList.toggle('selected',!graph)
    el('nodeGraph').classList.toggle('selected',graph)
    body.replaceChildren()
    if(row.offline){body.append(make('p','本次掃描已找不到此節點。'));return}
    if(row.count>1)body.append(make('p','同名節點的端點合併顯示，無法辨識個別程序。','nodeWarn'))
    if(graph)topology(row)
    else details(row)
  }
  function update(result){
    el('nodeScan').disabled=false
    if(!result.error&&!result.nodes&&data?.revision===result.revision){
      data.observations=result.observations
      for(const [span,p] of indicators)refreshIndicator(span,p)
      return
    }
    data=result
    if(result.error){
      el('nodeGrid').hidden=true
      el('nodeSummary').textContent=result.error
      return
    }
    const demo=result.mode==='demo'
    el('nodeSearch').disabled=demo
    el('nodeGrid').hidden=demo
    el('nodeMode').textContent=demo?'純 Demo 未啟動 ROS 2。以 --warehouse、--gazebo 或 --ros 啟動即可查看節點。':
      result.mode+' · 探索來源 '+result.observer+(document.getElementById('autoNodes').checked?' · 每 2 秒更新':' · 手動更新')
    if(demo){el('nodeSummary').textContent='未連接 ROS 2';return}
    const current=new Set(result.nodes.map(r=>r.name))
    for(const [name] of known)if(!current.has(name))known.set(name,{name,offline:true})
    for(const row of result.nodes)known.set(row.name,row)
    const total=result.nodes.reduce((n,r)=>n+r.count,0)
    el('nodeSummary').textContent=total+' 個節點 · '+(known.size-current.size)+' 個名稱離線'
    draw()
  }
  function scan(){
    clearTimeout(timer)
    if(document.hidden||socket?.readyState!==WebSocket.OPEN||watchdog)return
    el('nodeScan').disabled=true
    socket.send('scan')
    watchdog=setTimeout(()=>socket?.close(),10000)
  }
  function connect(){
    const ws=socket=new WebSocket('ws://'+location.host+'/ws/nodes?delta=1')
    ws.onopen=()=>{if(ws===socket)scan()}
    ws.onmessage=e=>{
      if(ws!==socket)return
      clearTimeout(watchdog)
      watchdog=null
      const result=JSON.parse(e.data)
      update(result)
      if(result.mode!=='demo'&&el('autoNodes').checked)timer=setTimeout(scan,2000)
    }
    ws.onclose=()=>{
      if(ws!==socket)return
      clearTimeout(watchdog)
      watchdog=null
      clearTimeout(timer)
      data=null
      el('nodeGrid').hidden=true
      el('nodeScan').disabled=true
      el('nodeSummary').textContent='連線中斷，正在重連'
      if(!document.hidden)timer=setTimeout(connect,2000)
    }
  }
  document.addEventListener('visibilitychange',()=>{
    if(!panel.open)return
    clearTimeout(timer)
    if(!document.hidden){
      if(!socket||socket.readyState===WebSocket.CLOSED)connect()
      else scan()
    }
  })
  el('nodes').onclick=()=>{
    known.clear()
    data=selected=null
    graph=false
    el('nodeSearch').value=''
    el('nodeSearch').disabled=false
    el('nodeScan').disabled=true
    el('nodeGrid').hidden=true
    el('nodeMode').textContent=''
    el('nodeSummary').textContent='探索中…'
    panel.showModal()
    connect()
  }
  el('nodeClose').onclick=()=>panel.close()
  panel.onclose=()=>{
    clearTimeout(timer)
    clearTimeout(watchdog)
    watchdog=null
    indicators.clear()
    socket?.close()
    socket=null
  }
  el('nodeScan').onclick=scan
  el('nodeSearch').oninput=draw
  el('nodeSystem').onchange=draw
  el('nodeGraph').onclick=()=>{graph=true;draw()}
  el('nodePorts').onclick=()=>{graph=false;draw()}
})()
