// This panel has no mission controls. The server keeps sampling while it is closed.
;(() => {
  const el=id=>document.getElementById(id)
  const panel=el('analysisPanel'), seek=el('seek'), map=el('replayMap')
  const phases={ready:'待命',takeoff:'起飛',cruise:'巡航',dwell:'停留',blocked:'封路懸停',
    return:'返航',approval:'等待核准',descent:'下降',landing:'提前降落',done:'已完成',
    aborted:'已中止',fault:'異常停止',paused:'已暫停'}
  const health={waiting:'等待資料',ok:'接收中',invalid:'無效',stale:'逾時'}
  const stamp=t=>clock(t)+'.'+String(Math.floor((t%1)*100)).padStart(2,'0')
  const number=(v,unit)=>v==null?'—':v+' '+unit
  const charts=[
    ['高度','m','#54efd0',f=>f.pos[2]],
    ['速度','m/s','#7db9ff',f=>f.speed],
    ['加速度','m/s²','#ffbb78',f=>f.acc],
    ['偏航角','°','#c59aff',f=>f.yaw],
    ['水平淨距','m','#ffd665',f=>f.gap]
  ].map(([name,unit,color,value])=>{
    const row=document.createElement('div')
    row.className='trend'
    row.innerHTML='<label>'+name+'<output></output></label><div><canvas aria-label="'+name+'趨勢"></canvas></div>'
    el('trends').append(row)
    const canvas=row.querySelector('canvas'), output=row.querySelector('output')
    output.style.color=color
    canvas.onclick=e=>{
      if(!frames.length)return
      const fraction=e.offsetX/canvas.clientWidth
      const t=frames[0].t+fraction*(frames.at(-1).t-frames[0].t)
      review(Math.max(0,frames.findLastIndex(f=>f.t<=t)))
    }
    return {canvas,output,unit,color,value}
  })

  let recording=true, frames=[], scenes={}, session='', index=0, live=true, playing=false
  let animation, timer, request, playTime, lastTime
  function context(canvas,w,h){
    const ratio=Math.min(2,devicePixelRatio)
    const width=Math.round(canvas.clientWidth*ratio),height=Math.round(canvas.clientHeight*ratio)
    if(canvas.width!==width)canvas.width=width
    if(canvas.height!==height)canvas.height=height
    const ctx=canvas.getContext('2d')
    ctx.setTransform(width/w,0,0,height/h,0,0)
    ctx.clearRect(0,0,w,h)
    return ctx
  }
  function drawMap(f){
    const ctx=context(map,24,12)
    ctx.translate(1,11)
    ctx.scale(1,-1)
    ctx.lineWidth=.035
    ctx.strokeStyle='#20374a'
    ctx.beginPath()
    for(let x=0;x<=22;x++){ctx.moveTo(x,0);ctx.lineTo(x,10)}
    for(let y=0;y<=10;y++){ctx.moveTo(0,y);ctx.lineTo(22,y)}
    ctx.stroke()
    ctx.fillStyle='#ffb15020'
    ctx.fillRect(10.25,0,1.5,10)
    const scene=scenes[f.rev]
    for(const shape of scene.shapes){
      const zone=shape.kind==='zone'
      ctx.fillStyle=zone?'#ff567744':'#305a79'
      ctx.strokeStyle=zone?'#ff5677':'#83adcd'
      ctx.beginPath()
      for(const [x,y] of shape.points)ctx.lineTo(x,y)
      ctx.closePath()
      ctx.fill()
      ctx.stroke()
    }
    ctx.fillStyle='#ff9f42'
    ctx.fillRect(10.25,f.truck-1.25,1.5,2.5)
    ctx.strokeStyle='#54efd0'
    ctx.lineWidth=.105
    ctx.beginPath()
    for(let i=0;i<=index;i++){
      const point=frames[i]
      if(point.resumed)ctx.moveTo(point.pos[0],point.pos[1])
      else ctx.lineTo(point.pos[0],point.pos[1])
    }
    ctx.stroke()
    ctx.save()
    ctx.scale(1,-1)
    ctx.font='bold .62px monospace'
    ctx.textAlign='center'
    scene.points.forEach(([x,y],i)=>{
      ctx.fillStyle='#d3ebff'
      ctx.fillText(i===0?'起點':i===scene.points.length-1?'TAG':String.fromCharCode(64+i),x,-y-.85)
    })
    ctx.restore()
    ctx.translate(f.pos[0],f.pos[1])
    ctx.rotate(f.yaw*Math.PI/180)
    ctx.fillStyle='#54efd033'
    ctx.beginPath()
    ctx.arc(0,0,.7,0,2*Math.PI)
    ctx.fill()
    ctx.lineWidth=.05
    ctx.stroke()
    ctx.fillStyle='#54efd0'
    ctx.beginPath()
    ctx.moveTo(.58,0);ctx.lineTo(-.36,.36);ctx.lineTo(-.18,0);ctx.lineTo(-.36,-.36)
    ctx.fill()
  }
  const fraction=f=>(f.t-frames[0].t)/(frames.at(-1).t-frames[0].t||1)
  function plot(){
    if(!frames.length||!panel.open)return
    for(const c of charts){
      const w=c.canvas.clientWidth,h=c.canvas.clientHeight
      if(!w||!h)continue
      const ctx=context(c.canvas,w,h)
      let min=0,max=0
      for(const f of frames){
        const v=c.value(f)
        if(v!=null){min=Math.min(min,v);max=Math.max(max,v)}
      }
      const y=v=>h-4-(h-8)*(v-min)/(max-min||1)
      ctx.strokeStyle='#294256'
      ctx.beginPath();ctx.moveTo(0,y(0));ctx.lineTo(w,y(0));ctx.stroke()
      ctx.strokeStyle=c.color
      ctx.lineWidth=1.6
      ctx.beginPath()
      let gap=true
      for(const f of frames){
        const v=c.value(f)
        if(v==null){gap=true;continue}
        const x=fraction(f)*w
        if(gap||f.resumed)ctx.moveTo(x,y(v))
        else ctx.lineTo(x,y(v))
        gap=false
      }
      ctx.stroke()
    }
    paint()
  }
  function paint(){
    const f=frames[index]
    if(!f)return
    seek.max=frames.length-1
    seek.value=index
    seek.setAttribute('aria-valuetext',stamp(f.t))
    el('atTime').textContent=stamp(f.t)
    el('endTime').textContent=stamp(frames.at(-1).t)
    el('replayMode').textContent=live?(recording?'● 即時':'錄製已停'):'◷ 回放'
    el('replayMode').classList.toggle('review',!live)
    el('replayStage').textContent=phases[f.phase]+(f.phase==='ready'?'':' · '+f.stage)
    el('replayXY').textContent='E '+fmt(f.pos[0])+'  N '+fmt(f.pos[1])+' m'
    el('replayVersion').textContent='場景 v'+f.rev
    el('frameCount').textContent=(index+1)+' / '+frames.length+' 幀'
    el('playback').textContent=playing?'暫停回放':'播放'
    el('playback').disabled=frames.length<2
    el('prevFrame').disabled=index===0
    el('nextFrame').disabled=index===frames.length-1
    el('goLive').disabled=live
    el('trends').style.setProperty('--cursor',(fraction(f)*100)+'%')
    for(const c of charts)c.output.textContent=number(c.value(f)==null?null:fmt(c.value(f)),c.unit)
    drawMap(f)
  }
  function stop(){
    playing=false
    cancelAnimationFrame(animation)
  }
  function review(i){
    stop()
    live=false
    index=i
    paint()
  }
  function play(now){
    playTime+=(now-lastTime)*parseFloat(el('playRate').value)/1000
    lastTime=now
    const previous=index
    while(index+1<frames.length&&frames[index+1].t<=playTime)index++
    if(frames[index+1]?.resumed)playTime=frames[index+1].t
    if(index===frames.length-1)stop()
    else animation=requestAnimationFrame(play)
    if(index!==previous||!playing)paint()
  }
  el('playback').onclick=()=>{
    if(playing)return review(index)
    if(index===frames.length-1)index=0
    live=false
    playing=true
    lastTime=performance.now()
    playTime=frames[index].t
    animation=requestAnimationFrame(play)
    paint()
  }
  el('prevFrame').onclick=()=>review(index-1)
  el('nextFrame').onclick=()=>review(index+1)
  seek.oninput=()=>review(+seek.value)
  el('goLive').onclick=()=>{
    stop()
    live=true
    index=frames.length-1
    paint()
  }
  function merge(data){
    if(data.reset){
      stop()
      frames=[]
      scenes={}
      session=data.session
      live=true
    }
    recording=data.enabled
    if(!data.frames.length){if(frames.length&&live)paint();return}
    const remove=frames.length?data.first-frames[0].id:0
    if(remove>0){
      frames.splice(0,remove)
      if(index<remove)stop()
      index=Math.max(0,index-remove)
    }
    frames.push(...data.frames)
    Object.assign(scenes,data.scenes)
    for(const rev of Object.keys(scenes))if(+rev<frames[0].rev)delete scenes[rev]
    if(live)index=frames.length-1
    plot()
  }
  async function poll(){
    if(!panel.open||document.hidden)return
    const controller=request=new AbortController()
    const start=performance.now()
    const timeout=setTimeout(()=>controller.abort(),4000)
    try{
      const result=await fetch('/api/analysis?session='+session+'&after='+(frames.at(-1)?.id||0),{signal:controller.signal})
      if(!result.ok)throw Error()
      const data=await result.json()
      if(request!==controller)return
      el('rtt').textContent=number(Math.round(performance.now()-start),'ms')
      el('cpu').textContent=number(data.process.cpu,'%')
      el('rss').textContent=number(data.process.rss,'MiB')
      el('planTime').textContent=number(data.plan,'ms')
      el('feedStats').replaceChildren(...data.topics.map(feed=>{
        const span=document.createElement('span')
        span.textContent=feed.topic+' · '+number(feed.hz,'Hz')+' · '+health[feed.state]
        return span
      }))
      el('recording').hidden=!data.recording||(!data.recording.frames.length&&(data.recording.reset||!frames.length))
      el('analysisNote').textContent='CPU 以單核心為 100%。'+(data.recording?
        (data.recording.enabled?'':'已停止錄製。')+'保留最近 6,000 幀、最多 32 版場景。重設任務後清空。':'ROS 2 唯讀模式僅顯示即時效能和已訂閱的 Topic。')
      if(data.recording)merge(data.recording)
      el('analysisStatus').textContent='效能即時更新'
      el('analysisStatus').className=''
    }catch{
      if(request!==controller)return
      el('analysisStatus').textContent='更新中斷 · 重試中'
      el('analysisStatus').className='warn'
      if(frames.length)review(index)
    }finally{
      clearTimeout(timeout)
      if(request===controller)timer=setTimeout(poll,500)
    }
  }
  function suspend(){
    clearTimeout(timer)
    const pending=request
    request=null
    pending?.abort()
    stop()
  }
  el('analysis').onclick=()=>{
    el('trends').hidden=!el('showCharts').checked
    el('analysisGrid').classList.toggle('noCharts',el('trends').hidden)
    panel.showModal()
    el('analysisStatus').textContent='連線中'
    poll()
  }
  el('analysisClose').onclick=()=>panel.close()
  panel.onclose=()=>{
    suspend()
    frames=[]
    scenes={}
    session=''
    el('recording').hidden=true
  }
  document.addEventListener('visibilitychange',()=>{
    if(!panel.open)return
    if(document.hidden)suspend()
    else{plot();poll()}
  })
  window.addEventListener('resize',plot)
})()
