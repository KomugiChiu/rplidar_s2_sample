// The editor, hit testing and SVG renderer share the same ENU projection.
const warehouseMap = (() => {
  const view = document.getElementById('view')
  const unit = 38, east = 32, north = 419
  const point = ([x,y]) => [east+x*unit,north-y*unit].join(',')
  function coords(event) {
    const p = new DOMPoint(event.clientX,event.clientY).matrixTransform(view.getScreenCTM().inverse())
    return [(p.x-east)/unit,(north-p.y)/unit]
  }
  const group = {}
  let source, sceneKey, pointKey, cellKey, revision, trail=[], frame=0, previous
  const reduced = matchMedia('(prefers-reduced-motion: reduce)')
  function attr(node,key,value) {
    if(node.getAttribute(key)!==value)node.setAttribute(key,value)
  }
  function show(node,visible) {
    attr(node,'display',visible?'inline':'none')
  }
  // Keep receiving the latest synthetic pose, but don't repaint an obscured map.
  let deferred, pending, delay, lastPaint=-Infinity
  const panels=[document.getElementById('nodePanel'),document.getElementById('analysisPanel')]
  const covered=()=>document.hidden||panels.some(panel=>panel.open)
  function resume(){
    if(deferred&&!covered())draw(deferred)
  }
  for(const panel of panels)panel.addEventListener('close',resume)
  document.addEventListener('visibilitychange',resume)
  function clear(){
    deferred=pending=null
    clearTimeout(delay)
    cancelAnimationFrame(frame)
    previous=source=sceneKey=pointKey=cellKey=revision=undefined
    trail=[]
    view.replaceChildren()
  }
  function mount(mode){
    clear()
    source=mode
    view.innerHTML=`
      <defs><pattern id="grid" width="${unit}" height="${unit}" x="${mode==='demo'?east:450}" y="${mode==='demo'?north:229}" patternUnits="userSpaceOnUse"><path d="M${unit} 0H0V${unit}" fill="none" stroke="#23394a"/></pattern></defs>
      <rect data-part="grid" width="900" height="458" fill="url(#grid)"/>
      <g font-family="monospace" font-size="16" fill="#98afc4" pointer-events="none">
        <text x="855" y="33">N</text><path d="M860 40l-10 26 10-5 10 5Z" fill="#d4e4ee"/>
        <text data-part="scale" x="22" y="34"></text><text data-part="waiting" x="370" y="225"></text>
      </g>
      <g data-part="objects"></g>
      <g pointer-events="none">
        <path data-part="cells" fill="#ff5579" stroke="#ff899c99"/>
        <rect data-part="margin" width="${2.8*unit}" height="${3.8*unit}" x="${-1.4*unit}" y="${-1.9*unit}" fill="#fa9b3526" stroke="#fa9b3588"/>
        <polyline data-part="route" fill="none" stroke="#91aeca" stroke-width="3" stroke-dasharray="10 8"/>
        <polyline data-part="local" fill="none" stroke="#ffae45" stroke-width="3"/>
        <circle data-part="target" r="10" fill="none" stroke="#ed89ee" stroke-width="3"/>
        <polyline data-part="trail" fill="none" stroke="#54efd0" stroke-width="4"/>
        <g data-part="truck"><rect x="-25" y="-30" width="50" height="58" rx="6" fill="#eb9339"/><path stroke="#ffc886" stroke-width="5" d="M-13 -47v17M13 -47v17"/><rect x="-19" y="-18" width="38" height="29" fill="#563c26"/></g>
      </g>
      <g data-part="points"></g>
      <g data-part="drone" pointer-events="none">
        <circle r="40" fill="#54efd01d" stroke="#54efd0"/>
        <path stroke="white" stroke-width="6" d="M-15 -15L15 15M-15 15L15 -15"/>
        ${[-15,15].flatMap(a=>[-15,15].map(b=>`<circle cx="${a}" cy="${b}" r="10" fill="#092232" stroke="#54efd0" stroke-width="3"/>`)).join('')}
        <circle r="7" fill="white"/>
        ${mode==='demo'?'<path d="M20 -6L34 0L20 6Z" fill="#54efd0"/>':''}
      </g>`
    for(const el of view.querySelectorAll('[data-part]'))group[el.dataset.part]=el
    for(const name of ['truck','margin','target','drone'])show(group[name],false)
  }
  function line(node,points,project){
    attr(node,'points',points.map(project).join(' '))
  }
  function telemetry(d){
    if(revision!==d.revision||!d.pos)trail=[]
    revision=d.revision
    if(d.pos&&(!trail.length||Math.hypot(d.pos[0]-trail.at(-1)[0],d.pos[1]-trail.at(-1)[1])>.02)){
      trail.push(d.pos)
      if(trail.length>600)trail.shift()
    }
    let extent=1
    for(const path of [trail,d.global_path,d.local_path,d.target?[d.target]:[]]){
      for(const [x,y] of path)extent=Math.max(extent,Math.abs(x),Math.abs(y))
    }
    const scale=Math.min(unit,185/extent)
    const project=([x,y])=>[450+x*scale,229-y*scale].join(',')
    line(group.route,d.global_path,project)
    line(group.local,d.local_path,project)
    line(group.trail,trail,project)
    show(group.target,!!d.target)
    if(d.target)attr(group.target,'transform','translate('+project(d.target)+')')
    show(group.drone,!!d.pos)
    if(d.pos)attr(group.drone,'transform','translate('+project(d.pos)+')')
    setText(group.scale,'GRID '+fmt(unit/scale)+' m')
    setText(group.waiting,d.pos?'':'等待有效定位資料')
  }
  function warehouse(d){
    const l=editorUI.layers
    const [scene,points]=editorUI.keys(d)
    if(scene!==sceneKey){
      group.objects.innerHTML=editorUI.items(d,point,unit)
      sceneKey=scene
    }
    if(points!==pointKey){
      group.points.innerHTML=editorUI.points(d,point)
      pointKey=points
    }
    for(const k of ['truck','margin','grid','cells','trail'])show(group[k],l[k])
    if(l.cells){
      const key=JSON.stringify(d.cells)
      if(key!==cellKey){
        const half=unit/4-.5
        attr(group.cells,'d',d.cells.map(([i,j])=>'M'+point([i/2,j/2])+`m-${half} -${half}h${2*half}v${2*half}h-${2*half}Z`).join(''))
        cellKey=key
      }
      attr(group.cells,'opacity',String(l.alpha))
    }
    show(group.route,l.path)
    if(l.path)line(group.route,d.route,point)
    if(l.trail)line(group.trail,d.trail,point)
    show(group.drone,true)
  }
  function draw(d,force=false){
    clearTimeout(delay)
    pending=null
    if(covered()){

      cancelAnimationFrame(frame)
      previous=null
      deferred=d
      return
    }
    deferred=null
    if(source!==d.source)mount(d.source)
    setText($('coords'),d.pos?'E '+fmt(d.pos[0])+'   N '+fmt(d.pos[1])+' m':'—')
    const period=1000/perfUI.fps()
    const due=lastPaint+period-performance.now()
    if(!force&&due>1&&previous?.revision===d.revision&&previous?.state===d.state&&
       (d.source==='demo'||!!previous.pos===!!d.pos)){
      pending=d
      delay=setTimeout(()=>draw(pending,true),due)
      return
    }
    if(source!=='demo'){
      previous=d
      lastPaint=performance.now()
      perfUI.paint()
      return telemetry(d)
    }
    const world=editorUI.world()
    if(world)world.render(d,editorUI.layers)
    else warehouse(d)
    cancelAnimationFrame(frame)
    const from=previous
    const start=performance.now()
    const animate=perfUI.smooth()&&period<95&&from&&from.world===world&&from.revision===d.revision&&from.state===d.state&&
      d.t>from.t&&d.t-from.t<=.25&&!reduced.matches&&!document.hidden
    previous={...d,world}
    let next=start
    function move(now){
      if(editorUI.world()!==world||covered()||pending)return
      if(animate&&now<next-1){
        frame=requestAnimationFrame(move)
        return
      }
      next+=period
      lastPaint=now
      perfUI.paint()
      const f=animate?Math.min(1,Math.max(0,(now-start+period)/90)):1
      const pos=f===1?d.pos:d.pos.map((v,i)=>from.pos[i]+(v-from.pos[i])*f)
      const truck=f===1?d.truck:from.truck+(d.truck-from.truck)*f
      if(world)world.move(pos,truck,d.yaw)
      else{
        const location='translate('+point([11,truck])+')'
        attr(group.truck,'transform',location)
        attr(group.margin,'transform',location)
        attr(group.drone,'transform','translate('+point(pos)+') rotate('+(-d.yaw)+')')
      }
      if(f<1)frame=requestAnimationFrame(move)
    }
    move(start)
  }
  return {draw,clear,coords}
})()
