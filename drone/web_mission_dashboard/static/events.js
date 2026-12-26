// History belongs to the current simulator session. ROS status is never simulated.
const missionEvents=(()=>{
  const search=document.getElementById('eventSearch')
  const download=document.getElementById('exportEvents')
  let rows=null, matches=[]
  function filter(){
    const term=search.value.trim().toLowerCase()
    matches=(rows||[]).filter(([t,s])=>(clock(t)+' '+s).toLowerCase().includes(term))
    download.disabled=!matches.length
    setText($('eventCount'),matches.length+' / '+(rows?.length||0))
    const list=$('events')
    const scroll=list.scrollTop,oldHeight=list.scrollHeight
    const fragment=document.createDocumentFragment()
    for(const [time,message] of matches){
      const item=document.createElement('article')
      const stamp=document.createElement('small')
      stamp.textContent=clock(time)
      item.append(stamp,message)
      fragment.append(item)
    }
    if(!matches.length)fragment.append('沒有符合的事件')
    list.replaceChildren(fragment)
    if(scroll)list.scrollTop=scroll+list.scrollHeight-oldHeight
  }
  function update(d){
    const demo=d?.source==='demo'
    $('historyTools').hidden=!demo
    setText($('logTitle'),demo?'任務事件':'接收狀態')
    if(!demo){
      rows=null
      setText($('eventCount'),'')
      if(d)setHTML($('events'),'<article>定位　'+(d.pos?'有效':'無效或逾時')+'</article><article>模式　'+(d.nav!=null?'收到':'未收到或逾時')+'</article>')
      return
    }
    if(rows===d.events)return
    rows=d.events
    filter()
  }
  search.oninput=()=>{$('events').scrollTop=0;filter()}
  download.onclick=()=>{
    const lines=matches.map(([t,s])=>[t.toFixed(3),clock(t),'"'+s.replaceAll('"','""')+'"'].join(','))
    const blob=new Blob(['\uFEFF秒數,任務時間,事件\r\n',lines.join('\r\n')],{type:'text/csv;charset=utf-8'})
    const a=document.createElement('a')
    a.download='flightdeck-events.csv'
    a.href=URL.createObjectURL(blob)
    a.click()
    setTimeout(()=>URL.revokeObjectURL(a.href),1000)
  }
  return {update}
})()
