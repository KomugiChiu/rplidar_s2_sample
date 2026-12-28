const topicUI=(()=>{
  const el=id=>document.getElementById(id)
  const dialog=el('manager')
  const titles={position:'定位 *',status:'飛行模式',global_path:'全域路徑',local_path:'局部路徑',battery:'電池',camera:'前視相機',cloud:'點雲',scan:'雷射掃描',depth:'深度影像',imu:'IMU',map:'地圖資訊',diagnostics:'診斷摘要',target:'降落目標'}
  let config,latest,rows={}
  const hint=(msg,warning=false)=>{
    el('notice').textContent=msg
    el('notice').classList.toggle('warn',warning)
  }
  const nameRule=/^(\/[A-Za-z_][A-Za-z0-9_]*)+$/
  const frameRule=/^[A-Za-z0-9_][A-Za-z0-9_./-]{0,99}$/
  function validate(p){
    if(p?.version!==1||typeof p.frame!=='string'||!frameRule.test(p.frame)||!p.bindings?.position)throw Error('需要版本 1、有效的座標系與定位 Topic')
    const kinds=new Map()
    for(const [key,b] of Object.entries(p.bindings)){
      if(!Object.hasOwn(config.types,key)||!config.types[key].includes(b?.type)||typeof b.topic!=='string'||!nameRule.test(b.topic)||b.topic.length>220)throw Error('請檢查 '+key+' 的訊息型別與完整 Topic 名稱')
      if(kinds.has(b.topic)&&kinds.get(b.topic)!==b.type)throw Error(b.topic+' 在設定中有訊息型別衝突')
      kinds.set(b.topic,b.type)
    }
    return p
  }
  function draft(){
    const bindings={}
    for(const [key,{input,type}] of Object.entries(rows)){
      const topic=input.value.trim()
      if(topic)bindings[key]={topic,type:type.value}
    }
    return {version:1,frame:el('frame').value.trim(),bindings}
  }
  function show(profile){
    el('bindings').replaceChildren()
    el('frame').value=profile.frame
    rows={}
    for(const [key,types] of Object.entries(config.types)){
      const binding=profile.bindings[key]
      const row=document.createElement('div')
      row.className='binding'
      const label=document.createElement('label')
      label.textContent=titles[key]
      const input=document.createElement('input')
      input.id='topic-'+key;label.htmlFor=input.id
      input.placeholder='未訂閱';input.maxLength=220
      input.autocomplete='off'
      input.value=binding?.topic||''
      const list=document.createElement('datalist')
      list.id='list-'+key
      input.setAttribute('list',list.id)
      const type=document.createElement('select')
      type.id='type-'+key
      type.setAttribute('aria-label',titles[key]+'訊息型別')
      for(const t of types){
        const opt=new Option(t,t)
        opt.disabled=config.ros&&!config.available.includes(t)
        type.add(opt)
      }
      type.value=binding?.type||types.find(t=>!config.ros||config.available.includes(t))||types[0]
      const matches=Object.entries(config.graph).filter(([,kinds])=>kinds.some(t=>types.includes(t)))
      for(const [name,kinds] of matches)list.append(new Option(kinds.join(' / '),name))
      input.oninput=()=>{
        const match=matches.find(([name])=>name===input.value)
        const t=match?.[1].find(t=>types.includes(t))
        if(t)type.value=t
      }
      const output=document.createElement('output')
      rows[key]={input,type,output}
      row.append(label,input,type,output,list)
      el('bindings').append(row)
    }
    refresh(latest)
  }
  async function scan(keep){
    const p=keep&&config?draft():null
    try{
      const r=await fetch('/api/topics',{cache:'no-store'})
      if(!r.ok)throw Error()
      const next=await r.json()
      const conflict=keep&&config&&config.revision!==next.revision
      config=next
      el('modeInfo').textContent=config.ros?'ROS 2 唯讀　·　發現 '+Object.keys(config.graph).length+' 個 Topic。點選名稱可查找相容來源，清空可取消訂閱。':'離線設定　·　展示模式可編輯與匯出設定。啟動 --ros 後才能掃描及套用。'
      el('scan').disabled=!config.ros
      el('apply').disabled=!config.ros
      show(p&&!conflict?p:config.profile)
      hint(conflict?'其他分頁已更新，已重新載入目前設定':'頻率為本機接收值。套用後所有分頁同步更新。',conflict)
    }catch{hint('無法載入 Topic 設定',true)}
  }
  function refresh(d){
    latest=d
    if(!dialog.open||!config)return
    for(const [key,{input,type,output}] of Object.entries(rows)){
      const binding=config.profile.bindings[key]
      const h=d?.health?.[key]
      let s='—'
      if(!binding&&!input.value)s='—'
      else if(binding?.topic!==input.value||binding?.type!==type.value){
        if(input.value||binding)s='未套用'
      }else if(d?.revision!==config.revision)s='請重新掃描'
      else if(h)s=({off:'按需關閉',waiting:'等待資料',stale:'逾時',invalid:'座標或值無效'})[h.state]??(h.hz==null?'已收到':h.hz.toFixed(1)+' Hz')
      setText(output,s)
      output.classList.toggle('warn',!s.includes('Hz')&&s!=='—'&&s!=='按需關閉')
    }
  }
  el('topics').onclick=()=>{dialog.showModal();scan(false)}
  el('closeTopics').onclick=()=>dialog.close()
  el('scan').onclick=()=>scan(true)
  el('restore').onclick=()=>scan(false)
  el('apply').onclick=async()=>{
    try{
      const profile=validate(draft())
      const response=await fetch('/api/topics',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({profile,revision:config.revision})})
      const data=await response.json()
      if(!response.ok)throw Error(typeof data.detail==='string'?data.detail:'設定不相容')
      config.profile=profile;config.revision=data.revision
      hint('已更新唯讀訂閱，等待新資料')
    }catch(e){hint(e.message,true)}
  }
  el('exportProfile').onclick=()=>{
    try{
      const a=document.createElement('a')
      a.download='topic-profile.json'
      a.href=URL.createObjectURL(new Blob([JSON.stringify(validate(draft()),null,2)],{type:'application/json'}))
      a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)
    }catch(e){hint(e.message,true)}
  }
  el('importProfile').onclick=()=>el('profileFile').click()
  el('profileFile').onchange=async e=>{
    const file=e.target.files[0];e.target.value=''
    if(!file)return
    try{
      if(file.size>32768)throw Error()
      show(validate(JSON.parse(await file.text())))
      hint('已載入草稿，尚未變更訂閱')
    }catch{hint('無效的 Topic 設定，請選擇版本 1 的 JSON',true)}
  }
  return {refresh}
})()
