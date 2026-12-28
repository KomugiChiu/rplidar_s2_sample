// Transactional scene editor. Never mutate a websocket snapshot in place.
const editorUI=(()=>{
 const get=id=>document.getElementById(id), view=get('view'), clone=structuredClone
 const size={rack:[2,2,2.5],box:[1,1,1],wall:[4,1,3],zone:[2,2,4]}
 const layers={grid:true,objects:true,truck:true,zones:true,margin:false,cells:false,path:true,trail:true,points:true}
 const names=['底圖','靜態物件','堆高機','禁飛區','膨脹 0.65 m','占用格','預定航線','已飛航跡','航點']
 Object.keys(layers).forEach((key,i)=>{
   const label=document.createElement('label'),el=document.createElement('input')
   el.type='checkbox';el.checked=layers[key];el.id='show-'+key
   el.onchange=()=>{layers[key]=el.checked}
   label.append(el,names[i]);get('layerPanel').append(label)
 })
 const opacity=document.createElement('input')
 opacity.type='range';opacity.min=10;opacity.max=100;opacity.value=50
 const opacityLabel=document.createElement('label')
 opacityLabel.append('占用格不透明度 ',opacity)
 get('layerPanel').append(opacityLabel)
 opacity.oninput=()=>{layers.alpha=Number(opacity.value)/100}
 opacity.oninput()
 let data,tab='scene',idx=-1,way=-1,drag,tool,ghost,polygon=[],clip,busy=false,changing=false
 let pendingSettings={}
 let past=[],future=[],box=[0,0,900,458],three,space=false
 const speed=get('velocity'),letter=i=>String.fromCharCode(65+i),snap=v=>Math.round(v*2)/2
 const buttons=[...document.querySelectorAll('[data-kind]')]
 function say(message,error=false){
   get('hint').textContent=message
   get('hint').classList.toggle('error',error)
 }
 function dims(o){
   const [a,b,c]=size[o.kind],w=o.width??a,h=o.depth??b
   return [...(o.turned?[h,w]:[w,h]),o.height??c]
 }
 function refresh(){
   const n=data?.scene.waypoints.length||0,locked=data?.state!=='ready'
   get('undo').disabled=!past.length;get('redo').disabled=!future.length
   buttons.forEach(b=>b.classList.toggle('selected',b.dataset.kind===tool?.kind))
   view.classList.toggle('adding',!!tool)
   for(const k of ['rotate','remove','copy'])get(k).disabled=idx<0
   get('finish').hidden=tool!=='polygon'
   get('finish').disabled=polygon.length<3
   get('popZone').disabled=!data?.scene.zones.length
   get('pointList').value=String(way)
   get('up').disabled=locked||way<=0
   get('down').disabled=locked||way<0||way>=n-1
   get('drop').disabled=locked||way<0
   get('addPoint').disabled=locked||n>=24
   get('validate').disabled=locked
   get('props').hidden=idx<0&&way<0
   get('space').classList.toggle('selected',space)
   get('flat').classList.toggle('selected',!space)
 }
 let previewTimer,previewKey='',previewColor='#b5cadd'
 function preview(p){
   const key=[p.x,p.y].join()
   if(key===previewKey||tool==='polygon')return
   previewKey=key;previewColor='#b5cadd'
   clearTimeout(previewTimer)
   const scene=clone(data.scene),revision=data.revision
   if(tool==='point')scene.waypoints.push(p)
   else if(tool)scene.obstacles.push({...tool,...p})
   else if(idx>=0)scene.obstacles[idx]={...p}
   else if(way>=0)scene.waypoints[way]={...p}
   else return
   previewTimer=setTimeout(async()=>{
     try{
       const res=await fetch('/api/preview',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({revision,scene})})
       const msg=(await res.json()).detail
       if(previewKey!==key||revision!==data?.revision)return
       invalidate()
       previewColor=res.ok?'#54efd0':'#ff5373'
       say(res.ok?'位置可用 · E '+p.x+' / N '+p.y+' m':typeof msg==='string'?msg:'位置超出範圍',!res.ok)
     }catch{/* The actual edit is validated independently. */}
   },65)
 }
 function clear(){
   clearTimeout(previewTimer);previewKey='';previewColor='#b5cadd'

   idx=way=-1;drag=tool=ghost=null;polygon=[]
   say(({scene:'點選物件調整尺寸與角度，拖曳移動 · Esc 取消',mission:'點選航點編輯，或在地圖拖曳 · 起點與降落點固定',library:'命名存檔只保存在此瀏覽器，可另行匯出 JSON',monitor:'檢視航跡與任務進度'})[tab])
   refresh()
 }
 function panel(name){
   tab=name
   for(const b of document.querySelectorAll('[data-tab]'))b.classList.toggle('selected',b.dataset.tab===tab)
   for(const k of ['scene','mission','library'])get(k+'Panel').hidden=k!==tab
   clear()
   if(tab==='mission'&&data?.scene.waypoints.length)select(0,true)
 }
 document.querySelectorAll('[data-tab]').forEach(b=>b.onclick=()=>panel(b.dataset.tab))
 function sync(d){
   const demo=d?.source==='demo'
   get('editor').hidden=get('mapTools').hidden=!demo
   view.classList.toggle('editable',demo)
   if(!demo){
     if(!data&&d)return
     if(data)clear()
     data=null;space=false;get('world').hidden=get('layerPanel').hidden=true
     view.removeAttribute('hidden');camera([0,0,900,458])
     past=[];future=[];return
   }
   if(data&&d.revision<data.revision)return
   const changed=d.revision!==data?.revision,state=d.state!==data?.state
   if(changed&&data&&!busy){past=[];future=[]}
   data=d
   if(changed){
     get('pointList').replaceChildren(...d.scene.waypoints.map((w,i)=>new Option(letter(i)+' · '+w.action,i)))
     get('moving').checked=d.scene.moving
     if(!changing)speed.value=d.scene.speed*10
     get('rate').value=(speed.value/10).toFixed(1)+' m/s'
     clear()
     if(tab==='mission'&&d.scene.waypoints.length)select(0,true)
   }
   if(state){
     if(d.state!=='ready'&&tab==='mission'){clear();say('重設任務後可編輯航點')}
     refresh()
   }
   setText(get('saved'),d.saved===true?'已自動儲存':d.saved===false?'檔案讀寫失敗，請匯出':'')
   setText(get('estimate'),d.failure?'受阻 · '+d.failure:d.state==='ready'?'水平 '+d.estimate[0]+' m · 預估 '+d.estimate[1]+' s':'任務執行後請重設再編輯')

 }
 async function submit(scene,mode='edit',selectWay=-1){
   if(!data||busy)return
   previewKey="";clearTimeout(previewTimer)
   busy=true
   const {revision,scene:old}=data
   try{
     const r=await fetch('/api/scene',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({revision,scene})})
     const result=await r.json()
     if(!r.ok)throw Error(typeof result.detail==='string'?result.detail:'請檢查座標、欄位範圍與數量')
     if(!data||data.revision>result.revision)return
     if(mode==='undo'){future.push(old);past.pop()}
     else{past=[...past.slice(-39),old];if(mode==='redo')future.pop();else future=[]}
     sync(result);refresh()
     if(selectWay>=0)select(selectWay,true)
     say(result.failure?'已套用 · 無法抵達'+result.failure:'已套用 · 航線已更新',!!result.failure)
   }catch(e){
     if(data){get('moving').checked=data.scene.moving;speed.value=data.scene.speed*10;speed.oninput();changing=false}
     say(e.message,true)
   }finally{
     busy=false
     if(data&&Object.keys(pendingSettings).length){
       const settings=pendingSettings;pendingSettings={}
       edit(s=>Object.assign(s,settings))
     }
   }
 }
 function edit(fn,selected=-1){
   if(!data)return
   const s=clone(data.scene);fn(s);return submit(s,'edit',selected)
 }
 function select(i,isWay=false){
   clear()
   const item=isWay?data.scene.waypoints[i]:data.scene.obstacles[i]
   if(!item||isWay&&data.state!=='ready')return
   if(isWay)way=i;else idx=i
   const form=get('props')
   form.replaceChildren()
   const field=(key,label,value,min,max,step='any')=>{
     const l=document.createElement('label'),input=document.createElement('input')
     Object.assign(input,{type:'number',name:key,value,min,max,step,required:true})
     l.append(label+' ',input);form.append(l)
   }
   field('x','東 X',item.x,isWay?.5:0,isWay?21.5:22,isWay?.5:'any')
   field('y','北 Y',item.y,isWay?.5:0,isWay?9.5:10,isWay?.5:'any')
   if(isWay){
     field('z','高度 m',item.z,.5,6);field('speed','速度 m/s',item.speed,.1,3)
     field('yaw','朝向 °',item.yaw,-180,180);field('wait','停留 s',item.wait,0,120)
     const action=document.createElement('select');action.name='action';action.ariaLabel='航點動作'
     for(const a of ['巡檢','拍照','懸停','通過'])action.add(new Option(a,a,false,a===item.action))
     form.append(action)
   }else{
     const [w,h,z]=dims(item)
     field('z','底高 m',item.z,0,8);field('width','長 m',w,.25,22);field('depth','寬 m',h,.25,22)
     field('height','高 m',z,.1,8);field('angle','角度 °',item.angle,-360,360)
   }
   const apply=document.createElement('button');apply.textContent='套用變更';form.append(apply)
   form.onsubmit=e=>{
     e.preventDefault()
     if(idx<0&&way<0)return
     const next={...item}
     for(const [k,v] of new FormData(form))next[k]=k==='action'?v:Number(v)
     if(!isWay)next.turned=false
     edit(s=>{s[isWay?'waypoints':'obstacles'][i]=next},way)
   }
   refresh()
 }
 get('pointList').onchange=e=>select(+e.target.value,true)
 for(const [id,dir] of [['up',-1],['down',1],['drop',0]])get(id).onclick=()=>edit(s=>{
   const [w]=s.waypoints.splice(way,1)
   if(dir)s.waypoints.splice(way+dir,0,w)
 },dir?way+dir:-1)
 get('validate').onclick=()=>say(data.failure?'無法抵達 '+data.failure:'全部航段可達 · 依目前堆高機位置估算，不含動態等待',!!data.failure)
 function arm(t){
   flat();clear();tool=t;refresh()
   say(t==='polygon'?'依序點選頂點，按「完成繪製」封閉禁飛區':'點選地圖放置 · Esc 取消')
 }
 buttons.forEach(b=>b.onclick=()=>arm({kind:b.dataset.kind,angle:0}))
 get('addPoint').onclick=()=>arm('point')
 get('polygon').onclick=()=>arm('polygon')
 get('finish').onclick=()=>edit(s=>s.zones.push(polygon))
 get('popZone').onclick=()=>edit(s=>s.zones.pop())
 get('undo').onclick=()=>past.length&&submit(past.at(-1),'undo')
 get('redo').onclick=()=>future.length&&submit(future.at(-1),'redo')
 get('copy').onclick=()=>{clip=clone(data.scene.obstacles[idx]);arm(clip)}
 get('remove').onclick=()=>edit(s=>s.obstacles.splice(idx,1))
 get('rotate').onclick=()=>edit(s=>{const o=s.obstacles[idx];o.turned=!o.turned;if(!o.turned)o.angle=(o.angle+180)%360})
 document.addEventListener('keydown',e=>{
   if(!data||document.querySelector('dialog[open]')||e.target.closest('input,select,textarea'))return
   if(e.key==='Escape')clear()
   if(e.key==='Delete')get('remove').click()
   if(e.ctrlKey||e.metaKey){
     const k=e.key.toLowerCase()
     if(k==='c'&&idx>=0){clip=clone(data.scene.obstacles[idx]);say('已複製 · Ctrl+V 後點地圖貼上')}
     if(k==='v'&&clip){panel('scene');arm(clip)}
     if(k==='z'||k==='y'){e.preventDefault();get(k==='y'||e.shiftKey?'redo':'undo').click()}
   }
 })
 function local(e){return new DOMPoint(e.clientX,e.clientY).matrixTransform(view.getScreenCTM().inverse())}
 const coords=warehouseMap.coords
 function camera(b){box=b;view.setAttribute('viewBox',b.join(' '))}
 function zoom(f,p={x:box[0]+box[2]/2,y:box[1]+box[3]/2}){
   if(space)return three?.zoom(f)
   if(box[2]*f<90||box[2]*f>1800)return
   camera([p.x+(box[0]-p.x)*f,p.y+(box[1]-p.y)*f,box[2]*f,box[3]*f])
 }
 view.onwheel=e=>{if(data){e.preventDefault();zoom(e.deltaY>0?1.2:1/1.2,local(e))}}
 get('plus').onclick=()=>zoom(.8);get('minus').onclick=()=>zoom(1.25)
 get('home').onclick=()=>space?three.home():camera([0,0,900,458])
 get('layers').onclick=()=>get('layerPanel').hidden=!get('layerPanel').hidden
 function flat(){
   space=false;perfUI.world(false);get('world').hidden=true;view.removeAttribute('hidden')
   get('gesture').textContent='滾輪縮放 · 拖曳平移';refresh()
   if(data)warehouseMap.draw(data,true)
 }
 get('flat').onclick=flat
 get('space').onclick=async()=>{
   try{
     clear()
     three??=(await import('./world.js')).create(get('world'))
     if(!data)return
     get('world').hidden=false;view.setAttribute('hidden','')
     space=true;perfUI.world(true);refresh();get('gesture').textContent='拖曳旋轉 · 切回 2D 編輯'
     if(data)warehouseMap.draw(data,true)
   }catch(e){flat();say('無法開啟 3D：'+e.message,true)}
 }
 view.onpointerdown=e=>{
   if(!data||busy||drag||e.button!==0)return
   const [x,y]=coords(e),p={x:snap(x),y:snap(y)}
   if(tool==='point')return edit(s=>s.waypoints.push(p),data.scene.waypoints.length)
   if(tool==='polygon'){polygon.push(p);refresh();return}
   if(tool)return edit(s=>s.obstacles.push({...tool,...p}))
   const obj=e.target.closest('[data-index]'),wp=e.target.closest('[data-point]')
   if(!obj&&!wp)clear()
   idx=way=-1
   view.setPointerCapture(e.pointerId)
   if(tab==='scene'&&obj)idx=+obj.dataset.index
   else if(tab==='mission'&&wp&&data.state==='ready')way=+wp.dataset.point
   if(idx<0&&way<0){drag={id:e.pointerId,pan:local(e)};return}
   const o=way>=0?data.scene.waypoints[way]:data.scene.obstacles[idx]
   drag={id:e.pointerId,cx:e.clientX,cy:e.clientY,dx:o.x-x,dy:o.y-y,preview:{...o}}
 }
 view.onpointermove=e=>{
   const [x,y]=coords(e)
   if(tool){ghost={x:snap(x),y:snap(y)};preview(ghost)}
   if(drag?.id!==e.pointerId)return
   if(drag.pan){
     const p=local(e);camera([box[0]+drag.pan.x-p.x,box[1]+drag.pan.y-p.y,...box.slice(2)])
   }else{Object.assign(drag.preview,{x:snap(x+drag.dx),y:snap(y+drag.dy)});preview(drag.preview)}
 }
 view.onpointerleave=()=>{if(ghost){ghost=null;invalidate()}}
 view.onpointerup=e=>{
   if(drag?.id!==e.pointerId)return
   if(e.clientX!==drag.cx||e.clientY!==drag.cy)view.onpointermove(e)
   const p=drag.preview;drag=null;clearTimeout(previewTimer);previewKey=""
   if(!p){clear();return}
   const k=way>=0?'waypoints':'obstacles',i=way>=0?way:idx,o=data.scene[k][i]
   if(o.x!==p.x||o.y!==p.y)edit(s=>{s[k][i]=p},way)
   else select(i,way>=0)
 }
 view.onpointercancel=clear
 function setting(key,value){
   if(busy)pendingSettings[key]=value
   else edit(s=>s[key]=value)
 }
 get('moving').onchange=e=>setting('moving',e.target.checked)
 speed.oninput=()=>{changing=true;get('rate').value=(speed.value/10).toFixed(1)+' m/s'}
 speed.onchange=()=>{changing=false;setting('speed',speed.value/10)}
 get('save').onclick=()=>{
   const a=document.createElement('a')
   a.href=URL.createObjectURL(new Blob([JSON.stringify(data.scene,null,2)],{type:'application/json'}))
   a.download='warehouse.json';a.click()
   setTimeout(()=>URL.revokeObjectURL(a.href),1000)
 }
 get('load').onclick=()=>get('file').click()
 get('file').onchange=async e=>{
   const file=e.target.files[0];e.target.value=''
   if(!file)return
   try{
     if(file.size>65536)throw Error()
     const scene=JSON.parse(await file.text())
     if(scene?.version!==1)throw Error()
     await submit(scene)
   }catch{say('無法載入，請選擇有效的場景 JSON（64 KB 以內）',true)}
 }
 const library='flightdeck.v1'
 function entries(){return JSON.parse(localStorage.getItem(library)||'[]')}
 function list(rows){
   get('entries').replaceChildren(...rows.map((r,i)=>new Option(r.name,i)))
   get('erase').disabled=get('restoreEntry').disabled=!rows.length
 }
 function save(rows){
   try{localStorage.setItem(library,JSON.stringify(rows));list(rows);say('已更新瀏覽器存檔')}
   catch{say('無法寫入瀏覽器，請匯出 JSON',true)}
 }
 try{list(entries())}catch{say('瀏覽器存檔不可用',true)}
 get('store').onclick=()=>{
   const name=get('name').value.trim(),type=get('type').selectedIndex
   if(!name)return say('請輸入名稱',true)
   const {waypoints,...map}=data.scene
   save([{name:get('type').value+' · '+name,value:[data.scene,map,{waypoints}][type]},...entries()])
 }
 get('restoreEntry').onclick=()=>submit({...data.scene,...entries()[get('entries').value].value})
 get('erase').onclick=()=>{
   const rows=entries(),i=get('entries').selectedIndex
   if(confirm('刪除 '+rows[i].name+'？')){rows.splice(i,1);save(rows)}
 }
 get('factory').onclick=()=>submit({version:1,speed:.3,obstacles:[5,17].flatMap(x=>[2,5].map(y=>({kind:'rack',x,y})))})
 function keys(d){
   const l=layers
   return [
     JSON.stringify([d.revision,l.objects,l.zones,l.truck,l.margin,idx,idx>=0&&drag?.preview,tool,ghost,polygon,previewColor]),
     JSON.stringify([d.revision,l.points,way,way>=0&&drag?.preview])
   ]
 }
 function items(d,pt,unit){
   let svg='<rect x="32" y="39" width="836" height="380" fill="none" stroke="#385063"/>'
   if(layers.truck)svg+='<rect x="421.5" y="39" width="57" height="380" fill="#ffae4509" stroke="#ad7944" stroke-dasharray="6 7"/>'
   const poly=points=>'<polygon points="'+points.map(p=>pt([p.x,p.y])).join(' ')+'" fill="#fc596638" stroke="#ff798d" stroke-width="2"/>'
   if(layers.zones)svg+=d.scene.zones.map(poly).join('')
   if(polygon.length)svg+=poly(ghost?[...polygon,ghost]:polygon)
   const outline=(w,h,fill,stroke)=>'<rect x="'+(-w/2)+'" y="'+(-h/2)+'" width="'+w+'" height="'+h+'" rx="2" fill="'+fill+'" stroke="'+stroke+'" stroke-width="2"/>'
   function shape(o,i){
     const [a,b]=dims(o),w=unit*a,h=unit*b
     const color={wall:'#60738a',box:'#b27b47',rack:'#305a79',zone:'#f4526644'}[o.kind]
     let inner=layers.margin?outline(w+unit*1.3,h+unit*1.3,'#fa9b3526','#fa9b3588'):''
     inner+=outline(w,h,color,i<0||drag&&idx===i?previewColor:idx===i?'#54efd0':o.kind==='zone'?'#ff718c':'#92afc5')
     if(o.kind==='rack'){
       for(const x of [-1,0,1])for(const y of [-1,0,1])
         inner+='<g transform="translate('+x*w*.3+','+y*h*.3+')">'+outline(w*.25,h*.25,'#152e43','#426180')+'</g>'
     }
     if(o.kind==='box')inner+='<path stroke="#efd3a3" stroke-width="'+w*.14+'" d="M0 '+(-h/2)+'v'+h+'"/>'
     return '<g '+(i<0?'opacity=".7" pointer-events="none"':'data-index="'+i+'"')+' transform="translate('+pt([o.x,o.y])+')'+(o.angle?' rotate('+(-o.angle)+')':'')+'">'+inner+'</g>'
   }
   d.scene.obstacles.forEach((o,i)=>{
     if(o.kind==='zone'?layers.zones:layers.objects)svg+=shape(i===idx&&drag?.preview?drag.preview:o,i)
   })
   if(tool&&ghost){
     if(tool.kind)svg+=shape({...tool,...ghost},-1)
     else svg+='<circle transform="translate('+pt([ghost.x,ghost.y])+')" r="8" fill="'+previewColor+'"/>'
   }
   return svg
 }
 function points(d,pt){
   if(!layers.points)return ''
   return d.points.map(([x,y],i)=>{
     const end=i===d.points.length-1,label=!i?'START':end?'TAG':letter(i-1)
     if(way===i-1&&i&&drag?.preview)({x,y}=drag.preview)
     const sel=i&&way===i-1
     return '<g '+(i&&!end?'data-point="'+(i-1)+'"':'')+' transform="translate('+pt([x,y])+')"><circle r="13" fill="'+(sel?'#147664':'#102d3e')+'" stroke="'+(sel?'#54efd0':'#b7cee4')+'" stroke-width="2"/><text text-anchor="middle" y="'+(i&&!end?5:32)+'" font-size="16" fill="white">'+label+'</text></g>'
   }).join('')
 }
 // Local interactions must repaint even when no telemetry values changed.
 let repaint=0
 function invalidate(){
   if(repaint||!data)return
   repaint=requestAnimationFrame(()=>{
     repaint=0
     if(data)warehouseMap.draw(data,true)
   })
 }
 for(const type of ['click','input','change','keydown','pointerdown','pointerup','pointercancel']){
   document.addEventListener(type,invalidate,true)
 }
 view.addEventListener('pointermove',()=>{if(tool||drag?.preview)invalidate()})
 return {sync,items,points,layers,say,keys,world:()=>space?three:null}
})()
