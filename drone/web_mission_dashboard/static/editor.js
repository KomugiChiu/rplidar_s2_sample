// Classic scripts share the dashboard's $ helper. All mutations go through /api/scene.
const editorUI=(()=>{
 const get=id=>document.getElementById(id)
 const view=get('view'),speed=get('velocity'),hint=get('hint')
 const sizes={rack:[2,2],box:[1,1],wall:[4,1]}
 let data,selected=-1,kind,drag,busy=false,adjusting=false
 const buttons=[...document.querySelectorAll('[data-kind]')]
 const clone=o=>JSON.parse(JSON.stringify(o))
 function say(s,err=false){hint.textContent=s;hint.classList.toggle('error',err)}
 function clear(){
   selected=-1;kind=null;drag=null
   say('點選元件後在地圖放置，或直接拖曳現有障礙物')
   update()
 }
 function update(){
   buttons.forEach(b=>b.classList.toggle('selected',b.dataset.kind===kind))
   view.classList.toggle('adding',!!kind)
   get('remove').disabled=selected<0
   get('rotate').disabled=data?.scene.obstacles[selected]?.kind!=='wall'
 }
 function sync(d){
   if(d?.source!=='demo'){
     data=null;get('editor').hidden=true;view.classList.remove('editable');clear()
     return
   }
   if(data && d.revision<data.revision)return
   const changed=d.revision!==data?.revision
   data=d
   get('editor').hidden=false
   view.classList.add('editable')
   if(changed){
     clear()
     get('moving').checked=d.scene.moving
     if(!adjusting)speed.value=d.scene.speed*10
     get('rate').value=(speed.value/10).toFixed(1)+' m/s'
   }
 }
 async function submit(scene){
   if(!data||busy)return
   busy=true
   const revision=data.revision
   try{
     const r=await fetch('/api/scene',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({revision,scene})})
     if(!r.ok){
       const reason=(await r.json()).detail
       throw Error(typeof reason==='string'?reason:'場景格式錯誤，請使用匯出的 JSON')
     }
     const accepted=await r.json()
     if(data)sync(accepted)
   }catch(e){
     if(data){
       get('moving').checked=data.scene.moving
       speed.value=data.scene.speed*10
       get('rate').value=data.scene.speed.toFixed(1)+' m/s'
     }
     say(e.message,true)
   }finally{busy=false}
 }
 function coords(e){
   const p=new DOMPoint(e.clientX,e.clientY).matrixTransform(view.getScreenCTM().inverse())
   return [(p.x-32)/38,(419-p.y)/38]
 }
 const snap=v=>Math.round(v*2)/2
 buttons.forEach(b=>b.onclick=()=>{
   const next=b.dataset.kind===kind?null:b.dataset.kind
   clear();kind=next;update()
   if(kind)say('點選地圖放置'+b.textContent.slice(2)+'，按 Esc 取消')
 })
 view.onpointerdown=e=>{
   if(!data||busy||e.button!==0||drag)return
   const [x,y]=coords(e)
   if(kind){
     const s=clone(data.scene)
     s.obstacles.push({kind,x:snap(x),y:snap(y)})
     submit(s);return
   }
   const obj=e.target.closest('[data-index]')
   clear()
   if(!obj)return
   selected=Number(obj.dataset.index)
   const o=data.scene.obstacles[selected]
   drag={id:e.pointerId,dx:o.x-x,dy:o.y-y,preview:{...o}}
   view.setPointerCapture(e.pointerId)
   say('拖曳後放開即可移動，按 Delete 刪除')
   update()
 }
 view.onpointermove=e=>{
   if(drag?.id!==e.pointerId)return
   const [x,y]=coords(e)
   drag.preview.x=snap(x+drag.dx);drag.preview.y=snap(y+drag.dy)
 }
 view.onpointerup=e=>{
   if(drag?.id!==e.pointerId)return
   view.onpointermove(e)
   const s=clone(data.scene),o=s.obstacles[selected],p=drag.preview
   drag=null
   if(o.x!==p.x||o.y!==p.y){s.obstacles[selected]=p;submit(s)}
 }
 view.onpointercancel=clear
 function modify(remove){
   if(!data||selected<0)return
   const s=clone(data.scene)
   if(remove)s.obstacles.splice(selected,1)
   else s.obstacles[selected].turned=!s.obstacles[selected].turned
   submit(s)
 }
 get('remove').onclick=()=>modify(true)
 get('rotate').onclick=()=>modify(false)
 document.addEventListener('keydown',e=>{
   if(e.key==='Escape')clear()
   if(e.key==='Delete'&&e.target.tagName!=='INPUT')modify(true)
 })
 get('moving').onchange=e=>submit({...data.scene,moving:e.target.checked})
 speed.oninput=()=>{adjusting=true;get('rate').value=(speed.value/10).toFixed(1)+' m/s'}
 speed.onchange=()=>{adjusting=false;submit({...data.scene,speed:speed.value/10})}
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
 function items(d,pt){
   let svg='<rect x="32" y="39" width="836" height="380" fill="none" stroke="#385063"/>'
   svg+='<rect x="421.5" y="39" width="57" height="380" fill="#ffae4509" stroke="#ad7944" stroke-dasharray="6 7"/>'
   d.scene.obstacles.forEach((item,i)=>{
     const o=selected===i&&drag?drag.preview:item
     const [a,b]=sizes[o.kind],w=38*(o.turned?b:a),h=38*(o.turned?a:b)
     const color=o.kind==='box'?'#ae7842':o.kind==='wall'?'#60738a':'#325474'
     svg+='<g data-index="'+i+'" transform="translate('+pt([o.x,o.y])+')"><rect x="'+(-w/2)+'" y="'+(-h/2)+'" width="'+w+'" height="'+h+'" rx="3" fill="'+color+'" stroke="'+(selected===i?'#54efd0':'#91adca')+'" stroke-width="2"/>'
     if(o.kind==='rack'){
       for(let k=-1;k<=1;k++)for(let j=-1;j<=1;j++)svg+='<rect x="'+(k*23-10)+'" y="'+(j*23-10)+'" width="20" height="20" fill="#223c51" stroke="#517396"/>'
     }else if(o.kind==='box')svg+='<path d="M0 -18V18" stroke="#eed096" stroke-width="7"/>'
     else svg+='<path d="M'+(-w/2+6)+' '+(-h/2+6)+'L'+(w/2-6)+' '+(h/2-6)+'" stroke="#a7bdcd"/>'
     svg+='</g>'
   })
   return svg
 }
 return {sync,items}
})()
