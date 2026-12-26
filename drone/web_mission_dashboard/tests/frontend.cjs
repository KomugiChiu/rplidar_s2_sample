// Run against an isolated fresh demo. No wall-clock FPS threshold required.
const {chromium}=require('playwright')
const assert=require('node:assert/strict')
const fs=require('node:fs')
;(async()=>{
 const browser=await chromium.launch({executablePath:process.env.CHROME_BIN,args:['--no-sandbox']})
 try{
   const p=await browser.newPage({viewport:{width:1440,height:1000}})
   const errors=[], frames=[]
   p.setDefaultTimeout(6000)
   p.on('pageerror',e=>errors.push(e.message))
   p.on('websocket',ws=>ws.on('framereceived',({payload})=>frames.push(payload)))
   await p.addInitScript(()=>{
     window.WebSocket=class extends WebSocket{
       constructor(...args){super(...args);window.testSocket=this}
     }
   })
   await p.goto(process.env.DASHBOARD_URL||'http://127.0.0.1:18080')
   await p.waitForSelector('[data-index="0"]')
   await p.evaluate(()=>{
     window.rack=document.querySelector('[data-index="0"]')
     window.metric=document.querySelector('#metrics div')
     window.edits=0
     window.moves=0
     new MutationObserver(records=>window.edits+=records.length).observe(document.querySelector('[data-part="objects"]'),{childList:true,subtree:true,attributes:true})
     new MutationObserver(records=>window.moves+=records.length).observe(document.querySelector('[data-part="truck"]'),{attributes:true,attributeFilter:['transform']})
   })
   await p.waitForTimeout(550)
   assert(frames.length>=3)
   assert(frames.slice(1).every(f=>f==='{}'))
   const first=frames[0].length
   await p.click('[data-op=start]')
   await p.waitForSelector('[data-op=pause]')
   const start=frames.length
   await p.waitForTimeout(1600)
   const delta=frames.slice(start)
   const report=await p.evaluate(()=>({
     edits:window.edits,moves:window.moves,
     same:window.rack===document.querySelector('[data-index="0"]')&&window.metric===document.querySelector('#metrics div')
   }))
   console.log({...report,frames:delta.length,first,mean:Math.round(delta.reduce((s,x)=>s+x.length,0)/delta.length)})
   assert(report.same&&report.edits===0&&report.moves>0)
   assert(delta.length>5&&delta.every(frame=>!('scene' in JSON.parse(frame))))
   for(let i=0;i<3;i++){
     await p.click('[data-op=pause]');await p.click('[data-op=resume]')
   }
   await p.click('[data-op=pause]')
   await p.waitForSelector('[data-op=resume]')
   assert(await p.locator('#events article').count()>5)
   await p.fill('#eventSearch','暫停')
   assert.equal(await p.locator('#events article').count(),4)
   const file=p.waitForEvent('download')
   await p.click('#exportEvents')
   const csv=fs.readFileSync(await (await file).path(),'utf8')
   assert.equal(csv.trim().split('\r\n').length,5)
   assert(!csv.includes('繼續巡檢'))
   await p.evaluate(()=>testSocket.close())
   await p.waitForSelector('#view [data-index]',{state:'detached'})
   await p.waitForSelector('[data-op=resume]')
   assert.equal(await p.locator('#events article').count(),4)
   await p.fill('#eventSearch','')
   await p.click('[data-op=reset]')
   await p.waitForSelector('[data-op=start]')
   assert.equal(await p.locator('#events article').count(),1)
   await p.setViewportSize({width:390,height:844})
   assert(await p.evaluate(()=>document.documentElement.scrollWidth<=390))
   assert.deepEqual(errors,[])
   console.log('Delta updates, events, CSV and reconnection OK')
 }finally{await browser.close()}
})()
