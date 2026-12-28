// Start a fresh demo. Set SERVER_PID to include Linux process CPU costs.
const {chromium}=require('playwright')
const assert=require('node:assert/strict')
const fs=require('node:fs')
const {execFileSync}=require('node:child_process')
const ticks=+execFileSync('getconf',['CLK_TCK'])
;(async()=>{
  const browser=await chromium.launch({executablePath:process.env.CHROME_BIN,args:['--no-sandbox','--enable-unsafe-swiftshader']})
  const url=process.env.DASHBOARD_URL||'http://127.0.0.1:18080'
  const p=await browser.newPage({viewport:{width:1440,height:960}})
  const errors=[]
  p.on('pageerror',e=>{errors.push(e.message);console.error(e)})
  p.setDefaultTimeout(8000)
  const cdp=await browser.newBrowserCDPSession()
  let received=0,bytes=0
  p.on('websocket',ws=>ws.on('framereceived',({payload})=>{received++;bytes+=Buffer.byteLength(payload)}))
  const sample=async()=>{
    const {processInfo}=await cdp.send('SystemInfo.getProcessInfo')
    const pid=process.env.SERVER_PID
    const stat=pid?fs.readFileSync('/proc/'+pid+'/stat','utf8').split(' '):[]
    return {time:performance.now(),received,bytes,server:(+stat[13]+ +stat[14])/ticks,
            cpu:new Map(processInfo.map(proc=>[proc.id,proc.cpuTime]))}
  }
  const click=id=>p.click('#'+id)
  const record=async()=>p.evaluate(async()=>(await (await fetch('/api/analysis')).json()).recording)
  const preset=async name=>{
    await click('perf')
    await p.click('[data-preset='+name+']')
  }
  const switchRecording=async enabled=>{
    const reply=p.waitForResponse(r=>r.url().endsWith('/api/replay'))
    await p.setChecked('#recordReplay',enabled)
    assert((await reply).ok())
  }
  const action=async(name,next)=>{
    await p.click('[data-op='+name+']')
    await p.waitForSelector('[data-op='+next+']')
  }
  const reset=async()=>{
    await action('pause','resume')
    await action('reset','start')
  }
  try{
    await p.goto(url)
    await p.waitForSelector('[data-op=start]')
    const reports=[]
    for(const name of ['standard','eco']){
      await preset(name)
      assert.equal(await p.inputValue('#wsLimit'),name==='eco'?'2':'10')
      await click('perfClose')
      await action('start','pause')
      await p.waitForTimeout(1100)
      const a=await sample()
      await p.waitForTimeout(6000)
      const b=await sample()
      let cpu=0
      for(const [id,t] of b.cpu)if(a.cpu.has(id))cpu+=t-a.cpu.get(id)
      const seconds=(b.time-a.time)/1000
      const report={name,frames:b.received-a.received,bytes:b.bytes-a.bytes,
        browserCPU:+(100*cpu/seconds).toFixed(2),serverCPU:+(100*(b.server-a.server)/seconds).toFixed(2)}
      console.log(report)
      reports.push(report)
      assert((await record()).frames.length>50)
      await reset()
    }
    assert(reports[1].frames<reports[0].frames*.5&&reports[1].bytes<reports[0].bytes)
    await preset('standard')
    await p.check('#showStats')
    await switchRecording(false)
    await click('perfClose')
    await action('start','pause')
    const n=(await record()).frames.length
    await p.waitForTimeout(2200)
    assert.equal((await record()).frames.length,n)
    await click('perf')
    await p.waitForFunction(()=>document.getElementById('perfCPU').textContent.includes('%')&&parseFloat(document.getElementById('perfFPS').textContent)>0)
    assert.match(await p.innerText('#perfRAM'),/MiB/)
    assert.match(await p.innerText('#perfNet'),/KiB/)
    console.log(await p.innerText('#perfBar'))
    await switchRecording(true)
    await p.waitForTimeout(400)
    const rec=await record()
    assert(rec.frames[n].resumed&&rec.frames[n].acc===null)
    if(process.env.PERF_SHOTS)await p.screenshot({path:process.env.PERF_SHOTS+'-desktop.png'})
    await p.setViewportSize({width:390,height:844})
    assert(await p.evaluate(()=>document.documentElement.scrollWidth<=390&&document.querySelector('#perfPanel').scrollWidth<=document.querySelector('#perfPanel').clientWidth))
    if(process.env.PERF_SHOTS)await p.screenshot({path:process.env.PERF_SHOTS+'-mobile.png'})
    await p.click('[data-preset=show]')
    await p.waitForSelector('#world canvas,#world svg')
    await p.click('[data-preset=eco]')
    await p.waitForSelector('#view:visible')
    await p.reload()
    await p.waitForSelector('[data-op=pause]')
    await click('perf')
    assert.equal(await p.inputValue('#fpsLimit'),'5')
    assert(await p.isChecked('#recordReplay'))
    await click('perfClose')
    await reset()
    assert.deepEqual(errors,[])
    console.log('Presets, stats, recording gap, mobile, 3D, session reload OK')
  }finally{await browser.close()}
})()
