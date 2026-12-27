// Called by node_cpu.py --browser. Linux CPU seconds from Chromium's browser CDP session.
const {chromium}=require('playwright')
const assert=require('node:assert/strict')
const fs=require('node:fs')
const [url,pid,hz,seconds,mode]=process.argv.slice(2)
;(async()=>{
  const browser=await chromium.launch({executablePath:process.env.CHROME_BIN,args:['--no-sandbox']})
  try{
    const p=await browser.newPage({viewport:{width:1440,height:960}})
    const cdp=await browser.newBrowserCDPSession()
    const sample=async()=>{
      const {processInfo}=await cdp.send('SystemInfo.getProcessInfo')
      const stat=fs.readFileSync('/proc/'+pid+'/stat','utf8').split(' ')
      return {t:performance.now(),server:(+stat[13]+ +stat[14])/hz,
        processes:new Map(processInfo.map(proc=>[proc.id,proc.cpuTime]))}
    }
    const errors=[]
    p.on('pageerror',e=>errors.push(e.message))
    await p.goto(url)
    await p.waitForSelector('#connection.ok')
    if(mode==='warehouse'){
      await p.click('[data-op=start]')
      await p.waitForSelector('[data-op=pause]')
    }
    for(const panel of ['closed','open']){
      if(panel==='open'){
        await p.click('#nodes')
        await p.waitForSelector('#nodeList button')
        await p.fill('#nodeSearch','bench_0')
        await p.click('#nodeList button')
        await p.waitForSelector('.nodePort')
      }
      await p.waitForTimeout(2200)
      const start=await sample()
      await p.waitForTimeout(1000*seconds)
      const end=await sample()
      const scale=100000/(end.t-start.t)
      let cpu=0
      for(const [id,value] of end.processes){
        if(start.processes.has(id))cpu+=value-start.processes.get(id)
      }
      if(mode==='warehouse')assert(await p.locator('[data-op=pause]').count())
      console.log(JSON.stringify({mode,panel,seconds:+seconds,
        browser_pct:+(cpu*scale).toFixed(2),server_pct:+((end.server-start.server)*scale).toFixed(2)}))
    }
    assert.deepEqual(errors,[])
  }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
