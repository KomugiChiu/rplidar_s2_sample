const fs=require('node:fs')
const ticks=+require('node:child_process').execFileSync('getconf',['CLK_TCK'])
const cpu=()=>{
  const stat=fs.readFileSync('/proc/'+process.argv[2]+'/stat','utf8').split(' ')
  return (+stat[13]+ +stat[14])/ticks
}
const {chromium}=require('playwright')
const assert=require('node:assert/strict')
;(async()=>{
  const browser=await chromium.launch({executablePath:process.env.CHROME_BIN,args:['--no-sandbox']})
  const url='http://127.0.0.1:18154'
  const errors=[]
  let bytes=0,images=0
  const page=async()=>{
    const p=await browser.newPage({viewport:{width:1350,height:950}})
    p.on('websocket',ws=>ws.on('framereceived',({payload})=>{
      bytes+=Buffer.byteLength(payload)
      const camera=JSON.parse(payload).samples?.camera
      if(camera){
        assert(camera.src.startsWith('data:image/jpeg;base64,')&&!camera.pixels)
        images++
      }
    }))
    p.on('pageerror',err=>{errors.push(err);console.error(err)})
    p.setDefaultTimeout(8000)
    await p.goto(url)
    await p.waitForSelector('#connection.ok')
    await p.click('#perf')
    return p
  }
  const count=(p,n)=>p.waitForFunction(n=>document.querySelector('#refs-camera').textContent===n+' 頁',n)
  try{
    const a=await page(),b=await page()
    await count(a,0)
    await a.click('[data-preset=show]')
    await count(a,1)
    await a.waitForFunction(()=>document.querySelectorAll('#sensors :is(canvas,img)').length===5)
    assert.equal(await b.locator('#sensors :is(canvas,img)').count(),1)
    await b.check('#want-camera')
    await count(a,2)
    await b.waitForFunction(()=>document.querySelectorAll('#sensors :is(canvas,img)').length===2)
    const quality=(p,q)=>p.waitForFunction(q=>document.querySelector('#sensors').innerText.includes('JPEG Q'+q+' ')&&document.querySelector('#sensors img')?.naturalWidth===160,q)
    await quality(a,70)
    await quality(b,55)
    await b.focus('#jpegQuality')
    await b.keyboard.press('End')
    await quality(b,100)
    await quality(a,70)
    await b.click('[data-preset=eco]')
    assert.equal(await b.inputValue('#jpegQuality'),'40')
    await b.check('#want-camera')
    await quality(b,40)
    await b.click('[data-preset=standard]')
    await b.check('#want-camera')
    await quality(b,55)
    if(process.env.PERF_SHOTS)await a.screenshot({path:process.env.PERF_SHOTS+'-ros.png'})
    await a.uncheck('#want-camera')
    await count(b,1)
    await a.waitForFunction(()=>document.querySelectorAll('#sensors :is(canvas,img)').length===4)
    await b.evaluate(()=>{
      Object.defineProperty(document,'hidden',{value:true,configurable:true})
      document.dispatchEvent(new Event('visibilitychange'))
    })
    await a.waitForFunction(()=>document.querySelector('#refs-camera').textContent==='待釋放')
    await count(a,0)
    assert.equal(await a.innerText('#refStatus'),'DDS 訂閱 9')
    await b.evaluate(()=>{
      delete document.hidden
      document.dispatchEvent(new Event('visibilitychange'))
    })
    await count(a,1)
    await a.close()
    await b.waitForFunction(()=>document.querySelector('#refStatus').textContent==='DDS 訂閱 5')
    assert.match(await b.innerText('#steps'),/50 %/)
    await b.setViewportSize({width:390,height:844})
    assert(await b.evaluate(()=>document.querySelector('#perfPanel').scrollWidth<=document.querySelector('#perfPanel').clientWidth))
    // Only B remains. Compare with the same publishers and stream settings.
    for(const camera of [true,false]){
      if(!camera){
        await b.uncheck('#want-camera')
        await count(b,0)
        await b.waitForFunction(()=>document.querySelector('#refStatus').textContent==='DDS 訂閱 4')
      }
      await b.waitForTimeout(600)
      bytes=images=0
      const start=performance.now(), initial=cpu()
      await b.waitForTimeout(5000)
      const elapsed=(performance.now()-start)/1000
      console.log({camera,images,bytes,serverCPU:+((cpu()-initial)*100/elapsed).toFixed(2)})
      assert(camera?images>=10:images===0)
    }
    await b.check('#want-camera')
    await count(b,1)
    await b.close()
    assert.deepEqual(errors,[])
    console.log('Two ROS viewers, sampled previews, tab hide, 3 s expiry, resume, close OK')
  }finally{await browser.close()}
})()
