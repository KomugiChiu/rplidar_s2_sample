// Run against a fresh, isolated demo server. Exercises the actual HTTP edit path.
const {chromium}=require('playwright')
const assert=require('node:assert/strict')
;(async()=>{
  const browser=await chromium.launch({executablePath:process.env.CHROME_BIN,args:['--no-sandbox']})
  try{
    const p=await browser.newPage({viewport:{width:1440,height:940}})
    const errors=[]
    p.on('pageerror',e=>errors.push(e.message))
    await p.goto(process.env.DASHBOARD_URL||'http://127.0.0.1:18080')
    await p.waitForSelector('[data-op=start]')
    const results=await p.evaluate(async()=>{
      const scene={speed:.3,obstacles:[{kind:'zone',x:14,y:6,width:1,depth:8}],zones:[]}
      for(const x of [4,6,8,16,18])for(const y of [9.5,5.5]){
        scene.zones.push(Array.from({length:32},(_,i)=>({
          x:x+.4*Math.cos(Math.PI*i/16),y:y+.4*Math.sin(Math.PI*i/16)
        })))
      }
      const edit=(revision,scene)=>fetch('/api/scene',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({revision,scene})})
      await fetch('/api/start',{method:'POST'})
      const contact=await edit(0,{speed:.3,obstacles:[{kind:'box',x:1,y:2,width:.7}]})
      const start=performance.now()
      const replies=await Promise.all([edit(0,scene),edit(0,scene)])
      const ms=performance.now()-start
      const accepted=await replies.find(r=>r.ok).json()
      await new Promise(resolve=>setTimeout(resolve,500))
      const data=await (await fetch('/api/analysis')).json()
      return {contact:contact.status,status:replies.map(r=>r.status).sort(),ms,plan:data.plan,
              route:accepted.estimate[0],phase:data.recording.frames.at(-1).phase}
    })
    console.log('Live scene edit',results)
    assert.equal(results.contact,422)
    assert.deepEqual(results.status,[200,409])
    assert.equal(results.route,44)
    assert.equal(results.phase,'takeoff')
    assert.deepEqual(errors,[])
  }finally{await browser.close()}
})()
