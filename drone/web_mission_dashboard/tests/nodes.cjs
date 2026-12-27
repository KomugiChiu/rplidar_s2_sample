// Run against a fresh dashboard in the specified mode, using an isolated ROS domain.
const {chromium}=require('playwright')
const assert=require('node:assert/strict')
const {spawn}=require('node:child_process')
const mode=process.argv[2]
;(async()=>{
  const browser=await chromium.launch({executablePath:process.env.CHROME_BIN,args:['--no-sandbox']})
  let fixture
  try{
    const p=await browser.newPage({viewport:{width:1440,height:960}})
    const errors=[]
    p.on('pageerror',e=>errors.push(e.message))
    p.setDefaultTimeout(18000)
    let scans=0
    p.on('websocket',ws=>{
      if(ws.url().includes('/ws/nodes'))ws.on('framesent',()=>scans++)
    })
    await p.goto(process.env.DASHBOARD_URL)
    const open=()=>p.click('#nodes')
    const contains=(id,text)=>p.waitForFunction(([id,text])=>document.getElementById(id).innerText.includes(text),[id,text])
    if(mode==='warehouse'){
      await p.click('[data-op=start]')
      await p.waitForSelector('[data-op=pause]')
    }
    await open()
    if(mode==='demo'){
      await contains('nodeMode','純 Demo')
      assert(await p.isHidden('#nodeGrid'))
    }else if(mode==='warehouse'){
      await contains('nodeList','mission_manager_node')
      await p.fill('#nodeSearch','mission_manager')
      await p.click('#nodeList button')
      await contains('nodeBody','/warehouse/mission/phase')
      await contains('nodeBody','收到資料')
      await contains('nodeBody','RELIABLE')
      await contains('nodeBody','服務 Service')
      assert(!((await p.innerText('#nodeBody')).includes('/rosout')))
      await p.check('#nodeSystem')
      await contains('nodeBody','/rosout')
      await p.uncheck('#nodeSystem')
      await p.click('#nodeGraph')
      await contains('nodeBody','/warehouse/landing/approved')
      await p.locator('.nodeEdge button').filter({hasText:'precision_landing_node'}).first().click()
      await contains('nodeName','precision_landing_node')
      await p.setViewportSize({width:390,height:844})
      assert(await p.evaluate(()=>document.querySelector('#nodePanel').scrollWidth<=document.querySelector('#nodePanel').clientWidth))
      await p.click('#nodePorts')
      await contains('nodeBody','/warehouse/landing/error')
    }else{
      await contains('nodeList','dashboard_bridge_node')
      fixture=spawn('.venv/bin/python',['-c',`
import rclpy
from nav_msgs.msg import Odometry
rclpy.init()
n=rclpy.create_node("test_odom", namespace="/probe")
p=n.create_publisher(Odometry,"/odom",5)
m=Odometry()
m.header.frame_id="odom"
n.create_timer(.05,lambda:p.publish(m))
rclpy.spin(n)
`],{stdio:'ignore'})
      await contains('nodeList','/probe/test_odom')
      await p.fill('#nodeSearch','/probe')
      await p.click('#nodeList button')
      await contains('nodeBody','收到資料')
      await contains('nodeBody','Hz')
      await p.evaluate(()=>{window.firstNodeRow=document.querySelector('#nodeList button')})
      fixture.kill('SIGSTOP')
      await contains('nodeBody','資料逾時')
      assert(await p.evaluate(()=>window.firstNodeRow===document.querySelector('#nodeList button')))
      fixture.kill('SIGCONT')
      await contains('nodeBody','收到資料')
      fixture.kill('SIGINT')
      await contains('nodeList','已離線')
      await contains('nodeBody','找不到')
    }
    if(mode==='warehouse'){
      // Simulate a background tab, including the visibilitychange event.
      await p.evaluate(()=>{
        Object.defineProperty(document,'hidden',{value:true,configurable:true})
        document.dispatchEvent(new Event('visibilitychange'))
      })
      const truck=await p.getAttribute('[data-part="truck"]','transform')
      await p.evaluate(value=>window.pausedTruck=value,truck)
      const before=scans
      await p.waitForTimeout(2400)
      assert.equal(before,scans)
      assert.equal(await p.getAttribute('[data-part="truck"]','transform'),truck)
      await p.evaluate(()=>{
        delete document.hidden
        document.dispatchEvent(new Event('visibilitychange'))
      })
      await p.waitForTimeout(400)
      assert(scans>before)
    }
    await p.click('#nodeClose')
    if(mode==='warehouse'){
      await p.waitForFunction(()=>document.querySelector('[data-part="truck"]').getAttribute('transform')!==window.pausedTruck)
      assert(await p.isVisible('[data-op=pause]'))
    }
    await open()
    await p.waitForSelector('#nodeScan:enabled')
    await p.click('#nodeScan')
    await p.keyboard.press('Escape')
    assert(await p.isHidden('#nodePanel'))
    assert.deepEqual(errors,[])
    console.log(mode,'Node Manager OK')
  }finally{
    if(fixture?.exitCode===null){fixture.kill('SIGCONT');fixture.kill('SIGINT')}
    await browser.close()
  }
})().catch(e=>{console.error(e);process.exitCode=1})
