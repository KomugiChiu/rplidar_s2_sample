// Local sensor coordinates, never fused into the vehicle map.
function paintSensor(card,s){
  if(s.text)return s.text
  if(s.src){
    const image=card.body.querySelector('img')||new Image()
    image.alt='相機預覽'
    if(!image.parentNode)card.body.replaceChildren(image)
    image.src=s.src
    return 'JPEG Q'+s.quality+' · '+s.w+' × '+s.h
  }
  const canvas=card.body.querySelector('canvas')||document.createElement('canvas')
  if(!canvas.parentNode)card.body.replaceChildren(canvas)
  const ctx=canvas.getContext('2d')
  canvas.width=480;canvas.height=240
  ctx.translate(240,120)
  ctx.strokeStyle='#355069'
  ctx.beginPath();ctx.moveTo(-240,0);ctx.lineTo(240,0);ctx.moveTo(0,-120);ctx.lineTo(0,120);ctx.stroke()
  if(s.acc){
    const series=card.series
    series.push(s.acc)
    if(series.length>120)series.shift()
    const scale=105/Math.max(1,...series.flat().map(Math.abs))
    ;['#ff9170','#54efd0','#70baff'].forEach((color,axis)=>{
      ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath()
      series.forEach((a,i)=>ctx.lineTo(236-4*(series.length-1-i),-a[axis]*scale))
      ctx.stroke()
    })
    return 'XYZ '+s.acc.join(' / ')+' m/s²'
  }
  const points=s.points, cloud=points[0]?.length===3
  const scale=93/Math.max(1,...points.map(p=>Math.hypot(...p)))
  for(const [x,y,z=0] of points){
    ctx.fillStyle=cloud?'hsl('+Math.max(20,Math.min(220,165-z*35))+' 85% 65%)':'#54efd0'
    ctx.fillRect((cloud?.7*(x-y):-y)*scale,(cloud?.35*(x+y)-.85*z:-x)*scale,3,3)
  }
  return (cloud?'XYZ 斜投影':'XY 俯視')+' · '+points.length+' 點'
}
