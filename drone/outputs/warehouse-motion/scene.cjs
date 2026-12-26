// Orthographic warehouse storyboard. Units are illustrative metres and seconds.
const fs=require('node:fs'),{createCanvas}=require('@napi-rs/canvas')
const canvas=createCanvas(1920,1080),g=canvas.getContext('2d')
const ink='#142f43',teal='#008b80',aqua='#57f4d3',orange='#ed751b',white='#fff',grey='#91aabc'
const clamp=n=>Math.min(1,Math.max(0,n)),smooth=n=>(n=clamp(n),n*n*(3-2*n))
const ramp=(t,a,b)=>smooth((t-a)/(b-a))
const P=(x,y,z=0)=>[120+55*x-5*y,239+45*y-32*z]
function path(points,fill,stroke,w=1,dash=[]){
 g.beginPath();points.forEach(([x,y],i)=>i?g.lineTo(x,y):g.moveTo(x,y))
 if(fill){g.closePath();g.fillStyle=fill;g.fill()}
 if(stroke){g.strokeStyle=stroke;g.lineWidth=w;g.setLineDash(dash);g.stroke();g.setLineDash([])}
}
function line(a,b,c,w,dash){path([a,b],null,c,w,dash)}
function rect(x,y,w,h,c){g.fillStyle=c;g.fillRect(x,y,w,h)}
function label(s,x,y,size,c=ink,b=true,align='left'){
 g.fillStyle=c;g.textAlign=align;g.font=(b?'bold ':'')+size+'px "Noto Sans CJK TC"';g.fillText(s,x,y)
}
function oval([x,y],a,b,c,s,w=1){
 g.beginPath();g.ellipse(x,y,a,b,0,0,2*Math.PI)
 if(c){g.fillStyle=c;g.fill()}
 if(s){g.strokeStyle=s;g.lineWidth=w;g.setLineDash([]);g.stroke()}
}
function slab(x,y,z,w,d,c,edge){
 path([P(x,y,z),P(x+w,y,z),P(x+w,y+d,z),P(x,y+d,z)],c,edge)
}
function box(x,y,z,w,d,h,top,front,side){
 const a=P(x,y+d,z+h),b=P(x+w,y+d,z+h),e=P(x+w,y,z+h)
 path([b,e,P(x+w,y,z),P(x+w,y+d,z)],side)
 path([a,b,P(x+w,y+d,z),P(x,y+d,z)],front)
 slab(x,y,z+h,w,d,top)
}
function rack(x,y,w,d,h){
 slab(x-.12,y-.1,0,w+.55,d+.46,'#26374823')
 slab(x,y,0,w+.18,d+.14,'#20344645')
 box(x,y,0,w,d,h*.72,'#38516a','#223d57','#1b4665')
 let n=Math.round(w/1.02),m=Math.round(d/1.24)
 for(let j=0;j<3;j++){
  let z=j*h/3
  box(x,y,z,w,d,.13,'#a6c3cd','#2e709f','#0a345c')
  for(let i=0;i<n;i++)for(let k=0;k<m;k++){
   let a=x+i*w/n+.04,b=y+k*d/m+.04,W=w/n-.08,D=d/m-.08
   let H=h/3*(.61+.065*((i*3+j+k)%4)),Z=z+.13+H
   box(a,b,z+.13,W,D,H,'#f1d3a9',i%2?'#c18e61':'#d5a273','#9e7148')
   slab(a+.43*W,b,Z,W*.15,D,'#dbb686')
   if((i+j)%3!==1)slab(a+.1,b+.13,Z,.21,.19,'#fff8e9')
   if(k===m-1)line(P(a+.04,b+D,Z-.15),P(a+.24,b+D,Z-.15),'#fae5cc',4)
  }
 }
 for(let i=0;i<=n;i++)if(i%2===0||i===n){
  let a=x+w*i/n
  box(a-.048,y+d-.04,0,.096,.105,h,'#90bfdf','#145384','#0c385e')
  box(a-.08,y+d-.05,0,.16,.13,.23,'#ffcf53','#f5a524','#966422')
 }
 if(m>1)for(let i=0;i<=m;i++)box(x+w,y+i*d/m,0,.065,.074,h,'#74a3be','#317bb6','#174875')
}
function backdrop(){
 rect(0,0,1920,1080,'#f5f8fb')
 rect(1430,0,490,1080,ink)
 label('無 GPS 倉儲巡檢',60,72,46)
 label('動態避障與視覺降落',473,69,28,teal)
 label('PX4 SITL   /   ROS 2   /   情境示意',1370,66,21,'#587084',true,'right')
 box(0,0,-.26,22,16,.26,'#dce4e8','#a5b3be','#8397a4')
 for(let i=1;i<22;i++)line(P(i,0),P(i,16),'#becdd677',1)
 for(let i=1;i<16;i++)line(P(0,i),P(22,i),'#becdd677',1)
 box(0,0,0,22,.14,3.15,'#76899b','#c0cdd4','#728496')
 for(let i=0;i<=22;i+=2)box(i,.13,0,.08,.09,3.14,'#8596a3','#95a4af','#728496')
 for(let i=0;i<3;i++)rack(.45+7.12*i,.38,6.8,1.23,2.8)
 for(let x of [.22,20.44])for(let y of [2.5,7.25,12])rack(x,y,1.32,y===12?3.5:4.12,2.72)
 for(let x of [14.42,17.18])line(P(x,2.1),P(x,15.7),'#fff7d7',4,[19,14])
 for(let y of [5.35,13.3]){
  rack(6,y,5.88,1.62,2.42)
  const [X,Y]=P(8.94,y+1.62,.65)
  rect(X-39,Y-17,78,26,ink);label(y<7?'R–01':'R–02',X,Y+3,16,white,true,'center')
 }
 const a=P(3.5,14.4)
 oval(a,60,46,'#e5f8f5',teal,4);oval(a,48,37,null,teal,1.5)
 label('起飛',a[0],a[1]+70,19,ink,true,'center')
 const b=P(18.65,14.4)
 slab(17.53,13.28,0,2.24,2.24,white)
 const bits=['11111111','10100001','10011011','11101101','10001101','11011011','10100001','11111111']
 bits.forEach((row,j)=>[...row].forEach((v,i)=>{if(+v)slab(17.69+i*.24,13.44+j*.24,0,.247,.247,'#122532')}))
 label('AprilTag',b[0],b[1]+71,19,ink,true,'center')
 let x=55
 for(let [c,s,d] of [[teal,'飛行軌跡',[]],['#6a8197','預定航線',[9,8]],[orange,'受阻航段',[9,8]]]){
  line([x,1022],[x+64,1022],c,5,d);label(s,x+80,1030,21);x+=220
 }
 label('預設動作示意  ·  非實際飛行數據',1370,1030,19,'#587084',false,'right')
}
function truck(x,y,t){
 const B=(a,b,z,w,d,h,top,front,side)=>box(x+a,y+b,z,w,d,h,top,front,side)
 const D=['#53616a','#263545','#132532'],O=['#ffb42c','#ee7913','#bf510c']
 oval(P(x,y+.22),64,85,'#182b4430')
 for(let i of [-.72,.6])for(let j of [-.85,.61]){
  B(i,j,0,.22,.59,.63,...D)
  for(let k=0;k<4;k++)B(i,j+((k*.15+y)%.6),.63,.22,.032,.02,...D)
 }
 B(-.63,-1.24,.21,1.28,2.22,.69,...O)
 B(-.65,-1.18,.88,1.31,.53,.41,...O)
 B(-.44,-.48,.91,.88,.66,.12,...D)
 B(-.44,-.48,1,.88,.13,.64,...D)
 for(let i of [-.57,.49])for(let j of [-.8,.65])B(i,j,.9,.09,.1,1.37,...D)
 B(-.65,-.96,2.22,1.3,1.81,.1,...D)
 for(let i=0;i<5;i++)B(-.52+i*.23,-.83,2.32,.12,1.52,.04,'#273342','#102035','#232734')
 B(.38,-.73,2.34,.18,.18,.21,...O)
 if(Math.sin(t*9)>0)oval(P(x+.46,y-.65,2.56),15,13,'#ffb1224f','#ffea88',2)
 for(let i of [-.54,.42])B(i,.98,.11,.12,.17,2.33,...D)
 for(let z of [.25,.72,2.29])B(-.55,1.14,z,1.1,.12,.13,...D)
 for(let i of [-.43,.27])B(i,1.26,.1,.16,1.13,.08,'#637586','#2f3c42','#0e222f')
}
function drone(x,y,z,t){
 const [X,Y]=P(x,y,z)
 oval(P(x,y),43+z*5,29+z*5,'#0c233732')
 oval(P(x,y),29,18,'#0c233726')
 const spin=clamp(z*7)
 if(z>.2)line(P(x,y),[X,Y],'#00877e85',2,[4,5])
 g.save();g.translate(X,Y-11);g.rotate(Math.sin(t*2)*spin*.03)
 for(let i of [-1,1]){
  line([9*i,6],[14*i,16],ink,4);line([6*i,16],[21*i,16],ink,4)
  for(let j of [-1,1]){
   let a=i*30,b=j*21-6
   line([0,1],[a,b],ink,9);line([0,-2],[a,b-2],'#465566',4)
   oval([a,b],7,6,ink);oval([a,b-4],5,4,'#129486')
   oval([a,b-6],22,15,'rgba(34,55,69,'+spin*.22+')','#1b344749')
   let r=t*39*i*j+i*3,v=Math.cos(r)*20,w=Math.sin(r)*13
   line([a-v,b-6-w],[a+v,b-6+w],'#102336af',4)
   oval([a,b-6],4,3,white)
  }
 }
 oval([0,0],22,17,ink);oval([0,-6],21,15,white,'#344855',1.5)
 rect(-9,-11,18,9,'#254155');rect(-5,-9,10,3,aqua)
 oval([0,11],8,6,'#0f2234');oval([0,11],4,4,'#82deee')
 g.restore()
}
const stages=[
 [0,'自主起飛','從起飛區升至巡檢高度'],
 [3,'貨架巡檢','沿中央通道向右飛行'],
 [6,'堆高機駛入','堆高機由後方駛向交叉口'],
 [9,'減速懸停','前方受阻，暫停直飛'],
 [12,'繞過堆高機','沿貨架與車尾之間的通道繞行'],
 [20,'返回巡檢線','無人機通過後，堆高機繼續前進'],
 [24,'對準降落點','依照標記位置向下降落'],
 [27,'巡檢完成','無人機已在降落區停妥']
]
// Quadratic fillets and arc length lookup for continuous turns.
function curve(points){
 const list=[],add=p=>{let q=list.at(-1);list.push([...p,q?q[2]+Math.hypot(p[0]-q[0],p[1]-q[1]):0])}
 add(points[0])
 for(let i=1;i<points.length-1;i++){
  let a=points[i-1],b=points[i],c=points[i+1]
  const near=p=>b.map((v,j)=>v+(p[j]-v)*Math.min(.46,1.12/Math.hypot(p[0]-b[0],p[1]-b[1])))
  const A=near(a),C=near(c)
  for(let j=0;j<=20;j++){let u=j/20;add(b.map((v,k)=>(1-u)**2*A[k]+2*u*(1-u)*v+u*u*C[k]))}
 }
 add(points.at(-1));return list
}
const initial=curve([[3.5,14.4],[3.5,9.6],[10.7,9.6]])
const around=curve([[10.7,9.6],[13.45,9.6],[13.45,5.3],[18.65,5.3],[18.65,9.6],[18.65,14.4]])
const straight=curve([[10.7,9.6],[18.65,9.6],[18.65,14.4]])
function part(points,u){
 const L=points.at(-1)[2]*u,done=points.filter(p=>p[2]<=L),a=done.at(-1),b=points[done.length]
 if(b)done.push(a.map((v,i)=>v+(b[i]-v)*(L-a[2])/(b[2]-a[2])))
 return done
}
function state(t){
 let tr=part(initial,ramp(t,3,9.7))
 if(t>=12)tr.push(...part(around,ramp(t,12,24)))
 let [x,y]=tr.at(-1),z=1.65*(ramp(t,.3,3)-ramp(t,24.5,27))
 return {tr,x,y,z,ty:3.25+6.35*ramp(t,6,10.3)+3.55*ramp(t,20,24)}
}
function panel(t,z,ty){
 const x=1472
 let i=stages.findLastIndex(s=>t>=s[0])
 label('MISSION   /   01',x,68,20,aqua)
 label('00:'+String(Math.floor(t)).padStart(2,'0')+'  /  00:29',1876,68,20,white,true,'right')
 rect(x,98,403,5,'#3c596b');rect(x,98,403*t/29,5,aqua)
 label(stages[i][1],x,180,40,white)
 label(stages[i][2],x,226,21,'#d3e4ec',false)
 for(const [Y,s,v,c] of [[302,'無人機高度',z.toFixed(2)+' m',aqua],[363,'堆高機',t<6?'待命':t<10.3?'駛入通道':t<20?'停在交叉口':t<24?'繼續前進':'停妥','#ffb75c']]){
  label(s,x,Y,21,grey);label(v,1876,Y,26,c,true,'right')
 }
 rect(x,404,403,1,'#476377')
 stages.forEach(([start,s],k)=>{
  let y=458+65*k,c=k<i?aqua:k===i?white:grey
  if(k!==7)line([x+14,y],[x+14,y+65],k<i?aqua:'#466277',2)
  oval([x+14,y],k===i?12:7,k<=i?aqua:ink,k<=i?aqua:grey,2)
  if(k===i)oval([x+14,y],5,5,ink)
  label(s,x+49,y+8,23,c,k===i);label('00:'+String(start).padStart(2,'0'),1876,y+7,19,grey,false,'right')
 })
 rect(x,961,403,1,'#476377')
 label('倉儲模擬   /   動態障礙物',x,1029,22,white)
}
g.lineCap='round';g.lineJoin='round'
backdrop()
const bg=createCanvas(1920,1080);bg.getContext('2d').drawImage(canvas,0,0)
function frame(t){
 g.drawImage(bg,0,0)
 const {x,y,z,ty,tr}=state(t)
 const route=(pts,c,w,d=[])=>path(pts.map(([a,b])=>P(a,b)),null,c,w,d)
 route([...initial,...(t<11?straight:around)],'#536d83',4,[11,11])
 if(t>8.2&&t<20){
  route([[10.7,9.6],[18.65,9.6]],orange,5,[12,11])
  const [U,V]=P(15.8,ty)
  oval([U,V],95,115,'#f2851718','#f98a20',3)
 }
 route(tr,'#fff',10);route(tr,teal,6)
 if(t>=11&&t<19.7)route([[x,y],...around.filter(p=>p[2]>around.at(-1)[2]*ramp(t,12,24))],'#009889',5,[12,10])
 if(t>3&&t<6){
  const a=P(x,y,z),b=P(1.55,y-1.5,.2),c=P(1.55,y+1.5,2)
  path([a,b,c],'#23d5dc33','#259fae',1)
  for(let j=0;j<12;j++)for(let k=0;k<4;k++)oval(P(1.57,y-1.4+j*.22,.4+k*.43),2,2,'#00fcf9')
 }
 truck(15.8,ty,t)
 if(t>8.3&&t<12){
  const a=P(x,y,z)
  path([a,P(14.96,ty-.87,1),P(14.96,ty+1.56,1)],'#ffa4293b','#f68b25',2)
 }
 if(t>23.8&&t<27)oval(P(18.65,14.4),70,56,null,teal,4)
 drone(x,y,z,t)
 panel(t,z,ty)
}
async function run(){
 if(process.argv[2]==='check'){
  let min=Infinity
  for(let i=0;i<29*30;i++){
   let {x,y,ty}=state(i/30)
   for(const [a,b,c,d] of [[6,5.35,11.88,6.97],[6,13.3,11.88,14.92],[15.0,ty-1.24,16.62,ty+2.39],[0,0,1.6,16],[20.44,0,22,16],[0,0,22,1.61]]){
    let gap=Math.hypot(Math.max(a-x,0,x-c),Math.max(b-y,0,y-d))
    min=Math.min(min,gap)
   }
  }
  console.log('Min center to rectangular footprint:',min)
  if(min<1.15)throw Error('clearance')
  for(let t of [0,5,8,10,14,16,19,22,26,28]){
   frame(t);fs.writeFileSync('/tmp/rack'+t+'.png',canvas.toBuffer('image/png'))
  }
 }else for(let i=0;i<870;i++){
  frame(i/30)
  if(!process.stdout.write(Buffer.from(canvas.data())))await new Promise(ok=>process.stdout.once('drain',ok))
 }
}
run()
