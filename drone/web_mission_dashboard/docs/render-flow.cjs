const fs=require('fs'),assert=require('assert')
const {createCanvas}=require('@napi-rs/canvas')
const c=createCanvas(4000,4060),g=c.getContext('2d');g.scale(2,2);g.lineJoin='round'
const ink='#102e45',dim='#3e586a',slate='#526b7d',navy='#102c42',white='#ffffff',edge='#cbdce4',aqua='#5ee6cb'
const colors={own:['#007262','#e1f7ef','自研・已有'],test:['#73449b','#f3ebfc','自研・測試'],oss:['#1e5caa','#e7f1ff','開源'],plan:['#a3480f','#fff0df','待開發'],app:['#496174','#ebf0f4','應用']}
function box(x,y,w,h,col,r=0,stroke=null,l=1.4){g.beginPath();g.roundRect(x,y,w,h,r);g.fillStyle=col;g.fill();if(stroke){g.setLineDash([]);g.lineWidth=l;g.strokeStyle=stroke;g.stroke()}}
function t(s,x,y,size,col=ink,w=2000-x,bold=true,mono=false,align='left'){
 g.font=(bold?'bold ':'')+size+'px '+(mono?'"DejaVu Sans Mono"':'"Noto Sans CJK TC"')
 g.fillStyle=col;g.textAlign=align
 assert(g.measureText(s).width<=w+1,s+' '+g.measureText(s).width+' > '+w)
 g.fillText(s,x,y)
}
function arrow(p,future=false,back=false){
 const col=future?'#af642d':'#416673'
 g.beginPath();p.forEach(([x,y],i)=>i?g.lineTo(x,y):g.moveTo(x,y));g.setLineDash(future?[10,6]:[]);g.strokeStyle=col;g.lineWidth=3.4;g.stroke();g.setLineDash([])
 function tip([x,y],[a,b]){g.save();g.translate(x,y);g.rotate(Math.atan2(y-b,x-a));g.fillStyle=col;g.beginPath();g.moveTo(0,0);g.lineTo(-13,-7);g.lineTo(-13,7);g.fill();g.restore()}
 tip(p.at(-1),p.at(-2));if(back)tip(p[0],p[1])
}
const X=[64,548,1032,1516],W=420,H=105,names=[]
function node(i,y,type,name,desc,badge){
 let x=X[i], [col,bg,cat]=colors[type]
 names.push(name)
 if(type==='plan'){
   g.setLineDash([10,7]);g.beginPath();g.roundRect(x,y,W,H,11)
   g.fillStyle=bg;g.fill();g.strokeStyle=col;g.lineWidth=3;g.stroke();g.setLineDash([])
 }else box(x,y,W,H,bg,11,col,1.6)
 box(x+1,y+12,5,H-24,col,2)
 t(badge||cat,x+17,y+25,17,col,W-32)
 t(name,x+17,y+60,typeof badge==='string'&&type==='oss'?24:23,ink,W-30,true,['own','test','plan'].includes(type))
 t(desc,x+17,y+90,20,dim,W-32,false)
}
function across(i,y,f=false,b=false){arrow([[X[i]+W+4,y],[X[i+1]-4,y]],f,b)}
function fork(x,y1,y2,to){const m=(y1+y2)/2,mid=x+31;box(x,m-1.7,31,3.4,'#416673');for(let y of [y1,y2])arrow([[mid,m],[mid,y],[to,y]])}
function join(x,y1,y2,to){const m=(y1+y2)/2,mid=x+31;for(let y of [y1,y2])box(x,y-1.7,32,3.4,'#416673');box(mid-1.7,y1,3.4,y2-y1,'#416673');arrow([[mid,m],[to,m]])}
function group(n,y,h,title,note,offset){
 box(36,y,1928,h,white,17,edge)
 t(n,64,y+42,24,'#007262',50,true,true)
 t(title,121,y+43,28,ink,offset-141)
 t(note,offset,y+42,21,dim,1930-offset,false)
}
box(0,0,2000,2030,'#f1f5f8')
box(0,0,2000,116,navy)
t('無人機 ROS 2 節點與資料流',55,74,47,white)
t('7 個自研節點   ＋   1 個暫定 Adapter     /     測試節點另計',1938,70,28,aqua,1135,true,false,'right')
for(let [x,k,title] of [[60,'own','自研初版'],[280,'test','測試工具'],[494,'oss','開源元件'],[706,'plan','暫定轉接'],[920,'app','應用或設定']]){
 let [col,bg]=colors[k];box(x,145,29,24,bg,5,col,2);t(title,x+42,166,22,ink,198)
}
arrow([[1190,157],[1260,157]]);t('已測流程',1277,166,22)
arrow([[1450,157],[1520,157]],true);t('待串接或依選型決定',1537,166,22)
group('01',193,253,'倉庫場景','靜態場景與堆高機由同一節點發布。Gazebo 已驗證模型同步，無人機仍由 Web 模擬。',370)
node(0,269,'app','Web 場景編輯器','新增、移動、旋轉、刪除障礙物','應用  /  模擬模式')
node(1,269,'own','scene_manager_node','靜態障礙物與堆高機共用一個節點','自研  01   /   合併場景管理')
node(2,269,'oss','Gazebo Harmonic','同步盒狀模型與堆高機位置','開源・已接入')
node(3,269,'test','warehouse_smoke','比對模型、位姿與 ROS 發布者')
for(let i=0;i<3;i++)across(i,322)
arrow([[758,377],[758,413],[1726,413],[1726,377]])
box(979,392,475,39,white);t('ROS 2   /   MarkerArray 與 PoseStamped',1215,420,20,dim,470,true,false,'center')
group('02',462,332,'任務與精準降落','分開的 ROS 2 節點。任務節點決定何時進入降落；降落節點獨立檢查每次對位誤差。'.replace('；','，'),417)
node(0,535,'app','Web 任務操作','開始、暫停、續飛與提前降落','應用  /  合成巡檢')
node(1,535,'own','mission_manager_node','任務階段、合成里程計與降落請求','自研  02   /   任務狀態機')
node(2,535,'own','precision_landing_node','檢查合成對位誤差，回覆下降許可','自研  03   /   獨立降落節點')
node(3,535,'oss','AprilTag','未來提供實際標記相對位姿','開源・候選')
across(0,588);across(1,588,false,true);arrow([[1512,588],[1456,588]],true)
node(0,670,'own','fault_injection_node','隔離測試流，模擬斷訊與錯誤座標系','自研  04   /   獨立測試程序')
node(1,670,'own','safety_monitor_node','監看里程計逾時、錯誤值與統計','自研  05   /   含 Benchmark')
across(0,723)
arrow([[758,644],[758,666]],true)
t('本次測試   /   remap 切換到隔離資料流',1032,700,23,ink)
t('已測斷訊、恢復與異常計數。監控目前只發診斷，尚未接入任務中止或飛控。',1032,743,21,dim,905,false)
group('03',810,321,'監控與錄製','Dashboard 管理訂閱與錄製生命週期。rosbag2 在獨立程序中寫檔。',385)
node(0,877,'test','synthetic_telemetry','合成 PX4 位置與飛行狀態')
node(0,1004,'test','topic_test_fixture','合成路徑、電池與感測器測試資料')
node(1,940,'own','dashboard_bridge_node','唯讀訂閱、頻率監看與錄製管理','自研  06   /   原 mission_display')
node(2,877,'oss','FastAPI','經 WebSocket 傳送遙測快照','開源・已接入')
node(2,1004,'oss','rosbag2','依啟動時的 Profile 訂閱與寫檔','開源・選用')
node(3,877,'app','Web Dashboard','顯示遙測、路徑與 Topic 設定','應用  /  唯讀模式')
join(486,929,1057,544);fork(970,929,1057,1028);across(2,929)
t('錄製管理  →  獨立程序',1516,1042,23,ink)
t('錄製時固定 Topic 清單，避免設定漂移。',1516,1080,20,dim,423,false)
group('04',1147,244,'飛控與遙測','Offboard 沿用定點教學。合成訊息已測，實際 X500 控制權交接與失聯測試仍待完成。',385)
node(0,1220,'app','任務輸出介面','待定義軌跡、期限與授權條件','規劃  /  尚未接線')
node(1,1220,'own','offboard_controller_node','預設唯讀，限 SITL 教學模式發布','自研  07   /   原 sitl_hold')
node(2,1220,'oss','Micro XRCE-DDS Agent','橋接 ROS 2 與 PX4 訊息','開源・待整合')
node(3,1220,'oss','PX4 SITL','飛行控制與遙測回報','開源・待整合')
for(let i=0;i<3;i++)across(i,1273,true,i>0)
t('安全邊界    /    Web 模擬、降落測試與故障注入均不發送飛控指令。SAF-001 至 SAF-006 尚待 SITL 驗證。',67,1366,21,dim)
group('05',1407,538,'選型與介面轉接','先比對型別、單位、座標、時間與 QoS。只有名稱不同時，直接使用 ROS 2 remap 或 Topic Manager。',426)
node(0,1483,'oss','OpenVINS','視覺慣性定位','開源・候選')
node(0,1615,'oss','OctoMap','三維占用地圖','開源・候選')
node(0,1747,'oss','EGO-Planner','局部軌跡規劃','開源・候選')
node(1,1615,'app','介面相容性檢查','依每個 Solution 確認輸出契約','選型  /  判斷條件')
node(2,1508,'app','直接使用或 remap','名稱不同時改映射，無須新節點','優先  /  資料語意一致')
node(2,1722,'plan','interface_adapter_node','必要時才轉換定位、地圖或軌跡','暫定  /  尚未建立')
node(3,1615,'app','資料使用端','任務管理、導航或 Dashboard','依功能接入')
for(let y of [1536,1668,1800])arrow([[488,y],[516,y],[516,1668],[544,1668]],true)
arrow([[972,1645],[1000,1645],[1000,1561],[1028,1561]],true)
arrow([[972,1691],[1000,1691],[1000,1775],[1028,1775]],true)
arrow([[1456,1561],[1484,1561],[1484,1644],[1512,1644]],true)
arrow([[1456,1775],[1484,1775],[1484,1692],[1512,1692]],true)
t('虛線框表示暫定節點。若各方案的原生介面皆相容，維持 7 個自研節點即可。',64,1911,23,'#98420a')
t('各區表示不同執行模式或測試流程。編號 01–07 為自研節點，並非所有節點同時啟動。',56,1996,21,dim,1725,false)
t('2026-12-26',1940,1996,20,slate,260,true,true,'right')
assert.equal(names.length,new Set(names).size)
fs.writeFileSync('node-flow-v2.zh-TW.png',c.toBuffer('image/png'))
