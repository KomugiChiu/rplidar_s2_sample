import * as T from './vendor/three.module.min.js'
import { SVGRenderer } from './vendor/SVGRenderer.js'

// ENU, Z up. All dimensions in metres; obstacles block the full height in A*.
export function create(host){
 const canvas=document.createElement('canvas')
 const gl=canvas.getContext('webgl2',{antialias:true,alpha:false})
 const renderer=gl?new T.WebGLRenderer({canvas,context:gl}):new SVGRenderer()
 renderer.setPixelRatio?.(Math.min(devicePixelRatio,2))
 renderer.setClearColor(0x0a1722)
 host.replaceChildren(renderer.domElement)
 const scene=new T.Scene(),camera=new T.OrthographicCamera(-1,1,1,-1,.1,130)
 camera.up.set(0,0,1)
 const sunlight=new T.DirectionalLight(0xfff4df,2.1)
 sunlight.position.set(-6,-10,18)
 scene.add(sunlight,new T.HemisphereLight(0xc3e5ff,0x647990,1.6))
 const fixed=new T.Group(),live=new T.Group(),cube=new T.BoxGeometry(),rotor=new T.CylinderGeometry(.31,.31,.045,16)
 rotor.rotateX(Math.PI/2)
 scene.add(fixed,live)
 const materials=new Map()
 function material(color,opacity=1,line=false){
   const key=[color,opacity,line].join()
   if(!materials.has(key)){
     const Type=line?T.LineBasicMaterial:T.MeshLambertMaterial
     materials.set(key,new Type({color,transparent:opacity<1,opacity,depthWrite:opacity===1,side:T.DoubleSide}))
   }
   return materials.get(key)
 }
 function block(group,x,y,z,w,d,h,color,angle=0,opacity=1,geometry=cube){
   const mesh=new T.Mesh(geometry,material(color,opacity))
   mesh.position.set(x,y,z+h/2);mesh.rotation.z=angle
   if(geometry===cube)mesh.scale.set(w,d,h)
   group.add(mesh)
   return mesh
 }
 function line(group,points,color){
   if(points.length<2)return
   const geometry=new T.BufferGeometry().setFromPoints(points.map(p=>new T.Vector3(...p)))
   group.add(new T.Line(geometry,material(color,1,true)))
 }
 function clean(group){
   group.traverse(o=>{if(o.geometry&&o.geometry!==cube&&o.geometry!==rotor)o.geometry.dispose()})
   group.clear()
 }
 function build(d,l){
   clean(fixed)
   block(fixed,11,5,-.22,22,10,.2,0x223d50)
   if(l.grid){
     for(let x=0;x<=22;x++)line(fixed,[[x,0,0],[x,10,0]],0x46687e)
     for(let y=0;y<=10;y++)line(fixed,[[0,y,0],[22,y,0]],0x46687e)
   }
   if(l.truck)for(const x of [10.25,11.75])line(fixed,[[x,0,.02],[x,10,.02]],0xffb150)
   for(const o of d.scene.obstacles){
     if(o.kind==='zone'?!l.zones:!l.objects)continue
     const [a,b,c,color]={rack:[2,2,2.5,0x407baa],wall:[4,1,3,0x8193aa],box:[1,1,1,0xc58d50],zone:[2,2,4,0xff456a]}[o.kind]
     let w=o.width??a,h=o.depth??b
     if(o.turned)[w,h]=[h,w]
     const g=new T.Group(),z=o.height??c
     fixed.add(g);g.position.set(o.x,o.y,0);g.rotation.z=o.angle*Math.PI/180
     if(l.margin)block(g,0,0,.01,w+1.3,h+1.3,.02,0xffa244,0,.26)
     block(g,0,0,o.z,w,h,z,color,0,o.kind==='zone'?.25:1)
     if(o.kind==='rack'){
       for(const u of [-.44,.44])for(const v of [-.44,.44])block(g,u*w,v*h,o.z,.13*w,.13*h,z+.04,0x19354d)
       for(const i of [1,2,3])block(g,0,0,o.z+z*i/3,w+.04,h+.04,.04,0x8cbbcd)
     }
     if(o.kind==='box')block(g,0,0,o.z+z,w*.14,h,.01,0xffdfa2)
   }
   if(l.zones)for(const zone of d.scene.zones){
     const shape=new T.Shape(zone.map(p=>new T.Vector2(p.x,p.y)))
     const g=new T.ExtrudeGeometry(shape,{depth:4,bevelEnabled:false})
     block(fixed,0,0,0,1,1,0,0xff456a,0,.22,g)
   }
   if(l.points)d.points.forEach(([x,y],i)=>{
     const h=d.scene.waypoints[i-1]?.z??1.5
     line(fixed,[[x,y,0],[x,y,h]],0xe6ecff)
     block(fixed,x,y,h-.12,.24,.24,.24,i===d.points.length-1?0xf28bd1:0xffdc75)
   })
 }
 let az,el,scale,drag,key,last,width,height
 function paint(){
   if(!host.clientWidth||host.hidden)return
   const w=host.clientWidth,h=host.clientHeight
   if(w!==width||h!==height){renderer.setSize(w,h);width=w;height=h}
   const a=Math.max(13.8,9*w/h)*scale
   Object.assign(camera,{left:-a,right:a,top:a*h/w,bottom:-a*h/w})
   camera.position.set(11+45*Math.cos(el)*Math.sin(az),5-45*Math.cos(el)*Math.cos(az),1+45*Math.sin(el))
   camera.lookAt(11,5,1);camera.updateProjectionMatrix()
   renderer.render(scene,camera)
 }
 function home(){az=.36;el=.87;scale=1;paint()}
 function zoom(f){scale=Math.min(3,Math.max(.2,scale*f));paint()}
 home()
 new ResizeObserver(paint).observe(host)
 host.onwheel=e=>{e.preventDefault();zoom(e.deltaY>0?1.15:1/1.15)}
 host.onpointerdown=e=>{drag=[e.clientX,e.clientY,az,el];host.setPointerCapture(e.pointerId)}
 host.onpointermove=e=>{
   if(!drag)return
   az=drag[2]-(e.clientX-drag[0])*.008
   el=Math.max(.08,Math.min(1.56,drag[3]+(e.clientY-drag[1])*.008))
   paint()
 }
 host.onpointercancel=host.onpointerup=()=>{drag=null}
 const fork=new T.Group(),drone=new T.Group(),cells=new T.Group()
 scene.add(fork,drone,cells)
   block(fork,11,0,0,1.4,1.9,1.1,0xee8b29)
   block(fork,11,-.2,1.1,1.2,1.1,.9,0x263d4f)
   for(const x of [10.55,11.45]){
     block(fork,x,.65,.2,.12,.13,1.9,0xffb545)
     block(fork,x,.95,.12,.14,.6,.12,0xdde7ef)
   }
 for(const a of [-1,1]){
   block(drone,0,0,.04,1.45,.09,.09,0xd8ecff,a*Math.PI/4)
   for(const b of [-1,1])block(drone,.48*a,.48*b,.15,1,1,.045,a>0?0x54efd0:0x95aebf,0,.93,rotor)
 }
 block(drone,0,0,.02,.58,.37,.25,0xe1f3fa)
 block(drone,.29,0,.06,.12,.35,.19,0x00caa6)
 const margin=block(scene,11,0,.02,2.8,3.8,.02,0xffa244,0,.25)
 let cellKey,dirty=true,previousCells,previousTrack,previousRoute
 function render(d,l){
   const signature=JSON.stringify([d.revision,l])
   if(signature!==key){build(d,l);key=signature;last=null}
   if(last===d.t&&previousCells===d.cells&&previousTrack===d.track&&previousRoute===d.route)return
   previousCells=d.cells;previousTrack=d.track;previousRoute=d.route
   last=d.t;dirty=true
   fork.visible=l.truck
   margin.visible=l.margin
   cells.visible=l.cells
   if(l.cells){
     const next=JSON.stringify([l.alpha,d.cells])
     if(next!==cellKey){
       clean(cells)
       for(const [i,j] of d.cells)block(cells,i/2,j/2,.04,.46,.46,.02,0xff456a,0,l.alpha)
       cellKey=next
     }
   }
   clean(live)
   if(l.path&&d.altitudes.length){
     const path=[d.pos]
     for(const [i,z] of d.altitudes.entries()){
       const [x,y]=d.route[i+1]
       if(path.at(-1)[2]!==z)path.push([...d.route[i],z])
       path.push([x,y,z])
     }
     if(!d.failure)path.push([...d.route.at(-1),0])
     line(live,path,0xc9ebff)
   }
   if(l.trail)line(live,d.track,0x54efd0)
 }
 function move([x,y,z],truck,yaw){
   const angle=yaw*Math.PI/180
   const p=drone.position
   if(!dirty&&fork.position.y===truck&&p.x===x&&p.y===y&&p.z===z&&drone.rotation.z===angle)return
   dirty=false
   fork.position.y=margin.position.y=truck
   p.set(x,y,z)
   drone.rotation.z=angle
   paint()
 }
 return {render,move,zoom,home}
}
