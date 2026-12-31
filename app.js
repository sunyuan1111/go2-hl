import {courses,drawSurface} from './courses.js'
import {runWasm} from './sim-client.js'
const complex=new URLSearchParams(location.search).has('terrain')
import * as T from './three.js'
import {OrbitControls} from './OrbitControls.js'
const $=id=>document.getElementById(id),stage=$('stage')
async function load(path,json=false){
 const res=await fetch('data/'+path)
 if(!res.ok)throw Error(path)
 return json?res.json():res.arrayBuffer()
}
const labels={custom:'自选扰动',walk:'平地行走',push:'侧推恢复',fall:'旧版摔倒',random:'随机扰动',first:'初始步态',miss:'极限摔倒'}
const pct=o=>(100*o.success/o.n).toFixed(1).replace('.0','')+'%'
async function main(){
 const [meta,raw]=await Promise.all([load('index.json',true),load('model.bin')])
 for(const [key,label] of [['random','常规扰动'],['strong','强侧推']]){
  const d=meta.tests[key].reflex
  $('summary').innerHTML+='<div class="stat">'+label+'<small>'+d.success+' / '+d.n+'</small><strong>'+pct(d)+'</strong></div><div class="bar"><i style="width:'+pct(d)+'"></i></div>'
 }
 for(const [key,label] of [['flat','平地搜索版'],['robust','常规扰动搜索版'],['ablated','最终版关闭侧倾反应'],['reflex','最终版']]){
  $('table').innerHTML+='<div class="row">'+label+'<em>'+pct(meta.tests.strong[key])+'</em></div>'
 }
 $('summary').innerHTML+='<div class="stat">超范围侧推<small>'+meta.limits.success+' / '+meta.limits.n+'</small><strong>'+pct(meta.limits)+'</strong></div><div class="bar"><i style="background:#ffae69;width:'+pct(meta.limits)+'"></i></div>'
 $('hash').textContent='MUJOCO WASM  /  '+meta.git.slice(0,8)
 $('details').textContent='每轮 7.5 秒，从站姿起步。常规组随机方向推力 20–100 N，强侧推组侧向 110–185 N 并叠加纵向 ±30 N。超范围侧推组提升至 185–260 N。三组均改变初始姿态、地面摩擦和指令延迟（0–12 ms）。机身高度始终 ≥ 17 cm，结束 ≥ 21 cm，末秒纵向净位移 ≤ 18 cm，末速度绝对值 < 0.1 m/s。画面为每秒 50 帧的物理仿真记录。'
 const scene=new T.Scene(),camera=new T.PerspectiveCamera(38,1,.015,60)
 camera.up.set(0,0,1)
 const renderer=new T.WebGLRenderer({antialias:true})
 renderer.setPixelRatio(Math.min(devicePixelRatio,1.65))
 renderer.shadowMap.enabled=true
 renderer.shadowMap.type=T.PCFSoftShadowMap
 stage.append(renderer.domElement)
 const orbit=new OrbitControls(camera,renderer.domElement)
 orbit.enablePan=false;orbit.minDistance=.72;orbit.maxDistance=7;orbit.maxPolarAngle=1.55
 scene.background=new T.Color(0x243343)
 scene.fog=new T.FogExp2(0x243343,.16)
 const hemi=new T.HemisphereLight(0xf1f6ff,0x9daecc,1.75)
 hemi.position.set(0,0,5);scene.add(hemi)
 const sun=new T.DirectionalLight(0xfff6e3,2.45)
 sun.position.set(3,-3,6);sun.castShadow=true;sun.shadow.mapSize.set(2048,2048)
 Object.assign(sun.shadow.camera,{left:-3,right:3,top:3,bottom:-3,near:.25,far:15})
 sun.shadow.normalBias=.0018;sun.shadow.bias=-.00012;sun.target.position.set(1.5,0,0);scene.add(sun,sun.target)
 const rim=new T.DirectionalLight(0xb4dbff,2.1);rim.position.set(-2,2,1);scene.add(rim)
 const surface=new T.Group();scene.add(surface)
 if(!complex){
 const ground=new T.Mesh(new T.PlaneGeometry(42,42),new T.MeshStandardMaterial({color:0x253340,roughness:.97}))
 ground.receiveShadow=true;scene.add(ground)
 const grid=new T.GridHelper(40,160,0x516474,0x516474)
 grid.rotation.x=Math.PI/2;grid.position.z=.001;grid.material.transparent=true;grid.material.opacity=.5;scene.add(grid)
 function strip(x,y,sx,sy,c){
  const mesh=new T.Mesh(new T.PlaneGeometry(sx,sy),new T.MeshBasicMaterial({color:c}))
  mesh.position.set(x,y,.002);scene.add(mesh)
 }
 for(let i=-8;i<=16;i++){
  for(const s of [-1,1])strip(i*.25,.57*s,.006,i%4?.046:.12,i%4?0x9aafbd:0xcaf776)
  if(i%4===0){
   const cv=document.createElement('canvas');cv.width=256;cv.height=96
   let ctx=cv.getContext('2d');ctx.fillStyle='#bfd0de';ctx.font='600 66px monospace';ctx.fillText(i/4+' m',28,68)
   let tag=new T.Mesh(new T.PlaneGeometry(.27,.102),new T.MeshBasicMaterial({map:new T.CanvasTexture(cv),transparent:true}))
   tag.position.set(i*.25,-.72,.003);scene.add(tag)
  }
 }
 }
 const groups=Array.from({length:meta.nbody},()=>{const g=new T.Group();scene.add(g);return g})
 let offset=0
 const meshes=meta.meshes.map(([nv,nf])=>{
  const g=new T.BufferGeometry()
  g.setAttribute('position',new T.BufferAttribute(new Float32Array(raw,offset,3*nv),3));offset+=12*nv
  g.setIndex(new T.BufferAttribute(new Uint32Array(raw,offset,3*nf),1));offset+=12*nf
  g.computeVertexNormals();return g
 })
 const materials=[0xabb9c4,0x1d2329,0xffffff,0xbfc7cf].map(color=>new T.MeshStandardMaterial({color,metalness:.24,roughness:.53}))
 for(const [b,m,mat,pos,q,size] of meta.geoms){
  const mesh=new T.Mesh(m<0?new T.BoxGeometry(...size.map(x=>2*x)):meshes[m],materials[mat])
  mesh.position.fromArray(pos);mesh.quaternion.set(q[1],q[2],q[3],q[0])
  mesh.castShadow=true;mesh.receiveShadow=true;groups[b].add(mesh)
 }
 if(new URLSearchParams(location.search).has('avoid')&&!complex){
  const {avoid}=await import('./avoid.js')
  await avoid({scene,stage,camera,renderer,orbit,groups,meta})
  return
 }
 const arrow=new T.ArrowHelper(new T.Vector3(0,1,0),new T.Vector3(),.53,0xff873e,.12,.07)
 scene.add(arrow)
 const resize=()=>{
  const w=stage.clientWidth,h=stage.clientHeight
  camera.aspect=w/h;camera.updateProjectionMatrix();renderer.setSize(w,h)
 }
 new ResizeObserver(resize).observe(stage);resize()
 let data=null,clip,time=0,playing=true,request=0,peak=0
 const stride=4+7*meta.nbody,lines={},center=new T.Vector3()
 function home(){
  const scale=Math.max(1,1.33/camera.aspect)*(complex?1.23:1)
  orbit.target.copy(center)
  const uphill=clip?.spans?.at(-1)[3]>0
  camera.position.set(uphill?-.77:.72,-1.42,complex ? .49:.59).multiplyScalar(scale).add(center);orbit.update()
 }
 function chart(i){
  let c=$('chart'),w=c.width=c.clientWidth*2,h=c.height=96,ctx=c.getContext('2d')
  let tx=n=>n*w/374
  ctx.fillStyle='#26323e';ctx.fillRect(0,h-2,w,2)
  let e=clip.env
  if(e[1]||e[2]){
   ctx.fillStyle='#ff965b66';ctx.fillRect(tx(e[3]*50),0,tx(5),h)
  }
  ctx.beginPath()
  for(let j=0;j<375;j++)ctx.lineTo(tx(j),h-4-data[j*stride+1]/peak*84)
  ctx.strokeStyle='#baf659';ctx.lineWidth=3;ctx.stroke()
  ctx.lineTo(w,h);ctx.lineTo(0,h);ctx.fillStyle='#baf6591a';ctx.fill()
  ctx.fillStyle='#f3fbff';ctx.fillRect(tx(i)-2,0,4,h)
 }
 function play(v){playing=v;$('play').textContent=v?'Ⅱ':'▶'}
 async function select(id){
  const n=++request
  const frames=lines[id]??=new Float32Array(await load(id+'.bin'))
  if(n!==request)return
  data=frames;clip=meta.clips[id];time=0;play(true)
  for(const b of $('tabs').children)b.classList.toggle('active',b.dataset.id===id)
  if(clip.spans)drawSurface(surface,clip.spans)
  let [mu,fx,fy,t,delay]=clip.env,force=Math.hypot(fx,fy)
  $('name').textContent=labels[id]+'　/　'+(clip.ok?'通过':'未通过')
  $('env').textContent='摩擦系数 '+mu.toFixed(2)+'　指令延迟 '+2*delay+' ms　'+(force?force.toFixed(0)+' N':'无外力')
  $('event').textContent=force?t.toFixed(2)+' s 施加外力':''
  peak=Math.max(...Array.from({length:375},(_,i)=>data[i*stride+1]))
  $('top').textContent='峰值 '+peak.toFixed(1)+'°'
  center.set(0,0,.21);home();$('loading').hidden=true
 }
 $('custom').onclick=()=>{$('trial').hidden=!$('trial').hidden}
 $('trial').onsubmit=async e=>{
  e.preventDefault()
  const btn=$('run'),form=new FormData(e.target)
  btn.disabled=true;btn.textContent='计算中…';$('err').textContent=''
  try{
   const policy=String(form.get('policy'))
   const force=Math.max(0,Math.min(300,Number(form.get('force'))))
   const direction=Number(form.get('angle'))*Math.PI/180
   const time=Math.max(1,Math.min(6.3,Number(form.get('time'))))
   const mu=Math.max(.1,Math.min(1.5,Number(form.get('mu'))))
   const delay=Math.round(Math.max(0,Math.min(40,Number(form.get('delay'))))/2)
   const {meta:m,buffer}=await runWasm('trial',{
    policy,mu,fx:force*Math.cos(direction),fy:force*Math.sin(direction),time,delay
   },st=>{btn.textContent=st==='loading_wasm'?'首次载入物理引擎…':'计算中…'})
   meta.clips.custom=m
   lines.custom=new Float32Array(buffer)
   labels.custom='自选扰动 · '+e.target.elements.policy.selectedOptions[0].textContent
   await select('custom')
  }catch(e){$('err').textContent='仿真运行失败，请重试';console.error(e)}
  finally{btn.disabled=false;btn.textContent='运行仿真'}
 }
 $('custom').dataset.id='custom'
 for(let id in labels)if(meta.clips[id]){
  const b=document.createElement('button');b.textContent=labels[id];b.dataset.id=id;b.onclick=()=>select(id);$('custom').before(b)
 }
 $('home').onclick=home;$('play').onclick=()=>play(!playing)
 $('reset').onclick=()=>{time=0;play(true)}
 $('seek').oninput=e=>{time=+e.target.value*.02;play(false)}
 document.onkeydown=e=>{if(e.code==='Space'&&!['INPUT','SELECT'].includes(e.target.tagName)){e.preventDefault();play(!playing)}}
 if(complex) await courses(meta,lines,labels,select)
 else await select('walk')
 let stamp=performance.now(),prev=-1,old=null
 renderer.setAnimationLoop(now=>{
  if(!data)return
  if(playing)time=(time+Math.min(Math.max(0,now-stamp),120)*.001*Number($('speed').value))%7.5
  stamp=now
  let i=Math.min(374,Math.floor(time*50)),a=stride*i
  if(i!==prev||old!==data){
   prev=i;old=data
   groups.forEach((g,b)=>{
    g.position.fromArray(data,a+4+b*3)
    const j=a+4+3*groups.length+b*4
    g.quaternion.set(data[j+1],data[j+2],data[j+3],data[j])
   })
   const base=groups[1].position
   center.set(base.x,base.y,complex?base.z-.045:.21)
   if($('follow').checked){camera.position.add(center).sub(orbit.target);orbit.target.copy(center)}
   let [mu,fx,fy,t]=clip.env
   arrow.visible=!!(fx||fy)&&time>=t&&time<t+.33
   if(arrow.visible){
    const dir=new T.Vector3(fx,fy,0).normalize()
    arrow.setDirection(dir);arrow.position.copy(base).addScaledVector(dir,-.64)
    arrow.position.z+=.095
   }
   $('impact').textContent=data[a+2]||data[a+3]?'外力作用中':''
   $('x').textContent=(base.x-data[50*stride+7]).toFixed(2)+' m'
   $('y').textContent=((base.y-data[50*stride+8])*100).toFixed(1)+' cm'
   $('tilt').textContent=data[a+1].toFixed(1)+'°'
   $('seek').value=i;$('clock').textContent=time.toFixed(2)+' / 7.50 s'
   chart(i)
  }
  orbit.update();renderer.render(scene,camera)
 })
}
main().catch(e=>{$('loading').textContent='无法显示 3D 回放，请检查 WebGL 2 和网络连接。';console.error(e)})
