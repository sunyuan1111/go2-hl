import * as T from './three.js'
import {runWasm} from './sim-client.js'
const $=id=>document.getElementById(id)
const labels={clear:'空旷直行',box:'单个箱子',pole:'细杆',low:'矮箱',wall:'封路墙',gap:'宽门',clutter:'并排障碍',loss:'雷达断流',manual:'定时停止',cable:'线槽 22 mm',slalom:'两排交错',wire:'电线 8 mm'}
const states=['准备','直行','向左绕行','向右绕行','前方受阻 · 停止','断流停车','指令停止','到时停止']
export async function avoid({scene,stage,camera,renderer,orbit,groups,meta}){
 const avoidDoc=await (await fetch('./data/avoid-cases.json')).json()
 const stats=avoidDoc.summary,allCases=avoidDoc.cases
 const kinds=Object.keys(stats)
 $('mode').href='./';$('mode').textContent='平地实验'
 $('arenaLink').href='./?terrain';$('arenaLink').textContent='地形实验'
 $('original').hidden=true;$('avoidInfo').hidden=false
 $('hash').textContent='MUJOCO  /  960e9b9'
 $('tabs').innerHTML='<select id="kind" aria-label="障碍"></select><select id="seed" aria-label="样本"></select><select id="steering" aria-label="策略"><option value="1">自主绕行</option><option value="0">只停不绕</option></select><button id="go">▶ 开始</button><button id="halt" disabled>■ 停止</button>'
 document.querySelector('.player').innerHTML='<div id="fieldControls"><i>● 雷达回波投影</i><span>仅仿真，空格停止</span><span id="clock"></span><select aria-label="速度" id="speed"><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option></select></div>'
 document.querySelector('footer span').textContent='每次开始从起点运行一次，停止后不会自动重启'
 const kind=$('kind'),seed=$('seed'),steer=$('steering')
 const params=new URLSearchParams(location.search)
 for(const k of kinds)kind.add(new Option(labels[k],k))
 for(let i=0;i<40;i++)seed.add(new Option('#'+(i+1),i))
 kind.value=kinds.includes(params.get('case'))?params.get('case'):'box'
 seed.value=String(Math.max(0,Math.min(39,Math.floor(+params.get('n')||0))))
 const group=new T.Group();scene.add(group)
 const buf=new T.BufferGeometry(),pts=new Float32Array(107*3)
 buf.setAttribute('position',new T.BufferAttribute(pts,3))
 const dots=new T.Points(buf,new T.PointsMaterial({color:0x4bf3ff,size:.045,depthTest:false}))
 dots.frustumCulled=false;dots.renderOrder=10;scene.add(dots)
 const trail=new T.BufferGeometry(),path=new Float32Array(550*3)
 trail.setAttribute('position',new T.BufferAttribute(path,3))
 const line=new T.Line(trail,new T.LineBasicMaterial({color:0xbaf659}))
 line.frustumCulled=false;scene.add(line)
 const stride=4+7*groups.length
 let data,scans,clip,t=0,run=false,busy=false,last=-1
 function updateControls(){
  for(const el of [kind,seed,steer,...$('avoidStats').children])el.disabled=busy||run
  $('go').disabled=busy||run
  $('halt').disabled=busy||!run||data?.[Math.max(0,last)*stride+2]>=4
 }
 function table(){
  $('avoidStats').replaceChildren()
  for(const k of kinds){
   const b=document.createElement('button'),[ok,hit]=stats[k][Number(steer.value)]
   b.innerHTML='<span>'+labels[k]+'</span><strong>'+ok+'/40</strong><span class="'+(hit?'hit':'')+'">'+hit+'</span>'
   b.classList.toggle('current',k===kind.value)
   b.onclick=()=>{kind.value=k;load('init')}
   $('avoidStats').append(b)
  }
 }
 function home(){
  const focus=groups[1].position
  orbit.target.set(focus.x+.55,focus.y*.7,.12)
  camera.position.set(-1.32,-3.45,2.48).multiplyScalar(Math.max(1,1.3/camera.aspect)).add(orbit.target)
  orbit.update()
 }
 $('home').onclick=home
 function resize(){camera.aspect=stage.clientWidth/stage.clientHeight;camera.updateProjectionMatrix();renderer.setSize(stage.clientWidth,stage.clientHeight)}
 new ResizeObserver(resize).observe(stage);resize()
 function draw(i,standby=false){
  const a=i*stride
  groups.forEach((g,b)=>{
   g.position.fromArray(data,a+4+3*b)
   const j=a+4+3*groups.length+4*b
   g.quaternion.set(data[j+1],data[j+2],data[j+3],data[j])
  })
  const base=groups[1].position
  const ctr=new T.Vector3(base.x+.55,base.y*.7,.12)
  camera.position.add(ctr).sub(orbit.target);orbit.target.copy(ctr)
  let count=0
  const offset=214*Math.floor(i/5)
  for(let k=offset;k<offset+214&&Number.isFinite(scans[k]);k+=2){
   pts[count*3]=scans[k];pts[count*3+1]=scans[k+1];pts[count*3+2]=.03;count++
  }
  buf.setDrawRange(0,count);buf.attributes.position.needsUpdate=true
  trail.setDrawRange(0,i+1)
  const state=data[a+2],near=data[a+3]
  $('name').textContent=labels[kind.value]+' · '+(standby?'待机':states[state])
  $('env').textContent=standby?'点击开始后只运行一次':state===5?'无新数据':('前方通道 · '+(near>=5.99?'未检出障碍':near.toFixed(2)+' m（距机身中心）'))
  $('clock').textContent=(i*.02).toFixed(2)+' / 11.00 s'
  $('x').textContent=base.x.toFixed(2)+' m'
  $('y').textContent=(base.y*100).toFixed(1)+' cm'
  $('tilt').textContent=data[a+1].toFixed(1)+'°'
  if(state>=4&&!standby){
   $('halt').disabled=true
   const a=clip.metrics
   $('outcome').textContent=states[state]+'，制动后最大位移 '+(a[7]*100).toFixed(1)+' cm。'+(a[4]?'发生接触。':clip.ok?'本次通过。':'未达到通过条件。')
  }
  last=i
 }
 async function load(action){
  if(busy)return
  const stop=action==='stop'?Math.max(0,last):action==='init'?0:-1
  busy=true;run=false
  table();updateControls()
  $('loading').hidden=false;$('loading').textContent=action==='stop'?'正在计算制动…':'载入仿真…'
  const id=kinds.indexOf(kind.value)*40+Number(seed.value)
  try{
   const {meta:m,buffer:raw}=await runWasm('avoid',{caseData:allCases[id],steer:Number(steer.value),stop},st=>{
    $('loading').textContent=st==='loading_wasm'?'首次载入物理引擎…':(action==='stop'?'正在计算制动…':'载入仿真…')
   })
   clip=m
   data=new Float32Array(raw,0,550*stride);scans=new Float32Array(raw,550*stride*4)
   for(const obj of [...group.children]){obj.geometry.dispose();obj.material.dispose();group.remove(obj)}
   for(const [x,y,w,d,h] of clip.boxes){
    const mesh=new T.Mesh(new T.BoxGeometry(w,d,h),new T.MeshStandardMaterial({color:0xd08043,roughness:.76}))
    mesh.position.set(x,y,h/2);mesh.castShadow=true;mesh.receiveShadow=true;group.add(mesh)
   }
   for(let j=0;j<550;j++){path[3*j]=data[j*stride+7];path[3*j+1]=data[j*stride+8];path[3*j+2]=.008}
   trail.attributes.position.needsUpdate=true
   run=action!=='init';t=stop>=0?stop*.02:0
   $('outcome').textContent=run?'运行中，可点击停止或按空格。':'等待启动。当前页面没有真机接口。'
   draw(Math.max(0,stop),!run)
   if(action!=='stop')home()
   history.replaceState(null,'','./?avoid&case='+kind.value+'&n='+seed.value)
   $('loading').hidden=true
  }catch(e){$('loading').textContent='仿真请求失败，请重试';console.error(e)}
  finally{busy=false;updateControls()}
 }
 kind.onchange=seed.onchange=steer.onchange=()=>load('init')
 $('go').onclick=()=>load('start')
 $('halt').onclick=()=>load('stop')
 document.onkeydown=e=>{if(e.code==='Space'){e.preventDefault();if(!$('halt').disabled)$('halt').click()}}
 await load('init')
 let stamp=performance.now()
 renderer.setAnimationLoop(now=>{
  if(run){
   t+=Math.min(.1,(now-stamp)/1000)*Number($('speed').value)
   const i=Math.min(549,Math.floor(t*50))
   if(i!==last)draw(i)
   if(i===549||t>=clip.metrics[6]+1){run=false;updateControls()}
  }
  stamp=now;orbit.update();renderer.render(scene,camera)
 })
}
