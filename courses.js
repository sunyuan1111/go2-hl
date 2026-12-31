import * as T from './three.js'
import {runWasm} from './sim-client.js'
const $=id=>document.getElementById(id)
const kinds={stairs:'上台阶',drop:'下台阶',up:'上坡',down:'下坡',mixed:'坡接台阶',mixPush:'组合侧推',ridge:'坡顶',flat:'平地',flatPush:'平地侧推'}
const versions={0:'原版',1:'俯仰修正',4:'保留旧抬脚',5:'地形版'}
function title(c){
 let suffix=''
 if(['up','down'].includes(c.kind)) suffix=c.value.toFixed(1)+'°'
 else if(c.value) suffix=c.value.toFixed(1)+' cm'
 return kinds[c.kind]+' '+suffix
}
export async function courses(meta,frames,labels,select){
 const doc=await (await fetch('./data/courses.json')).json()
 $('hash').textContent='MUJOCO WASM  /  '+doc.commit.slice(0,8)
 $('mode').textContent='平地抗扰 →';$('mode').href='./'
 $('tabs').innerHTML='<select aria-label="地形" id="terrain"></select><select aria-label="编号" id="index"></select><button id="failure">找失败</button><div id="variants"></div>'
 const terrain=$('terrain'),index=$('index')
 let version=5,ticket=0
 for(const [k,t] of Object.entries(kinds))terrain.add(new Option(t,k))
 const param=new URLSearchParams(location.search)
 const initial=Number(param.get('i')??-1)
 if(doc.cases[initial])terrain.value=doc.cases[initial].kind
 if(Object.hasOwn(versions,param.get('v')))version=Number(param.get('v'))
 for(const [v,t] of Object.entries(versions)){
  const b=document.createElement('button');b.textContent=t;b.dataset.v=v
  b.onclick=()=>{version=+v;display()}
  $('variants').append(b)
 }
 const total=v=>Object.values(doc.stats).reduce((n,m)=>n+m[v].passed,0)
 $('original').hidden=true
 $('terrainInfo').hidden=false
 $('result').textContent=total(0)+' → '+total(5)+' / '+doc.cases.length
 for(const k in kinds){
  const r=doc.stats[k],btn=document.createElement('button')
  btn.dataset.k=k
  btn.innerHTML='<span>'+kinds[k]+'</span><span>'+r[0].passed+'</span><strong>'+r[5].passed+'</strong>'
  btn.onclick=()=>{terrain.value=k;populate()}
  $('comparison').append(btn)
 }
 function populate(first){
  index.replaceChildren()
  doc.cases.forEach((c,i)=>{
   if(c.kind===terrain.value)index.add(new Option('#'+String(i+1).padStart(3,'0'),i))
  })
  if(first&&doc.cases[initial])index.value=initial
  display()
 }
 async function display(){
  const id=Number(index.value),c=doc.cases[id],v=version
  const serial=++ticket
  $('failure').disabled=!doc.cases.some(a=>a.kind===c.kind&&!a.passed[v])
  for(const b of $('variants').children)b.classList.toggle('active',+b.dataset.v===v)
  for(const b of $('comparison').children)b.classList.toggle('current',b.dataset.k===c.kind)
  $('loading').textContent='正在仿真…';$('loading').hidden=false
  try{
   const {meta:clip,buffer}=await runWasm('course',{caseData:c,version:v},st=>{
    if(serial===ticket)$('loading').textContent=st==='loading_wasm'?'首次载入物理引擎…':'正在仿真…'
   })
   const data=new Float32Array(buffer)
   if(serial!==ticket)return
   labels.course=title(c)+' · '+versions[v]
   meta.clips.course=clip;frames.course=data
   const [x,y,tilt,yaw,z,w,stop,err,end,speed,tail]=clip.metrics
   const reasons=[[x<2,'前进不足 2 m'],[tail<clip.spans.at(-1)[0],'后脚未通过'],[y>.45,'横偏过大'],[tilt>35,'倾角超限'],[yaw>30,'偏航超限'],[z<.17||end<.21,'机身过低'],[stop>.18||Math.abs(speed)>=.1,'未停稳']]
   $('caseInfo').textContent=(clip.ok?'通过':reasons.filter(r=>r[0]).map(r=>r[1]).join('、'))+' · 前进 '+x.toFixed(2)+' m · 峰值 '+tilt.toFixed(1)+'°'
   $('caseInfo').style.color=clip.ok?'var(--lime)':'#ffb177'
   history.replaceState(null,'','./?terrain&i='+id+'&v='+v)
   await select('course')
  }catch(e){
   if(serial===ticket)$('loading').textContent='仿真请求未完成，请重新选择'
  }
 }
 $('failure').onclick=()=>{
  const i=Number(index.value)
  const ids=doc.cases.map((c,n)=>n).filter(n=>doc.cases[n].kind===terrain.value&&!doc.cases[n].passed[version])
  index.value=ids.find(n=>n>i)??ids[0];display()
 }
 terrain.onchange=()=>populate(false)
 index.onchange=display
 populate(true)
}
export function drawSurface(group,spans){
 for(const obj of [...group.children]){
  obj.geometry.dispose();obj.material.dispose();group.remove(obj)
 }
 const box=(l,w,h,color,x,y,z,a)=>{
  const obj=new T.Mesh(new T.BoxGeometry(l,w,h),new T.MeshStandardMaterial({color,roughness:1}))
  obj.position.set(x,y,z);obj.rotation.y=-a;obj.receiveShadow=true;group.add(obj)
 }
 spans.forEach(([a,b,h,k],i)=>{
  let angle=Math.atan2(k-h,b-a),len=Math.hypot(b-a,k-h)
  let x=(a+b)/2,z=(h+k)/2,S=Math.sin(angle),C=Math.cos(angle)
  box(len,8,.7,i%2?0x344655:0x263747,x+.35*S,0,z-.35*C,angle)
  for(let y=-4;y<=4;y+=.25)box(len,.0018,.001,0x43596d,x,y,z+.001,angle)
  for(let r=Math.ceil(a*4)/4;r<b;r+=.25)
   box(.002,8,.001,0x43596d,r,0,h+(r-a)*Math.tan(angle)+.001,angle)
  if(i && (i<spans.length-1 || spans[i-1][2]!==h))box(.012,8,.002,0xaccb72,a+.006*C,0,h+.006*S+.002,angle)
  for(const y of [-.6,.6])box(len,.008,.002,0x7e9baa,x,y,z+.002,angle)
 })
}
