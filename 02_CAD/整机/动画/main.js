
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';
{
const $=i=>document.getElementById(i);
const DESC={A:"小车锁住，飞轮电机加减速产生反作用力矩，把摆一下下“踹”高，到顶后用飞轮平衡。",
B:"飞轮不通电，步进电机拉皮带让小车左右加速，像手掌顶扫把：先把摆荡上去，再追着摆的底部保持平衡。",
C:"小车负责起摆，到顶后小车和飞轮一起平衡，抗推能力最强。"};
const TITLE={A:"模式 A：只用飞轮",B:"模式 B：只用小车",C:"模式 C：小车 + 飞轮"};
const COL={A:0x00aaff,B:0xff6e00,C:0xbe00ff};
const cv=$('v');let r;try{r=new THREE.WebGLRenderer({canvas:cv,antialias:true})}catch(e){$('load').textContent='这个浏览器不支持 WebGL 3D，请换 Chrome / Edge / Safari，或者看 MP4 视频。';throw e}
r.setPixelRatio(Math.min(devicePixelRatio,2));r.toneMapping=THREE.ACESFilmicToneMapping;r.toneMappingExposure=1.1;
const sc=new THREE.Scene();sc.background=new THREE.Color(0x0d0f12);
const pm=new THREE.PMREMGenerator(r);sc.environment=pm.fromScene(new RoomEnvironment(),0.04).texture;
const cam=new THREE.PerspectiveCamera(32,1,0.01,20);
const ctl=new OrbitControls(cam,cv);ctl.enableDamping=true;ctl.target.set(-0.02,0.01,-0.03);
const VIEWS=[[0.3,0.2,0.8],[-0.55,0.28,0.4],[0.0,0.03,0.85],[0.3,0.45,-0.55]];let vi=0;
function setView(i){const p=VIEWS[i];cam.position.set(p[0],p[1],p[2]);ctl.update()}
setView(0);
const key=new THREE.DirectionalLight(0xffffff,1.6);key.position.set(0.6,1.2,1);sc.add(key);
const rim=new THREE.DirectionalLight(0x88aaff,0.6);rim.position.set(-1,0.4,-0.8);sc.add(rim);
const MAT={resin:new THREE.MeshStandardMaterial({color:0x141518,roughness:0.55,metalness:0.05}),
brass:new THREE.MeshStandardMaterial({color:0xd9a54a,roughness:0.3,metalness:0.85,emissive:0x2a1a05}),
alu:new THREE.MeshStandardMaterial({color:0x26272b,roughness:0.4,metalness:0.7}),
steel:new THREE.MeshStandardMaterial({color:0x9aa0a8,roughness:0.35,metalness:0.9}),
pcb:new THREE.MeshStandardMaterial({color:0x1d5a3a,roughness:0.6}),
glass:new THREE.MeshStandardMaterial({color:0x6a4520,roughness:0.1,transparent:true,opacity:0.55}),
belt:new THREE.MeshStandardMaterial({color:0x1b1b1d,roughness:0.9}),
wood:new THREE.MeshStandardMaterial({color:0x3b2a1e,roughness:0.8})};
const cart=new THREE.Group(),pend=new THREE.Group(),wheel=new THREE.Group(),wheelIn=new THREE.Group();
const pulM=new THREE.Group(),pulMi=new THREE.Group(),pulI=new THREE.Group(),pulIi=new THREE.Group();
sc.add(cart);cart.add(pend);pend.add(wheel);wheel.add(wheelIn);
wheel.position.set(0,0.120,0);wheelIn.position.set(0,-0.120,0);
const PZ=-0.08637;sc.add(pulM,pulI);pulM.add(pulMi);pulI.add(pulIi);
pulM.position.set(0.236,0,PZ);pulMi.position.set(-0.236,0,-PZ);pulI.position.set(-0.320,0,PZ);pulIi.position.set(0.320,0,-PZ);
// 皮带：近侧两段（夹在小车上，跟着变长变短）+ 远侧一段
const bm=MAT.belt,BY=-0.058,BH=0.006,BT=0.0014,ZN=-0.080,ZF=-0.09273;
const bL=new THREE.Mesh(new THREE.BoxGeometry(1,BH,BT),bm),bR=bL.clone(),bF=new THREE.Mesh(new THREE.BoxGeometry(0.556,BH,BT),bm);
bF.position.set(-0.042,BY,ZF);sc.add(bL,bR,bF);
function belt(x){const a=-0.320,cl=-0.030+x,cr=-0.006+x,b=0.236;
 bL.scale.x=cl-a;bL.position.set((a+cl)/2,BY,ZN);bR.scale.x=b-cr;bR.position.set((cr+b)/2,BY,ZN)}
// 状态灯：小车上方一排 5 个，颜色跟模式
const leds=[];for(let i=0;i<5;i++){const m=new THREE.Mesh(new THREE.SphereGeometry(0.0022,12,8),new THREE.MeshBasicMaterial({color:0x00aaff}));leds.push(m);cart.add(m)}
let traj=null,mode='A',t=0,play=true,speed=1;
const ld=new GLTFLoader();
Promise.all([fetch('parts.json').then(r=>r.json()),fetch('traj.json').then(r=>r.json()),fetch('model.json').then(async res=>{const rd=res.body.getReader();let got=0,ch=[];for(;;){const {done,value}=await rd.read();if(done)break;ch.push(value);got+=value.length;$('load').textContent='正在加载模型… '+(got/1048576).toFixed(1)+' / 2.0 MB'}return new TextDecoder().decode(await new Blob(ch).arrayBuffer())}).then(txt=>new Promise((ok,no)=>ld.parse(txt,'',ok,no)))]).then(([parts,tj,g])=>{
 traj=tj;const byId={};g.scene.traverse(o=>{if(o.isMesh)byId[o.name]=o;else if(o.children.length===1&&o.children[0].isMesh)byId[o.name]=o.children[0]});
 const box=new THREE.Box3();
 for(const p of parts){const m=byId[p.id];if(!m)continue;m.geometry=m.geometry.toNonIndexed();m.geometry.computeVertexNormals();m.material=MAT[p.mat]||MAT.resin;
  const tgt={rot:pend,wheel:wheelIn,cart:cart,pulley_motor:pulMi,pulley_idler:pulIi}[p.group]||sc;
  m.updateWorldMatrix(true,false);const w=m.matrixWorld.clone();tgt.attach?tgt.attach(m):0;m.matrix.copy(w);
  if(p.name==='电子舱顶盖'){box.setFromObject(m)}}
 // 灯放在电子舱顶盖上沿
 const c=box.getCenter(new THREE.Vector3());for(let i=0;i<5;i++)leds[i].position.set(c.x-0.012+i*0.006,box.max.y+0.0015,box.max.z-0.004);
 $('load').remove();setMode('A');
}).catch(e=>{$('load').textContent='模型加载失败（'+e+'）。可以刷新重试，或者看 MP4 视频。'});
function setMode(m){mode=m;t=0;for(const k of 'ABC')$('m'+k).classList.toggle('on',k===m);$('ttl').textContent=TITLE[m];$('desc').textContent=DESC[m];
 for(const l of leds)l.material.color.setHex(COL[m])}
for(const k of 'ABC')$('m'+k).onclick=()=>setMode(k);
$('pp').onclick=()=>{play=!play;$('pp').textContent=play?'暂停':'播放'};
$('sp').onclick=()=>{speed=speed===1?0.5:speed===0.5?0.25:1;$('sp').textContent=(speed===1?'0.5':speed===0.5?'0.25':'1')+'×'};
$('cam').onclick=()=>{vi=(vi+1)%VIEWS.length;setView(vi)};
$('tl').oninput=e=>{if(!traj)return;const d=traj[mode];t=+e.target.value*(d.th.length-1)*d.dt;play=false;$('pp').textContent='播放'};
window.__seek=(m,tt)=>{if(mode!==m)setMode(m);t=tt;play=false};window.__ready=()=>!!traj&&!document.getElementById('load');
function resize(){const w=innerWidth,h=innerHeight;r.setSize(w,h,false);cam.aspect=w/h;cam.updateProjectionMatrix()}
addEventListener('resize',resize);resize();
let last=performance.now();
function frame(now){const dt=Math.min(0.05,(now-last)/1000);last=now;
 if(traj){const d=traj[mode],n=d.th.length,T=(n-1)*d.dt;
  if(play){t+=dt*speed;if(t>T+1.5)t=0}
  const f=Math.min(n-1,t/d.dt),i=Math.floor(f),j=Math.min(n-1,i+1),a=f-i,L=(k)=>d[k][i]*(1-a)+d[k][j]*a;
  const th=L('th'),x=L('x'),wa=L('wa');
  cart.position.x=x;pend.rotation.z=-th;wheel.rotation.z=-wa;
  pulM.rotation.y=x/0.006366;pulI.rotation.y=x/0.006366;belt(x);
  const deg=((th*180/Math.PI+180)%360+360)%360-180;
  $('rth').textContent=deg.toFixed(0)+'°';$('rx').textContent=(x*1000).toFixed(0)+' mm';$('rt').textContent=Math.min(t,T).toFixed(1)+' s';
  if(play)$('tl').value=Math.min(1,t/T);
  const up=Math.abs(deg)<25;for(let k=0;k<5;k++){const on=up?1:(Math.floor(now/120)%5===k?1:0.25);leds[k].material.color.setHex(COL[mode]).multiplyScalar(on)}}
 ctl.update();r.render(sc,cam);requestAnimationFrame(frame)}
requestAnimationFrame(frame);
}
