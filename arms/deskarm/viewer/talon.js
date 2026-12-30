import {BufferAttribute,BufferGeometry,Group,Mesh,MeshBasicMaterial,OrthographicCamera,Scene,Vector3,BoxGeometry} from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {softwareRenderer} from './software.js';
import {hinge} from './pose.js';

const el=id=>document.getElementById(id);
const data=JSON.parse(el("data").textContent);
el('data').remove();
const decode=bytes=>Uint8Array.from(atob(bytes),c=>c.charCodeAt(0)).buffer;
const scene=new Scene(), camera=new OrthographicCamera(-1,1,1,-1,1,4200);
camera.up.set(0,0,1);
const renderer=softwareRenderer({visible:false});
const stage=el('stage');
stage.append(renderer.domElement);
const controls=new OrbitControls(camera,renderer.domElement);
controls.minZoom=.5;
controls.maxZoom=5;
controls.enablePan=false;
controls.enableZoom=true;
controls.minPolarAngle=.02;
controls.maxPolarAngle=Math.PI-.02;
const groups={}, geometries={}, mats={};
function geometry(file){
  if(geometries[file])return geometries[file];
  const [v,f]=data.shapes[file], mesh=new BufferGeometry();
  mesh.setAttribute('position',new BufferAttribute(Float32Array.from(new Int16Array(decode(v)),x=>x/100),3));
  mesh.setIndex(new BufferAttribute(new Uint16Array(decode(f)),1));
  mesh.computeVertexNormals();
  return geometries[file]=mesh;
}
const parts=data.parts.map(p=>{
  if(!groups[p.body]){
    groups[p.body]=new Group();
    groups[p.body].matrixAutoUpdate=false;
    scene.add(groups[p.body]);
  }
  const c=p.color==='272a2e'?'34383c':p.color;
  const mesh=new Mesh(geometry(p.file),mats[c]??=new MeshBasicMaterial({color:parseInt(c,16)}));
  mesh.matrixAutoUpdate=false;
  mesh.matrix.set(...p.pose.flat());
  groups[p.body].add(mesh);
  return {...p,mesh};
});
const desktop=new Mesh(new BoxGeometry(720,450,20),new MeshBasicMaterial({color:0xe6e5df}));
desktop.position.set(322,0,-10);scene.add(desktop);

const cube = new Mesh(new BoxGeometry(24,24,24),new MeshBasicMaterial({color:0xe88040}));
scene.add(cube);
const poses=['upright','reach','pickup','close','hand'], variants=['straight','tilted'], cams=['iso','side','top'];
const targets={
 upright:[[74,-31,139],[-.34,-1,.27],535,560],
 reach:[[134,14,113],[-.41,-1,.26],523,540],
 pickup:[[186,0,104],[-.26,-1,.21],570,518],
 close:[[45,0,150],[.5,-1,.32],310,500],
 hand:[[96,0,-2],[.32,-.69,1.1],196,150]
};
let current='upright', variant='tilted', angle='iso', dragging=false, request=0;
for(const id of variants){
 const [radius,lean]=data.pickups[id];
 el(id).textContent+=' · '+radius+' mm';
 el(id).title=(lean<0?-lean+'° inward':'Vertical')+', measured from the base axis';
}
const draw=()=>{if(!request)request=requestAnimationFrame(()=>{request=0;renderer.render(scene,camera,dragging)})};
const mark=(list,k)=>list.forEach(id=>el(id).setAttribute('aria-pressed',id===k));
function size(){
 const w=stage.clientWidth,h=stage.clientHeight;
 if(!w||!h)return;
 const [, ,sw,sh]=targets[current];
 const half=Math.max(sw,(current==='close' && w<470 ? sh+34 : sh)*w/h)/2;
 renderer.setSize(w,h);
 Object.assign(camera,{left:-half,right:half,top:half*h/w,bottom:-half*h/w});
 camera.updateProjectionMatrix();draw();
}
function gap(){
 const width=Number(el('gap').value);
 const pick=data.pickups[current==='close'?variant:current];
 cube.visible=!!pick&&desktop.visible&&width>=24;
 if(pick)cube.position.set(pick[0],0,12);
 el('readout').textContent=width+' mm';
 groups.hook.matrix.copy(groups.hand.matrix).multiply(hinge(data,data.angles[width-2]));
 groups.hook.matrixWorldNeedsUpdate=true;
 draw();
}
function model(){
 const hand=current==='hand', close=current==='close';
 mark(poses,current);mark(variants,variant);
 const lean=data.pickups[variant][1];
 el('hint').textContent=close?(lean?-lean+'° inward':'Vertical'):'Drag to rotate';
 el('options').classList.toggle('close',close);
 desktop.visible=!hand&&el('desk').checked;
 el('desk').disabled=hand;
 for(const p of parts)p.mesh.visible=!hand||p.near;
 for(const [k,g] of Object.entries(groups)){
   if(hand)g.matrix.identity();
   else g.matrix.set(...data.poses[close?variant:current][k].flat());
   g.matrixWorldNeedsUpdate=true;
 }
 gap();
}
function cameraView(id){
 angle=id;mark(cams,id);
 const [aim,iso]=targets[current];
 const dir=id==='iso'?iso:id==='side'?[0,-1,0]:[0,-.0001,1];
 controls.target.set(...aim);
 camera.position.copy(controls.target).add(new Vector3(...dir).normalize().multiplyScalar(1500));
 camera.zoom=1;controls.update();size();
}
function select(p){
 current=p;
 if(p==='close'||p==='pickup')el('gap').value=24;
 model();cameraView('iso');
}
function zoom(f){
 camera.zoom=Math.max(.54,Math.min(4,camera.zoom*f));
 camera.updateProjectionMatrix();draw();
}
controls.addEventListener('start',()=>{dragging=true;});
controls.addEventListener('change',()=>{
 if(dragging&&angle!=='iso'){angle='iso';mark(cams,'iso');}
 draw();
});
controls.addEventListener('end',()=>{dragging=false;draw()});
el('gap').oninput=gap;
el('desk').onchange=model;
el('reset').onclick=()=>{el('gap').value=31;el('desk').checked=true;variant='tilted';select('upright')};
el('in').onclick=()=>zoom(1.24);
el('out').onclick=()=>zoom(1/1.24);
for(const id of poses)el(id).onclick=()=>select(id);
// Both close pickups share one frame, so switching keeps the camera.
for(const id of variants)el(id).onclick=()=>{variant=id;model()};
for(const id of cams)el(id).onclick=()=>cameraView(id);
stage.addEventListener('keydown',ev=>{
 if(!ev.key.startsWith('Arrow'))return;
 ev.preventDefault();const horizontal=['ArrowLeft','ArrowRight'].includes(ev.key);
 const axis=horizontal?new Vector3(0,0,1):new Vector3(1,0,0).applyQuaternion(camera.quaternion);
 const sign=['ArrowRight','ArrowUp'].includes(ev.key)?1:-1;
 camera.position.sub(controls.target).applyAxisAngle(axis,.15*sign).add(controls.target);
 controls.update();mark(cams,'iso');angle='iso';draw();
});
new ResizeObserver(size).observe(stage);
select(location.hash==='#close'?'close':'upright');
renderer.render(scene,camera);
