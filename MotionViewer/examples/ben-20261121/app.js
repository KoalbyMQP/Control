import * as THREE from 'three';
import {OrbitControls} from './vendor/OrbitControls.js';
import {advance} from './timeline.mjs';
const $=id=>document.getElementById(id);
let data,poses,frame=0,playing=false,elapsed=0,previous=performance.now();
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));$('view').appendChild(renderer.domElement);
const scene=new THREE.Scene();scene.background=new THREE.Color('#121d29');
const camera=new THREE.PerspectiveCamera(43,1,.01,1000);camera.up.set(0,0,1);
const controls=new OrbitControls(camera,renderer.domElement);controls.enableDamping=true;
scene.add(new THREE.HemisphereLight(0xc8e6ff,0x3b3430,2.4));const light=new THREE.DirectionalLight(0xffffff,2.5);light.position.set(3,-4,6);scene.add(light);
const grid=new THREE.GridHelper(10,100,0x536374,0x293b4d);grid.rotation.x=Math.PI/2;scene.add(grid);
const robot=new THREE.Group();scene.add(robot);const meshes=[];let lastRoot=null;
const resize=()=>{const v=$('view');camera.aspect=v.clientWidth/v.clientHeight;camera.updateProjectionMatrix();renderer.setSize(v.clientWidth,v.clientHeight);};new ResizeObserver(resize).observe($('view'));
function stop(){playing=false;$('play').textContent='Play';}
function home(){const p=new THREE.Vector3(...data.frames[frame].root_pos_w_m);controls.target.copy(p).add(new THREE.Vector3(0,0,-.23));camera.position.copy(controls.target).add(new THREE.Vector3(1.5,-2.2,1.0));controls.update();lastRoot=p;grid.position.set(p.x,p.y,0);}
function show(index){
 frame=Math.max(0,Math.min(index,data.frames.length-1));const f=data.frames[frame],n=data.manifest.body_names.length;
 meshes.forEach((m,i)=>m.matrix.fromArray(poses,(frame*n+data.meshes[i].body)*16));
 const p=new THREE.Vector3(...f.root_pos_w_m);
 if($('follow').checked&&lastRoot){const delta=p.clone().sub(lastRoot);camera.position.add(delta);controls.target.add(delta);}
 lastRoot=p;grid.position.set(Math.round(p.x),Math.round(p.y),0);
 $('time').textContent=f.sim_time_s.toFixed(2)+' s';$('episode').textContent=f.episode_id;$('step').textContent=f.step;$('frame').textContent=`${frame+1} / ${data.frames.length}`;
 const names={initial:'Initial state',state:'Recorded state',terminal:'Terminal state',reset:'Reset · New episode'};
 $('badge').textContent=names[f.phase];$('badge').className=f.phase;
 $('reason').textContent=f.phase==='terminal'?f.termination_reasons.join(' · '):f.phase==='reset'?'Showing the recorded post-reset state; no interpolation across episodes.':'Recorded motion replay; stability has not been certified.';
 $('seek').value=frame;$('duration').textContent=`${f.sim_time_s.toFixed(2)} / ${data.frames.at(-1).sim_time_s.toFixed(2)} s`;
 document.querySelectorAll('.joint-value').forEach((el,i)=>el.textContent=f.joint_pos_rad[i].toFixed(4));
 // Read-only diagnostic for automation and frame-level verification.
 window.replayState={frame,phase:f.phase,episode:f.episode_id,time:f.sim_time_s,root:[...f.root_pos_w_m],playing};
}
function seek(i){stop();elapsed=0;show(i);}
$('play').onclick=()=>{if(!data)return;if(playing){stop();return;}if(frame===data.frames.length-1)show(0);playing=true;elapsed=0;previous=performance.now();$('play').textContent='Pause';};
$('prev').onclick=()=>data&&seek(frame-1);$('next').onclick=()=>data&&seek(frame+1);$('seek').oninput=e=>data&&seek(Number(e.target.value));$('home').onclick=()=>data&&home();
document.addEventListener('keydown',e=>{if(e.target.matches('input,select'))return;if(e.code==='Space'){e.preventDefault();$('play').click();}if(e.code==='ArrowRight')$('next').click();if(e.code==='ArrowLeft')$('prev').click();});
async function fetchOK(url){const r=await fetch(url);if(!r.ok)throw Error(`${url}: HTTP ${r.status}`);return r;}
async function load(){
 data=await(await fetchOK('replay.json')).json();if(data.schema!=='ava-browser-replay-v1')throw Error('Unsupported replay schema');
 const [g,p]=await Promise.all(['geometry.bin','poses.bin'].map(async u=>(await fetchOK(u)).arrayBuffer()));poses=new Float32Array(p);
 if(poses.length!==data.frames.length*data.manifest.body_names.length*16)throw Error('Pose buffer length mismatch');
 data.meshes.forEach(m=>{const geometry=new THREE.BufferGeometry();geometry.setAttribute('position',new THREE.BufferAttribute(new Float32Array(g,m.position_offset,m.position_count),3));geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(g,m.index_offset,m.index_count),1));geometry.computeVertexNormals();const mesh=new THREE.Mesh(geometry,new THREE.MeshStandardMaterial({color:0xb9c9da,metalness:.15,roughness:.55,side:THREE.DoubleSide}));mesh.matrixAutoUpdate=false;robot.add(mesh);meshes.push(mesh);});
 $('source').textContent=`Ben · model_111998.pt · Policy ${data.manifest.checkpoint_sha256.slice(0,8)} · ${data.manifest.joint_names.length} joints · ${data.manifest.source_kind==='isaac_runtime'?'Recorded Isaac trajectory':'Synthetic trajectory'}`;
 $('seek').max=data.frames.length-1;$('resetcount').textContent=`${data.validation.resets} ${data.validation.resets === 1 ? 'reset' : 'resets'}`;
 data.manifest.joint_names.forEach(n=>{const row=document.createElement('div');row.className='joint';const name=document.createElement('span');name.textContent=n.replace(/^tn__/,'').replace(/_[^_]+$/,'');const val=document.createElement('span');val.className='joint-value';row.append(name,val);$('joints').append(row);});
 data.frames.forEach((f,i)=>{if(f.phase!=='terminal')return;const b=document.createElement('button');b.className='event';const t=document.createElement('span');t.textContent=`${f.sim_time_s.toFixed(2)} s · EP ${f.episode_id}`;const reason=document.createElement('span');reason.textContent=f.termination_reasons.join(', ');b.append(t,reason);b.onclick=()=>seek(i);$('events').append(b);});
 show(0);home();$('play').disabled=false;
}
function animate(now){requestAnimationFrame(animate);const dt=Math.min((now-previous)/1000,.1);previous=now;
 if(playing&&data){elapsed+=dt*Number($('speed').value);
   const next=advance(data.frames,frame,elapsed);elapsed=next.elapsed;
   if(next.index!==frame)show(next.index);
   if(frame===data.frames.length-1)stop();
 }
 controls.update();renderer.render(scene,camera);
}
load().catch(e=>{stop();$('badge').textContent='Loading failed';$('badge').className='terminal';$('reason').textContent=e.message;console.error(e);});requestAnimationFrame(animate);
