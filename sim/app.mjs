import * as T from 'three';
import {OrbitControls} from '/orbit.js';
import {createScene} from './scene.mjs';
import {analyze, farPollen, rad, sample} from './replay.mjs';
import {defaults, groups, settings} from './settings.mjs';

const $ = id => document.getElementById(id);
const fmt = n => n.toFixed(2);
let run, world, camera, controls, renderer, recorder;
let view = 'overview', time = 0, playing = false, dirty = true;
const labels = [];
const inputs = {};

function buildForm() {
  for (const [title,fields] of Object.entries(groups)) {
    const section = document.createElement('details');
    section.open = title === 'Scenario' || title === 'Pedro & chassis';
    const summary = document.createElement('summary');
    summary.textContent = title;
    section.append(summary);
    for (const [name,[text,initial,range,max,step]] of Object.entries(fields)) {
      const label = document.createElement('label');
      label.textContent = text;
      const choices = Array.isArray(range);
      const input = document.createElement(choices?'select':'input');
      if (choices) range.forEach((choice,i)=>input.add(new Option(choice,i)));
      else Object.assign(input,{type:'number',min:range,max,
        step:Math.abs((initial-range)/step-Math.round((initial-range)/step))<1e-7?step:'any',required:true});
      input.value = initial;
      input.name = name;
      inputs[name] = input;
      label.append(input);
      section.append(label);
    }
    $('tune').append(section);
  }
  $('tune').oninput = () => $('run').textContent = 'Run changes';
  $('tune').onsubmit = e => { e.preventDefault(); simulate(); };
}

function profile() {
  return settings(Object.fromEntries(Object.entries(inputs).map(([key,input]) =>
    [key,input.value === '' ? NaN : Number(input.value)])));
}
function populate(p) {
  for (const [key,value] of Object.entries(p)) inputs[key].value=value;
}

function addLabel(parent,text,x,y,z) {
  const canvas = document.createElement('canvas');
  canvas.width=384;
  canvas.height=80;
  const ctx=canvas.getContext('2d');
  ctx.fillStyle='#0f1825e0';
  ctx.fillRect(0,0,384,80);
  ctx.fillStyle='#ffffff';
  ctx.textAlign='center';
  ctx.font='bold 34px system-ui';
  ctx.fillText(text,192,52);
  const map=new T.CanvasTexture(canvas);
  map.colorSpace=T.SRGBColorSpace;
  const sprite=new T.Sprite(new T.SpriteMaterial({map,depthWrite:false}));
  sprite.scale.set(21,4.375,1);
  sprite.position.set(x,y,z);
  labels.push(sprite);
  parent.add(sprite);
}

function setView(name) {
  view=name;
  document.querySelectorAll('[data-view]').forEach(el=>el.classList.toggle('chosen',el.dataset.view===name));
  controls.enabled = name==='overview' || name==='plan';
  controls.enableRotate = name==='overview';
  $('hint').textContent = name==='overview' ? 'Drag to orbit · Scroll to zoom'
    : name==='plan' ? 'Right-drag to pan · Scroll to zoom' : 'Camera locked to robot';
  if (controls.enabled) {
    const distance = (name==='plan'?226:275)*Math.max(1,1/camera.aspect);
    controls.target.set(70.75,name==='plan'?0:7,-70.75);
    camera.position.copy(controls.target).addScaledVector(
      (name==='plan'?new T.Vector3(0,1,.0001):new T.Vector3(-.26,.91,.72)).normalize(),distance);
    controls.update();
  }
  dirty=true;
}

function resize() {
  const w=Math.max(1,$('viewport').clientWidth), h=Math.max(1,$('viewport').clientHeight);
  renderer.setSize(w,h,false);
  camera.aspect=w/h;
  camera.updateProjectionMatrix();
  setView(view);
}

function showResult() {
  const {p,steps,trips,closest,last,flower} = run;
  $('route').textContent=`RED AUDIENCE  /  ${p.under?'UNDER HIVE':'DIRECT'}  /  A5`;
  const result=$('result');
  result.replaceChildren();
  function row(entries) {
    const div=document.createElement('div');
    div.className='metrics';
    for (const [name,value,f,risk] of entries) {
      const item=document.createElement(f?'button':'div');
      item.textContent=name;
      const number=document.createElement('strong');
      number.textContent=value;
      item.append(number);
      if (risk) item.className='risk';
      if (f) {
        item.title=`Jump to ${fmt(f.t)} s`;
        item.onclick=()=>seek(f.t);
      }
      div.append(item);
    }
    result.append(div);
  }
  const finished = last.park==='Reached';
  const inZone = last.x>=0 && last.x<=11 && last.y>=94.75 && last.y<=118.75;
  row([['Elapsed',`${fmt(last.t)} s`,last,!finished],
    ['Feeds',`${trips.length} / 3`,trips.at(-1)?.from,trips.length<3],
    ['A5 center',finished?(inZone?'Inside':'Outside'):'Unsettled',last,!finished||!inZone]]);
  row(['rail','partner','wall'].map((k,i)=>{
    const f=closest[k], gap=f?.gap[k];
    return [['Rail min','Partner min','Wall min'][i],f?`${fmt(gap)}″`:'—',f,gap<=0];
  }));
  result.append(`${last.score}. ${trips.length===3 && !flower?'Bar missed modeled contact. ':''}Pedro park: ${last.park}.`);
  if (closest.wall?.t===0 && closest.wall.gap.wall<0)
    result.append(' Check start Y: CAD center assumed.');
  $('jump').length=1;
  $('ticks').replaceChildren();
  let shots=0;
  steps.forEach((f,i)=>{
    const name=f.step==='Shooting'?['Preload feed','Garden feed','Flower feed'][shots++]:f.step;
    $('jump').add(new Option(`${fmt(f.t)}  ${name}`,f.t));
    const tick=document.createElement('span');
    tick.style.left=`${100*f.t/last.t}%`;
    tick.style.width=`${100*((steps[i+1]?.t??last.t)-f.t)/last.t}%`;
    if (f.flags&2) tick.className='feed';
    $('ticks').append(tick);
  });
  $('timeline').max=last.t;
}

function setPlaying(value) {
  playing=value;
  $('play').textContent=value?'Pause':'Play';
}
function seek(t) {
  if (!run) return;
  setPlaying(false);
  time=Math.max(0,Math.min(t,run.last.t));
  dirty=true;
}

async function simulate() {
  if ($('run').disabled || recorder) return;
  $('run').disabled=true;
  $('run').textContent='Running…';
  $('error').textContent='';
  setPlaying(false);
  try {
    const p=profile();
    const response=await fetch('/run',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(p)});
    if (!response.ok) throw Error(await response.text());
    run=analyze(await response.json(),p);
    world?.load(run);
    showResult();
    $('csv').disabled=$('play').disabled=false;
    $('record').disabled=!renderer || !window.MediaRecorder || !$('field').captureStream;
    seek(0);
    setPlaying(true);
    $('run').textContent=JSON.stringify(p)===JSON.stringify(profile())?'Run simulation':'Run changes';
  } catch (e) {
    $('error').textContent=e.message;
    $('run').textContent='Run simulation';
  } finally { $('run').disabled=false; }
}

function draw() {
  const f=sample(run,time);
  const {x,y,h,ex,ey,flags,gap}=f;
  if (world) {
    world.render(f,$('path').checked);
    for (const label of labels) label.visible=$('labels').checked;
    if (view==='follow' || view==='front') {
      const front=view==='front';
      const a=h*rad+(front?1.01:Math.PI+.28);
      const dist=front?34:48;
      camera.position.set(x+Math.cos(a)*dist,front?18:36,-y-Math.sin(a)*dist);
      camera.lookAt(x+7*Math.cos(h*rad),front?6:9,-y-7*Math.sin(h*rad));
    }
    renderer.render(world.scene,camera);
  }
  $('step').textContent=f.step;
  $('clock').textContent=`${fmt(30-time)} s left`;
  $('systems').textContent=`Wheel ${flags&1?'ON':'off'} · Intake ${flags&4?'ON':'off'} · Bar ${f.power.toFixed(2)} · Gate ${flags&2?'OPEN':'shut'}`;
  $('time').textContent=`${fmt(time)} / ${fmt(run.last.t)} s`;
  $('timeline').value=time;
  $('warning').textContent=Object.entries(gap).filter(([,v])=>v<=0)
    .map(([k])=>`Check ${k} clearance`).join(' · ');
  const data=[['X',`${fmt(x)}″`],['Y',`${fmt(y)}″`],['YAW',`${(h>180?h-360:h).toFixed(1)}°`],
    ['SPEED',`${f.speed.toFixed(1)}″/s`],['ODO Δ',`${fmt(Math.hypot(x-ex,y-ey))}″`],
    ['RAIL',`${fmt(gap.rail)}″`],['FAR (EST.)',`${farPollen(run,time)} / 8`]];
  $('telemetry').innerHTML=data.map(([key,value])=>`<div>${key}<strong>${value}</strong></div>`).join('');
}

function save(blob,name) {
  const a=document.createElement('a');
  a.href=URL.createObjectURL(blob);
  a.download=name;
  a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),10000);
}
function record() {
  if (recorder) { recorder.stop(); return; }
  try {
    const chunks=[];
    const stream=$('field').captureStream(30);
    recorder=new MediaRecorder(stream);
    recorder.ondataavailable=e=>chunks.push(e.data);
    recorder.onstop=()=>{
      const type=recorder.mimeType;
      save(new Blob(chunks,{type}),`24481-${run.p.under?'under':'direct'}.${type.includes('mp4')?'mp4':'webm'}`);
      stream.getTracks().forEach(track=>track.stop());
      recorder=null;
      $('record').textContent='Record';
      $('run').disabled=false;
    };
    recorder.start();
    $('record').textContent='Stop & save';
    $('run').disabled=true;
    seek(0);
    setPlaying(true);
  } catch(e) { recorder=null; $('error').textContent=e.message; }
}

function bind() {
  for (const el of document.querySelectorAll('[data-view]')) el.onclick=()=>setView(el.dataset.view);
  $('path').onchange=$('labels').onchange=()=>dirty=true;
  $('run').onclick=simulate;
  $('reset').onclick=()=>{ populate(defaults); simulate(); };
  $('play').onclick=()=>{
    if (time>=run.last.t) seek(0);
    setPlaying(!playing);
  };
  $('restart').onclick=()=>seek(0);
  $('timeline').oninput=e=>seek(Number(e.target.value));
  $('jump').onchange=e=>{ seek(Number(e.target.value)); e.target.selectedIndex=0; };
  $('record').onclick=record;
  $('save').onclick=()=>{
    try { save(new Blob([JSON.stringify(profile(),null,2)],{type:'application/json'}),'24481-tuning.json'); }
    catch(e) { $('error').textContent=e.message; }
  };
  $('open').onclick=()=>$('file').click();
  $('file').onchange=async e=>{
    try {
      const file=e.target.files[0];
      if (!file) return;
      if (file.size>8192) throw Error('Profile too large');
      populate(settings(JSON.parse(await file.text())));
      simulate();
    } catch(err) { $('error').textContent=err.message; }
    finally { e.target.value=''; }
  };
  $('csv').onclick=()=>{
    const columns=['t','x','y','h','ex','ey','eh','speed','flags','power','step','score','park'];
    const rows=run.frames.map(f=>[...columns.map(k=>JSON.stringify(f[k])),f.gap.rail,f.gap.wall,
      Number.isFinite(f.gap.partner)?f.gap.partner:''].join(','));
    save(new Blob([[columns.join(',')+',rail,wall,partner',...rows].join('\n')],{type:'text/csv'}),'24481-trace.csv');
  };
}

async function start() {
  buildForm();
  bind();
  try {
    renderer=new T.WebGLRenderer({canvas:$('field'),antialias:true});
    renderer.setPixelRatio(Math.min(devicePixelRatio,1.75));
    renderer.shadowMap.enabled=true;
    renderer.shadowMap.type=T.PCFShadowMap;
    camera=new T.PerspectiveCamera(42,1,.5,1500);
    controls=new OrbitControls(camera,$('field'));
    controls.minDistance=15;
    controls.maxDistance=1200;
    controls.maxPolarAngle=1.54;
    controls.addEventListener('change',()=>dirty=true);
    const model=await fetch('/robot.bin');
    world=createScene(model.ok?await model.arrayBuffer():null,addLabel);
    $('model').textContent=model.ok?'LOCAL  /  TEAM CAD':'LOCAL  /  PROXY BODY';
    resize();
    new ResizeObserver(resize).observe($('viewport'));
  } catch (e) {
    console.error(e);
    renderer=null;
    world=null;
    $('model').textContent='3D unavailable • Check WebGL 2';
    document.querySelectorAll('[data-view]').forEach(el=>el.disabled=true);
  }
  await simulate();
  let previous=performance.now();
  function frame(now) {
    if (playing) {
      time=Math.min(time+Math.max(0,Math.min(.1,(now-previous)/1000))*Number($('rate').value),run.last.t);
      if (time>=run.last.t) {
        setPlaying(false);
        if (recorder?.state==='recording') recorder.stop();
      }
      dirty=true;
    }
    if (run && dirty) { draw(); dirty=false; }
    previous=now;
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}
start();
