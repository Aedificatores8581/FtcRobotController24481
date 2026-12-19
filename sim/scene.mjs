import * as T from 'three';
import {clamp, farPollen, fieldSize as L, partnerAt, rad, rails} from './replay.mjs';

const red = 0xe2454c, blue = 0x347de1, steel = 0x9caab6, ink = 0x23303d;
const gold = 0xffbd21, mint = 0x12e7b0, violet = 0xc18aff;
const cube = new T.BoxGeometry(), sphere = new T.SphereGeometry(1,18,12);
const materials = new Map();
function solid(parent, geometry, color, x,y,z, w,h,d, opacity=1) {
  const key = `${color}:${opacity}`;
  if (!materials.has(key)) materials.set(key,new T.MeshStandardMaterial({
    color, roughness:.64, transparent:opacity<1, opacity, depthWrite:opacity===1,
  }));
  const obj = new T.Mesh(geometry,materials.get(key));
  obj.position.set(x,y,z);
  obj.scale.set(w,h,d);
  obj.castShadow = opacity===1;
  obj.receiveShadow = true;
  parent.add(obj);
  return obj;
}
const box = (parent,...args) => solid(parent,cube,...args);
const ball = parent => solid(parent,sphere,gold,0,0,0,1.75,1.75,1.75);
function group(parent,x=0,y=0,z=0) {
  const obj = new T.Group();
  parent.add(obj);
  obj.position.set(x,y,z);
  return obj;
}

function robot(parent,buffer) {
  const body = group(parent), bar = group(body,0,1.87,7.01), wheel = group(body,-.2,12.45,-.78);
  if (buffer) {
    const length = new DataView(buffer).getUint32(0,true);
    const header = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer,4,length)));
    let offset = length+4;
    const palette = [0x171820,steel,0x434854,0x252935,0xd6af77,0xf2f4fb,red];
    for (const part of header) {
      const geo = new T.BufferGeometry();
      geo.setAttribute('position',new T.BufferAttribute(new Float32Array(buffer,offset,part.positions),3));
      offset += part.positions*4;
      geo.setIndex(new T.BufferAttribute(new Uint32Array(buffer,offset,part.indices),1));
      offset += part.indices*4;
      geo.computeVertexNormals();
      const mesh = new T.Mesh(geo,new T.MeshStandardMaterial({
        color:palette[part.mat], flatShading:true, side:T.DoubleSide, roughness:.56, metalness:.14,
      }));
      mesh.castShadow = mesh.receiveShadow = true;
      const joint = {body,bar,wheel}[part.group];
      if (joint !== body) mesh.position.copy(joint.position).negate();
      joint.add(mesh);
    }
  } else {
    box(body,ink,0,3,0,13,4,17);
    box(body,red,0,7,-2,12,6,10);
    for (const x of [-6.4,6.4]) for (const z of [-5.7,5.7])
      solid(body,new T.CylinderGeometry(2,2,1.9,16),0x161c24,x,2,z,1,1,1).rotation.z=Math.PI/2;
    solid(wheel,new T.CylinderGeometry(3,3,6,20),ink,0,0,0,1,1,1).rotation.z=Math.PI/2;
    box(wheel,red,0,3,0,5,.2,.6);
    for (const x of [-5,5]) box(bar,steel,x,3.5,0,.6,7,.6);
    box(bar,red,0,7,0,11,.8,.8);
    box(body,ink,0,11,4,3,2,2);
  }
  // The small triangle points toward the Limelight and the front bar.
  const nose = solid(body,new T.ConeGeometry(1.7,4,3),mint,0,17,3,1,1,1);
  nose.rotation.x=Math.PI/2;
  const intake = box(body,mint,0,1.2,8.65,12,.5,.6);
  return {body,bar,wheel,intake};
}

function hive(parent,x,color) {
  const pivot = group(parent,x,43.95,-70.7);
  box(pivot,ink,0,0,0,2,2,32);
  for (const side of [-1,1]) {
    const cell = group(pivot,0,-2,side*14.7);
    box(cell,color,0,-4,0,19,.6,12);
    for (const edge of [-1,1]) {
      box(cell,color,edge*9.2,0,0,.7,8,12);
      box(cell,color,0,0,edge*5.8,19,8,.5,.59);
      box(cell,color,0,4,edge*5.8,19,.7,.7);
    }
    // Markers show the tag faces; they are intentionally not scannable codes.
    for (const dx of [-6,6]) {
      box(cell,0xffffff,dx,-.3,side*6.2,5,5,.3);
      box(cell,ink,dx,-.3,side*6.4,3.8,3.8,.3);
      box(cell,0xffffff,dx,-.3,side*6.6,1.7,1.7,.3);
    }
  }
  return pivot;
}

function field(scene,label) {
  const edges = [0,22.75,46.75,70.75,94.75,118.75,L];
  for(let i=0;i<6;i++) for(let j=0;j<6;j++) {
    const a=edges[i], b=edges[i+1], c=edges[j], d=edges[j+1];
    box(scene,(i+j)%2 ? 0x87919b : 0x919ba4,(a+b)/2,-.61,-(c+d)/2,b-a-.14,1.2,d-c-.14);
  }
  box(scene,ink,L/2,-2,-L/2,L+2,2,L+2);
  for (const s of [0,L]) {
    box(scene,steel,L/2,6,-s,L,12,.6,.15);
    box(scene,steel,s,6,-L/2,.6,12,L,.15);
    box(scene,ink,L/2,12,-s,L,.7,.8);
    box(scene,ink,s,12,-L/2,.8,.7,L);
  }
  for (const [x,z,color] of [[5.5,-106.75,red],[136,-34.75,blue]]) {
    box(scene,color,x,.04,z,11,.08,24,.45);
    for(const side of [-1,1]) {
      box(scene,color,x+side*5.5,.11,z,.65,.12,24);
      box(scene,color,x,.11,z+side*12,11,.12,.65);
    }
  }
  box(scene,red,11.5,.05,-1,23,.1,2);
  box(scene,blue,L-11.5,.05,1-L,23,.1,2);
  rails.forEach(([a,b,c,d],i)=>{
    const x=(a+c)/2, color=i?blue:red;
    box(scene,color,x,1.3,-(b+d)/2,c-a,2.6,d-b);
    box(scene,steel,x,22,-70.7,2,44,2);
    for (const sign of [-1,1]) {
      const brace = box(scene,color,x,15,-70.7+sign*9.5,1.65,33,1.65);
      brace.rotation.x = -sign*.61;
    }
  });
  box(scene,steel,71.25,43.95,-70.7,50,1.8,1.8);
  const redHive = hive(scene,58.5,red);
  hive(scene,84,blue).rotation.x = Math.PI/6;
  const flowers = [[46.75,137.7,0],[3.8,47,90],[137.7,94.75,-90],[94.5,3.8,180]];
  const gates = flowers.map(([x,y,yaw])=>{
    const frame = group(scene,x,0,-y);
    frame.rotation.y = yaw*rad;
    box(frame,ink,0,6,-3,19,12,1);
    for (const side of [-1,1]) box(frame,0x448268,side*9,6,-1.5,1,12,3);
    const gate = group(frame,0,3,0);
    box(gate,0x50b48c,0,1,0,17,2,1);
    for (let i=0;i<4;i++) {
      box(frame,steel,(i-1.5)*4.3,6,-1,3.7,8,.5,.4);
      if (yaw) ball(frame).position.set((i-1.5)*4.3,7,0);
    }
    return gate;
  });
  label(scene,'A5  •  PARK',5,4,-107);
  label(scene,'GARDEN',12,4,-4);
  label(scene,'FLOWER',46.75,17,-139);
  label(scene,'RED HIVE',58.5,58,-70.7);
  label(scene,'AUDIENCE',71,1,9);
  return {redHive,gate:gates[0]};
}

function line(parent,points,color) {
  const geo = new T.BufferGeometry().setFromPoints(points);
  const obj = new T.Line(geo,new T.LineBasicMaterial({color}));
  parent.add(obj);
  return obj;
}

export function createScene(buffer, label=()=>{}) {
  const scene = new T.Scene();
  scene.background = new T.Color(0x141c26);
  scene.add(new T.HemisphereLight(0xf2f7ff,0xb5bcce,1.85));
  const light = new T.DirectionalLight(0xfff0d8,2.15);
  light.position.set(0,170,-20);
  light.target.position.set(70,0,-70);
  scene.add(light,light.target);
  light.castShadow=true;
  light.shadow.mapSize.set(2048,2048);
  Object.assign(light.shadow.camera,{left:-111,right:111,bottom:-111,top:111,near:1,far:330});
  light.shadow.camera.updateProjectionMatrix();
  light.shadow.normalBias=.14;
  const {redHive,gate} = field(scene,label);
  const {body,bar,wheel,intake} = robot(scene,buffer);
  const partner = group(scene);
  box(partner,violet,0,8,0,18,16,18,.43);
  box(partner,violet,0,.3,0,18,.4,18);
  label(partner,'PARTNER',0,20,0);
  const outline = [[-7.365,-8.51],[7.365,-8.51],[7.365,8.51],[-7.365,8.51],[-7.365,-8.51]]
    .map(([x,z])=>new T.Vector3(x,.32,z));
  const estimate = line(scene,outline,0xffffff);
  const footprint = line(body,outline,mint);
  const garden = Array.from({length:4},()=>ball(scene));
  const flower = Array.from({length:4},()=>ball(scene));
  const pollen = Array.from({length:12},()=>ball(scene));
  const loaded = Array.from({length:8},(_,i)=>{
    const obj=ball(redHive);
    obj.position.set(((i%4)-1.5)*4,-3.7,-12.6-4*Math.floor(i/4));
    return obj;
  });
  const routes = group(scene);
  let run;
  function load(next) {
    run = next;
    for (const child of routes.children) {
      child.geometry.dispose();
      child.material.dispose();
    }
    routes.clear();
    const pts = run.frames.filter((_,i)=>i%3===0);
    line(routes,pts.map(f=>new T.Vector3(f.ex,.22,-f.ey)),0xffffff);
    line(routes,pts.map(f=>new T.Vector3(f.x,.25,-f.y)),mint);
  }
  function render(f,showPath=true) {
    const {t,x,y,h,flags} = f;
    routes.visible = estimate.visible = showPath;
    body.position.set(x,0,-y);
    body.rotation.y = Math.PI/2+h*rad;
    estimate.position.set(f.ex,0,-f.ey);
    estimate.rotation.y = Math.PI/2+f.eh*rad;
    footprint.material.color.set(Math.min(...Object.values(f.gap))<=0 ? 0xff412d : mint);
    bar.rotation.x = f.drop*1.38;
    wheel.rotation.x = f.spin*28;
    intake.visible = !!(flags&4);
    const other = partnerAt(t,run.p);
    partner.visible = !!other;
    if (other) partner.position.set(other[0],0,-other[1]);

    const count = farPollen(run,t);
    loaded.forEach((obj,i)=>obj.visible=i<count);
    const tip = trip => trip ? clamp((t-trip.from.t-.75*(trip.to-trip.from.t)-.53)/.55) : 0;
    redHive.rotation.x = Math.PI/6*(-1+2*tip(run.trips[0])-(count===8?2*tip(run.trips[2]):0));
    const release = run.flower ? t-run.flower.t : -1;
    gate.rotation.x = clamp(release*4)*1.3;
    for(let i=0;i<4;i++) {
      const u = run.garden ? clamp((t-run.garden.t-i*.072)/.23) : 0;
      garden[i].visible = u<1;
      garden[i].position.set((21-4*i)*(1-u)+(x-7)*u,1.8,-(2+u*(y-2)));
      const v = clamp((release-.03*i)/.35);
      flower[i].visible = v<1;
      flower[i].position.set(46.75+(i-1.5)*4.3*(1-v),7-5*v,-137.7+(137.7-y-7)*v);
    }
    for (let i=0;i<12;i++) {
      const trip = run.trips[Math.floor(i/4)], obj = pollen[i];
      obj.visible=false;
      if (!trip?.pickup) continue;
      const a = trip.from;
      const progress = (t-a.t-(i%4)*(trip.to-a.t)/4)/.53;
      if (progress<0 || progress>1) continue;
      obj.visible=true;
      const dy = trip.y-a.y;
      const dx = Math.max(-120,Math.min(120,trip.x-a.x));
      obj.position.set(a.x+dx*progress,14+36*progress+62*progress*(1-progress),-a.y-dy*progress);
    }
  }
  return {scene,load,render,body,bar,wheel,partner};
}
