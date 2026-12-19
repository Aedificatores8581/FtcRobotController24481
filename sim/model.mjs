// One-time, local conversion of the team's CAD export. No uploads or source changes.
import { existsSync, mkdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { homedir } from 'node:os';
import { join } from 'node:path';
import { Matrix4, Quaternion, Vector3 } from 'three';

const source = process.argv[2] || process.env.ROBOT_GLB || join(homedir(), 'Downloads/121226_blender_chaos.glb');
const out = 'build/robot.bin';
if (!existsSync(source)) {
  if (!existsSync(out)) console.log('No team GLB found; using the dimensioned fallback robot.');
  process.exit(0);
}
const stamp = JSON.stringify([source, statSync(source).mtimeMs, statSync(new URL(import.meta.url)).mtimeMs]);
if (existsSync(out) && existsSync(out+'.stamp') && readFileSync(out+'.stamp','utf8') === stamp) process.exit(0);
const data = readFileSync(source);
if (data.toString('ascii',0,4) !== 'glTF' || data.readUInt32LE(8) !== data.length) throw Error('Incomplete GLB');
const size = data.readUInt32LE(12);
const g = JSON.parse(data.toString('utf8',20,20+size));
const root = g.nodes.findIndex(n => n.name === 'robot_3d');
if (root < 0) throw Error('Expected the 24481 CAD assembly with a robot_3d root');
const parts = new Map();
const min = new Vector3(Infinity,Infinity,Infinity), max = min.clone().negate();
const v = new Vector3();
function accessor(index) {
  const a = g.accessors[index], b = g.bufferViews[a.bufferView];
  const Type = {5126:Float32Array,5125:Uint32Array,5123:Uint16Array,5121:Uint8Array}[a.componentType];
  const width = a.type === 'VEC3' ? 3 : 1;
  if (!Type || a.sparse || (b.byteStride && b.byteStride !== width*Type.BYTES_PER_ELEMENT))
    throw Error('Unexpected layout in the team export');
  const offset = data.byteOffset + 28 + size + (b.byteOffset||0) + (a.byteOffset||0);
  return new Type(data.buffer,offset,a.count*width);
}
// Merge CAD faces per moving part/material, clustering vertices on a ~0.12" grid.
// The source has >90k primitives; loading those individually would swamp WebGL.
function walk(id,parent,group='body') {
  const n=g.nodes[id];
  if (n.name==='high prints' && g.nodes.some(node=>node.name==='flower' && node.children?.includes(id))) group='bar';
  if (n.name==='flywheel') group='wheel';
  const m=n.matrix ? new Matrix4().fromArray(n.matrix) : new Matrix4().compose(
    new Vector3(...(n.translation||[0,0,0])),new Quaternion(...(n.rotation||[0,0,0,1])),new Vector3(...(n.scale||[1,1,1])));
  m.premultiply(parent);
  for(const p of g.meshes[n.mesh]?.primitives||[]) {
    if ((p.mode??4)!==4) continue;
    const key=group+':'+p.material;
    if(!parts.has(key)) parts.set(key,{group,mat:p.material,vertices:[],faces:[],ids:new Map()});
    const {ids,vertices,faces}=parts.get(key);
    const xyz=accessor(p.attributes.POSITION), idx=p.indices==null?null:accessor(p.indices);
    const remap=new Uint32Array(xyz.length/3);
    for(let i=0;i<remap.length;i++) {
      v.fromArray(xyz,3*i).applyMatrix4(m).multiplyScalar(1/.0254);
      min.min(v); max.max(v);
      const grid=group==='bar'?16:8;
      const cell=Math.round(v.x*grid)*1e8+Math.round(v.y*grid)*1e4+Math.round(v.z*grid);
      let k=ids.get(cell);
      if(k===undefined){ k=vertices.length/3; ids.set(cell,k); vertices.push(v.x,v.y,v.z); }
      remap[i]=k;
    }
    for(let i=0;i<(idx?.length??remap.length);i+=3) {
      const a=remap[idx?idx[i]:i], b=remap[idx?idx[i+1]:i+1], c=remap[idx?idx[i+2]:i+2];
      if(a!==b && b!==c && c!==a) faces.push(a,b,c);
    }
  }
  for(const child of n.children||[]) walk(child,m,group);
}
walk(root,new Matrix4());
const origin=min.clone().lerp(max,.5).setY(min.y);
const blocks=[],header=[];
for(const {group,mat,vertices,faces} of parts.values()) {
  if(!faces.length) continue;
  for(let i=0;i<vertices.length;i+=3) v.fromArray(vertices,i).sub(origin).toArray(vertices,i);
  header.push({group,mat,positions:vertices.length,indices:faces.length});
  blocks.push(Buffer.from(new Float32Array(vertices).buffer),Buffer.from(new Uint32Array(faces).buffer));
}
const json=JSON.stringify(header);
const prefix=Buffer.alloc(4); prefix.writeUInt32LE(Math.ceil(json.length/4)*4);
mkdirSync('build',{recursive:true});
writeFileSync(out,Buffer.concat([prefix,Buffer.from(json.padEnd(prefix.readUInt32LE())),...blocks]));
writeFileSync(out+'.stamp',stamp);
console.log('24481 model:',header.length,'draws,',header.reduce((v,h)=>v+h.indices/3,0),'triangles,',max.sub(min).toArray(),'inches');
