import {execFile} from 'node:child_process';
import {readFile} from 'node:fs/promises';
import {createServer} from 'node:http';
import {promisify} from 'node:util';
import {pathToFileURL} from 'node:url';
import {defaults, settings} from './settings.mjs';

const local = path => new URL(path, import.meta.url);
const assets = new Map([
  ['/', 'index.html'], ['/app.mjs','app.mjs'], ['/scene.mjs','scene.mjs'],
  ['/settings.mjs','settings.mjs'], ['/replay.mjs','replay.mjs'], ['/style.css','style.css'],
  ['/robot.bin','build/robot.bin'],
  ['/three.js','node_modules/three/build/three.module.js'],
  ['/three.core.js','node_modules/three/build/three.core.js'],
  ['/orbit.js','node_modules/three/examples/jsm/controls/OrbitControls.js'],
]);
const types = {html:'text/html', css:'text/css', mjs:'text/javascript', js:'text/javascript', bin:'application/octet-stream'};

export async function simulate(input) {
  const profile = settings(input);
  const cp = await readFile(local('build/classpath.txt'),'utf8');
  // Leave nominal values untouched so the real robot source supplies them.
  const args = Object.keys(profile).filter(key => profile[key] !== defaults[key])
    .map(key => `${key}=${profile[key]}`);
  const {stdout} = await promisify(execFile)('java',['-Xmx256m','-cp',cp,'desktop.Simulation',...args],
    {timeout:12000,maxBuffer:4*1024*1024});
  return stdout.trim().split('\n').map(line => {
    const cols = line.split('\t');
    const values = cols.slice(0,10).map(Number);
    if (cols.length!==13 || !values.every(Number.isFinite)) throw Error('Invalid simulation output');
    const [ms,x,y,h,ex,ey,eh,speed,flags,power] = values;
    return {t:ms/1000,x,y,h,ex,ey,eh,speed,flags,power,step:cols[10],score:cols[11],park:cols[12]};
  });
}

if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url) {
  const port = Number(process.env.PORT || 24481);
  const host = `127.0.0.1:${port}`;
  let active = 0;
  createServer(async (req,res) => {
    res.setHeader('Cache-Control','no-store');
    const fail = (code,message) => res.writeHead(code,{'Content-Type':'text/plain'}).end(message);
    if (req.headers.host !== host || (req.headers.origin && req.headers.origin !== `http://${host}`))
      return fail(403,'Loopback only');
    if (req.method === 'POST' && req.url === '/run') {
      if (req.headers['content-type'] !== 'application/json') return fail(415,'Expected JSON');
      if (active >= 2) return fail(429,'Simulator busy. Try again.');
      active++;
      try {
        let body = '';
        for await (const chunk of req) {
          body += chunk;
          if (body.length > 8192) return fail(413,'Profile too large');
        }
        let input;
        try { input = settings(JSON.parse(body)); }
        catch (error) { return fail(400,error.message); }
        const frames = await simulate(input);
        res.writeHead(200,{'Content-Type':'application/json'}).end(JSON.stringify(frames));
      } catch (error) {
        console.error(error.stderr || error.message);
        fail(500,'Simulation failed. Check the terminal and try resetting tuning.');
      } finally { active--; }
      return;
    }
    const path = assets.get(req.url);
    if (!path || req.method !== 'GET') return fail(404,'Not found');
    try {
      const data = await readFile(local(path));
      res.writeHead(200,{'Content-Type':types[path.split('.').at(-1)]}).end(data);
    } catch { fail(404,'Missing asset'); }
  }).listen(port,'127.0.0.1',()=>console.log(`Pedro 3D → http://${host}`));
}
