import test from 'node:test';
import assert from 'node:assert/strict';
import {existsSync,readFileSync} from 'node:fs';
import {Box3} from 'three';
import {simulate} from '../server.mjs';
import {settings} from '../settings.mjs';
import {analyze,farPollen,partnerAt,sample} from '../replay.mjs';
import {createScene} from '../scene.mjs';

async function trial(input={}) {
  return analyze(await simulate(input),settings(input));
}
const baseline = await trial();

test('real under-hive auto: one spin, three full feeds, flower and A5 within 30 s',()=>{
  const {frames,trips,last,garden,flower,closest} = baseline;
  assert.equal(trips.length,3);
  assert.equal(frames.filter((f,i)=>(f.flags&1) && !(frames[i-1]?.flags&1)).length,1);
  assert.ok(garden.t>trips[0].to && garden.t<trips[1].from.t);
  assert.ok(flower.t>trips[1].to && flower.t<trips[2].from.t);
  assert.ok(trips.every(t=>t.to-t.from.t>=2 && t.from.speed<1));
  assert.ok(frames.some(f=>f.park==='Driving to A5' && f.x>55 && f.y<60 && f.y>50));
  assert.ok(closest.rail.gap.rail>2 && closest.partner.gap.partner>0);
  assert.ok(closest.wall.gap.wall<0); // CAD-center assumption needs checking on the robot.
  assert.equal(last.park,'Reached');
  assert.ok(last.x<11 && last.y>94.75 && last.y<118.75 && last.t<30);
  assert.equal(last.flags,0);
  assert.ok(last.power<0);
});

test('estimated second tip needs both pickups and both far volleys on target',async()=>{
  assert.equal(farPollen(baseline,10),0);
  assert.equal(farPollen(baseline,17),4);
  assert.equal(farPollen(baseline,25),8);
  const missed=await trial({shotX:69});
  assert.equal(missed.trips.length,3);
  assert.equal(farPollen(missed,30),0);
});

test('direct parking is shorter but overlaps the illustrative partner',async()=>{
  const direct=await trial({under:0});
  assert.equal(direct.trips.length,3);
  assert.equal(direct.last.park,'Reached');
  assert.ok(direct.last.t<baseline.last.t);
  assert.equal(direct.closest.partner.gap.partner,0);
  assert.equal(direct.closest.partner.step,'Park in red A5');
});

test('missing camera: timed first and second shots, no unverified flower cycle',async()=>{
  const r=await trial({vision:1});
  assert.equal(r.trips.length,2);
  assert.equal(r.flower,undefined);
  assert.equal(r.last.score,'No far CELL reference');
  assert.equal(r.last.park,'Reached');
});

test('loss or elevation change after pickup prevents the final feed',async()=>{
  for (const vision of [2,3]) {
    const r=await trial({vision});
    assert.ok(r.flower);
    assert.equal(r.trips.length,2);
    assert.match(r.last.score,/not verified/);
    assert.equal(r.last.park,'Reached');
  }
});

test('power cap affects time budget and unsafe flower reach triggers the opmode guard',async()=>{
  const slow=await trial({limit:65});
  assert.equal(slow.trips.length,2);
  assert.match(slow.last.score,/not enough time/);
  const short=await trial({reach:7});
  assert.match(short.last.score,/clearance/);
});

test('initial heading and pod residuals separate physical pose from estimated pose',async()=>{
  const r=await trial({startH:3,driftX:.2,driftY:-.1,loop:20});
  assert.ok(Math.abs(r.frames[0].h-r.frames[0].eh-3)<1e-6);
  assert.ok(r.frames.some(f=>Math.hypot(f.x-f.ex,f.y-f.ey)>4));
  assert.equal(r.closest.rail.gap.rail,0);
  assert.ok(r.last.t<=30);
});

test('changed waypoints and feed timing affect Pedro; a new run resets globals',async()=>{
  const r=await trial({shotX:61,shotY:125,feed:1.75});
  assert.ok(Math.abs(r.trips[1].from.x-61)<.2);
  assert.ok(Math.abs(r.trips[1].from.y-125)<.2);
  assert.ok(r.trips[0].to-r.trips[0].from.t<1.8);
  assert.deepEqual((await trial()).last,baseline.last);
});

test('profile bounds and partner time window',()=>{
  for (const bad of [{loop:0},{loop:10.2},{under:3},{feed:NaN},{enter:22,exit:21},{unknown:1}])
    assert.throws(()=>settings(bad));
  const p=settings({partner:2,enter:20,exit:30});
  assert.equal(partnerAt(19,p),null);
  assert.deepEqual(partnerAt(25,p),[53,115]);
});

test('3D playback supports scrubbing, the procedural fallback and optional local CAD',()=>{
  const models=[null];
  if (existsSync('build/robot.bin')) models.push(readFileSync('build/robot.bin').buffer);
  for (const model of models) {
    const world=createScene(model);
    world.load(baseline);
    for (const t of [25,19,18.8,8.1,0,28.6]) {
      const f=sample(baseline,t);
      world.render(f);
      world.scene.updateMatrixWorld();
      world.scene.traverse(obj=>assert.ok(obj.matrixWorld.elements.every(Number.isFinite)));
      assert.equal(world.partner.visible,t>=22);
      assert.equal(world.body.position.x,f.x);
      if (t===18.8) {
        assert.ok(world.bar.rotation.x>1);
        assert.ok(new Box3().setFromObject(world.bar,true).min.z < -137);
      }
      if (t===0) assert.equal(world.bar.rotation.x,0);
    }
  }
});
