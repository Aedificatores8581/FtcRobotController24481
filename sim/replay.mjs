export const fieldSize = 141.5;
export const rails = [[46, 50, 48.6, 91.4], [93.9, 50, 96.5, 91.4]];
export const rad = Math.PI / 180;
export const clamp = x => Math.max(0, Math.min(x, 1));

export function partnerAt(t, p) {
  if (!p.partner || t < p.enter || t > p.exit) return null;
  const f = p.partner === 2 ? (t-p.enter)/(p.exit-p.enter) : 0;
  return [p.px+(p.endX-p.px)*f, p.py+(p.endY-p.py)*f];
}

// Axis-aligned envelope of the rotated CAD body. Conservative near corners.
export function gaps({x,y,h,t}, p) {
  const c = Math.abs(Math.cos(h*rad)), s = Math.abs(Math.sin(h*rad));
  const dx = 8.51*c+7.365*s, dy = 8.51*s+7.365*c;
  const gap = ([left,bottom,right,top]) => Math.hypot(
    Math.max(0,left-x-dx,x-dx-right), Math.max(0,bottom-y-dy,y-dy-top));
  const other = partnerAt(t,p);
  return {
    rail: Math.min(...rails.map(gap)),
    wall: Math.min(x-dx,y-dy,fieldSize-x-dx,fieldSize-y-dy),
    partner: other ? gap([other[0]-9,other[1]-9,other[0]+9,other[1]+9]) : Infinity,
  };
}

export function analyze(frames,p) {
  const steps = [], feeds = [], closest = {};
  let prev, drop = 0, spin = 0;
  for (const f of frames) {
    if (prev?.step !== f.step) steps.push(f);
    const dt = f.t-(prev?.t ?? 0);
    if (prev?.power > 0) drop += dt*1000/p.lower;
    if (prev?.power < -.1) drop -= dt*1000/p.raise;
    f.drop = drop = clamp(drop);
    if (prev?.flags & 1) spin += dt;
    f.spin = spin;
    if ((f.flags & 2) && !(prev?.flags & 2)) feeds.push({from:f});
    if (!(f.flags & 2) && (prev?.flags & 2)) feeds.at(-1).to = f.t;
    f.gap = gaps(f,p);
    for (const [key,value] of Object.entries(f.gap))
      if (value < (closest[key]?.gap[key] ?? Infinity)) closest[key] = f;
    prev = f;
  }
  const last = frames.at(-1);
  const complete = feeds.filter(({from,to}) => to-from.t >= p.feed-.0001);
  const flower = frames.find(f => f.step === 'Slow flower push' && f.drop > .95 &&
    Math.abs(f.x+p.reach*Math.cos(f.h*rad)-46.75) < 3 &&
    f.y+p.reach*Math.sin(f.h*rad) >= 137.7-.3);
  const garden = frames.find(f => f.step === 'Collect garden' && (f.flags&4) && f.x < 26 && f.y < 12);
  const trips = complete.map(({from,to}, i) => {
    // Simple horizontal sightline check against a ~19" mouth, not a ballistic model.
    const y = i === 0 ? 58 : 83.4;
    const forward = Math.sin(from.h*rad);
    const distance = (y-from.y)/forward;
    const x = from.x + Math.cos(from.h*rad)*distance;
    const aimed = distance > 0 && Math.abs(x-58.5) <= 9.5-1.75;
    return {from,to,x,y,aimed,pickup:[true,!!garden,!!flower][i]};
  });
  return {frames,p,last,steps,feeds,trips,flower,garden,closest};
}

export function farPollen(run,t) {
  let count=0;
  for (const trip of run.trips.slice(1)) {
    if (!trip.pickup || !trip.aimed) continue;
    for (let i=0;i<4;i++)
      if (t>=trip.from.t+i*(trip.to-trip.from.t)/4+.53) count++;
  }
  return count;
}

export function sample(run,t) {
  const {frames,p} = run;
  t = Math.max(0,Math.min(t,run.last.t));
  const i = Math.min(frames.length-1, Math.floor(t*1000/p.loop + 1e-7));
  const a = frames[i], b = frames[i+1];
  if (!b) return a;
  const k = clamp((t-a.t)/(b.t-a.t));
  const f = {...a,t};
  for (const key of ['x','y','ex','ey','speed','drop','spin']) f[key] += (b[key]-a[key])*k;
  for (const key of ['h','eh']) f[key] += ((b[key]-a[key]+540)%360-180)*k;
  return f;
}
