// tommy-ridge v16: map-dependent draft (Armor s3), original controller.
// Nature (70%): 2 drone + 2 missile (the 1700+ ladder meta, 26/35 sampled
// at 1700-1899, 30/31 at >=1900). City/bridge: 3 MBT (v9 logic), where
// carriers get run down in streets/gorge. Drones orbit close (12 tiles,
// 24 vs AA scouts) to keep missile locks fed through forest; carriers
// fight at 27-32 tiles, contest the centre against non-missile caps, and
// shoot enemy spotter drones first in missile mirrors.
let impl = null;
const makeMbt = () => {
const FP = 65536, FULL = 4096;
let rules, map, side, W, H, passGrid, costGrid, objFields, spawnField, spawnPt, enemySpawnPt, objectives0;
let centreIdx = 0, flankIdx = [];
let memory = new Map();      // contact id -> last seen contact + tick
let unitState = new Map();   // id -> movement/escape bookkeeping
let seenKinds = new Set();   // enemy kinds spotted this game
let lastGroundTick = -9999, lastDroneTick = -9999;
let searchPts = [], searchFields = [];

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function tileOf(v) { return Math.floor(v / FP); }
function passAt(tx, ty) { return tx >= 0 && ty >= 0 && tx < W && ty < H && passGrid[ty * W + tx] === 1; }
function terrainAt(tx, ty) { return (tx >= 0 && ty >= 0 && tx < W && ty < H) ? map.terrain[ty * W + tx] : 6; }
function heightAt(tx, ty) { return (tx >= 0 && ty >= 0 && tx < W && ty < H) ? map.heights[ty * W + tx] : 255; }

// Dijkstra distance field from a goal tile; cost penalises slow terrain and tiles
// hugging impassable terrain (hulls have radius, corners trap them).
function distField(gx, gy, costs) {
  const d = new Float64Array(W * H).fill(Infinity);
  if (!passAt(gx, gy)) {
    let found = false;
    for (let r = 1; r < 8 && !found; r++)
      for (let dy = -r; dy <= r && !found; dy++)
        for (let dx = -r; dx <= r; dx++)
          if (passAt(gx + dx, gy + dy)) { gx += dx; gy += dy; found = true; break; }
    if (!found) return d;
  }
  const heap = [gy * W + gx]; d[gy * W + gx] = 0;
  const push = v => { heap.push(v); let i = heap.length - 1; while (i > 0) { const p = (i - 1) >> 1; if (d[heap[p]] <= d[heap[i]]) break; const t = heap[p]; heap[p] = heap[i]; heap[i] = t; i = p; } };
  const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let i = 0; for (;;) { let l = 2 * i + 1, r = l + 1, m = i; if (l < heap.length && d[heap[l]] < d[heap[m]]) m = l; if (r < heap.length && d[heap[r]] < d[heap[m]]) m = r; if (m === i) break; const t = heap[m]; heap[m] = heap[i]; heap[i] = t; i = m; } } return top; };
  while (heap.length) {
    const c = pop(), cx = c % W, cy = (c / W) | 0, cd = d[c];
    for (let k = 0; k < 4; k++) {
      const nx = cx + [1, -1, 0, 0][k], ny = cy + [0, 0, 1, -1][k];
      if (!passAt(nx, ny)) continue;
      const n = ny * W + nx, nd = cd + (costs || costGrid)[n];
      if (nd < d[n]) { d[n] = nd; push(n); }
    }
  }
  return d;
}
// Follow a distance field downhill; return a waypoint a few tiles ahead, but only
// as far as the straight line stays over passable tiles (no corner cutting).
function fieldWaypoint(u, field, goal) {
  let cx = tileOf(u.x), cy = tileOf(u.y);
  if (!passAt(cx, cy) || !isFinite(field[cy * W + cx])) return goal;
  for (let step = 0; step < 10; step++) {
    let best = field[cy * W + cx], bx = cx, by = cy;
    for (let k = 0; k < 4; k++) {
      const nx = cx + [1, -1, 0, 0][k], ny = cy + [0, 0, 1, -1][k];
      if (!passAt(nx, ny)) continue;
      const v = field[ny * W + nx];
      if (v < best) { best = v; bx = nx; by = ny; }
    }
    if (bx === cx && by === cy) break;
    const tx = bx * FP + FP / 2, ty = by * FP + FP / 2;
    const steps = Math.max(2, Math.ceil(dist(u.x, u.y, tx, ty) / (FP * 0.5)));
    let clear = true;
    for (let i = 1; i < steps; i++) {
      const sx = tileOf(u.x + (tx - u.x) * i / steps), sy = tileOf(u.y + (ty - u.y) * i / steps);
      if (!passAt(sx, sy)) { clear = false; break; }
    }
    if (!clear) break;
    cx = bx; cy = by;
    if (field[cy * W + cx] === 0) break;
  }
  if (cx === tileOf(u.x) && cy === tileOf(u.y)) {
    let best = field[cy * W + cx], bx = cx, by = cy;
    for (let k = 0; k < 4; k++) {
      const nx = cx + [1, -1, 0, 0][k], ny = cy + [0, 0, 1, -1][k];
      if (passAt(nx, ny) && field[ny * W + nx] < best) { best = field[ny * W + nx]; bx = nx; by = ny; }
    }
    return [bx * FP + FP / 2, by * FP + FP / 2];
  }
  return [cx * FP + FP / 2, cy * FP + FP / 2];
}
function drive(order, u, goal, spec, speedFrac, field) {
  const wp = (field && u.kind !== "drone") ? fieldWaypoint(u, field, goal) : goal;
  const want = angleTo(u.x, u.y, wp[0], wp[1]);
  const dd = angDiff(u.heading, want);
  order.steer = Math.max(-FP, Math.min(FP, Math.round((dd / spec.turnRate) * FP)));
  const base = speedFrac === undefined ? 1 : speedFrac;
  order.throttle = Math.round(FP * base * (Math.abs(dd) > 800 ? 0.15 : Math.abs(dd) > 400 ? 0.5 : Math.abs(dd) > 200 ? 0.8 : 1));
}
// Steer the hull to face a point without driving (front armour toward threat).
function faceToward(order, u, tx, ty, spec) {
  const dd = angDiff(u.heading, angleTo(u.x, u.y, tx, ty));
  if (Math.abs(dd) > 60) order.steer = Math.max(-FP, Math.min(FP, Math.round((dd / spec.turnRate) * FP)));
}
// Approximate direct-fire line of sight: ruin/building tiles and high ground block.
function losClear(u, tx, ty) {
  const d = dist(u.x, u.y, tx, ty);
  const steps = Math.max(2, Math.ceil(d / (FP * 0.5)));
  const h0 = heightAt(tileOf(u.x), tileOf(u.y)) + 8;
  const h1 = heightAt(tileOf(tx), tileOf(ty)) + 4;
  let forest = 0;
  for (let i = 1; i < steps; i++) {
    const px = u.x + (tx - u.x) * i / steps, py = u.y + (ty - u.y) * i / steps;
    const gx = tileOf(px), gy = tileOf(py), terr = terrainAt(gx, gy);
    if (terr === 6 || terr === 8) return false;
    if (terr === 1) { forest++; if (forest > 14) return false; }
    const lineH = h0 + (h1 - h0) * i / steps;
    if (heightAt(gx, gy) > lineH + 14) return false;
  }
  return true;
}
// Is any friendly ground hull inside the firing lane to (tx,ty)?
function laneBlocked(u, tx, ty, alive) {
  const dx = tx - u.x, dy = ty - u.y, len2 = dx * dx + dy * dy;
  if (len2 === 0) return false;
  for (const f of alive) {
    if (f.id === u.id || f.kind === "drone") continue;
    const t = ((f.x - u.x) * dx + (f.y - u.y) * dy) / len2;
    if (t < 0.05 || t > 0.95) continue;
    const px = u.x + dx * t, py = u.y + dy * t;
    if (dist(f.x, f.y, px, py) < 1.4 * FP) return true;
  }
  return false;
}
// Focus priority: kill the damage dealers first, not the cheapest hull.
const KIND_PRIORITY = { missile: 0, artillery: 0.1, mbt: 0.3, apc: 0.55, engineer: 0.7, scout: 0.7, drone: 2 };

return {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "mbt"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },
  hello(h) {
    rules = h.rules; map = h.map; side = h.side; W = map.width; H = map.height;
    objectives0 = h.objectives || [];
    passGrid = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) passGrid[i] = (rules.terrainSpeed[map.terrain[i]] ?? 0) > 0 ? 1 : 0;
    costGrid = new Float32Array(W * H);
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      const i = y * W + x;
      if (!passGrid[i]) { costGrid[i] = Infinity; continue; }
      const speed = Math.max(0.2, rules.terrainSpeed[map.terrain[i]] ?? 1);
      let c = 1 / speed;
      let adj = 0;
      for (let k = 0; k < 4; k++) if (!passAt(x + [1, -1, 0, 0][k], y + [0, 0, 1, -1][k])) adj++;
      c += adj * 0.05;
      costGrid[i] = c;
    }
    objFields = objectives0.map(o => distField(tileOf(o.x), tileOf(o.y)));
    centreIdx = 0;
    objectives0.forEach((o, i) => { if (o.weight > objectives0[centreIdx].weight) centreIdx = i; });
    flankIdx = objectives0.map((o, i) => i).filter(i => i !== centreIdx);
    const sp = map.spawns[side], esp = map.spawns[1 - side];
    spawnPt = [sp[0] * FP + FP / 2, sp[1] * FP + FP / 2];
    enemySpawnPt = [esp[0] * FP + FP / 2, esp[1] * FP + FP / 2];
    spawnField = distField(sp[0], sp[1]);
    memory = new Map(); unitState = new Map(); seenKinds = new Set();
    lastGroundTick = -9999; lastDroneTick = -9999;
    // search lanes for hunting unseen missile/artillery carriers: two points
    // flanking the enemy spawn, pulled slightly toward the centre
    {
      const cx = objectives0[centreIdx] ? objectives0[centreIdx].x : (W * FP) / 2;
      const cy = objectives0[centreIdx] ? objectives0[centreIdx].y : (H * FP) / 2;
      let ax = enemySpawnPt[0] - cx, ay = enemySpawnPt[1] - cy;
      const alen = Math.hypot(ax, ay) || 1; ax /= alen; ay /= alen;
      searchPts = [1, -1].map(sgn => [
        enemySpawnPt[0] - ax * 8 * FP + (-ay) * sgn * 15 * FP,
        enemySpawnPt[1] - ay * 8 * FP + (ax) * sgn * 15 * FP,
      ]);
      searchFields = searchPts.map(pt => distField(tileOf(pt[0]), tileOf(pt[1])));
      searchFields.push(distField(tileOf(enemySpawnPt[0]), tileOf(enemySpawnPt[1])));
      const coverCosts = new Float32Array(W * H);
      for (let i = 0; i < W * H; i++)
        coverCosts[i] = costGrid[i] === Infinity ? Infinity : costGrid[i] * (map.terrain[i] === 1 ? 0.3 : 1.6);
      searchFields = searchPts.map(pt => distField(tileOf(pt[0]), tileOf(pt[1]), coverCosts));
      searchFields.push(distField(tileOf(enemySpawnPt[0]), tileOf(enemySpawnPt[1]), coverCosts));
    }
  },
  tick(o) {
    for (const c of o.contacts) {
      if (c.kind === "drone") lastDroneTick = o.tick; else lastGroundTick = o.tick;
      const prev = memory.get(c.id);
      let vx = 0, vy = 0;
      if (prev && o.tick > prev.seen && o.tick - prev.seen <= 5) {
        vx = (c.x - prev.x) / (o.tick - prev.seen);
        vy = (c.y - prev.y) / (o.tick - prev.seen);
        if (prev.vx !== undefined) { vx = vx * 0.6 + prev.vx * 0.4; vy = vy * 0.6 + prev.vy * 0.4; }
      }
      memory.set(c.id, { ...c, seen: o.tick, vx, vy });
      seenKinds.add(c.kind);
    }
    for (const [id, m] of memory) if (o.tick - m.seen > 400) memory.delete(id);
    const alive = o.units.filter(u => u.alive);
    const ground = alive.filter(u => u.kind !== "drone");
    const objs = o.objectives || [];
    const centre = objs[centreIdx];
    const centreGoal = centre ? [centre.x, centre.y] : spawnPt;
    const centreField = objFields[centreIdx];
    const centreOurs = centre && centre.owner === side && centre.state === "held";
    const centreTheirs = centre && centre.owner === 1 - side;
    // nearer flank (for the spare scout once the centre is secure)
    let flankGoal = null, flankField = null, flankOb = null;
    for (const i of flankIdx) {
      const ob = objs[i]; if (!ob) continue;
      if (ob.owner === side && ob.state === "held") continue;
      if (!flankOb || dist(spawnPt[0], spawnPt[1], ob.x, ob.y) < dist(spawnPt[0], spawnPt[1], flankOb.x, flankOb.y)) {
        flankOb = ob; flankGoal = [ob.x, ob.y]; flankField = objFields[i];
      }
    }
    // squad focus: highest-priority contact, preferring one already hurt
    let focus = null, focusScore = Infinity;
    for (const c of o.contacts) {
      if (c.kind === "drone") continue;
      const s = (KIND_PRIORITY[c.kind] ?? 0.6) + (c.hpFrac / FP) * 0.45;
      if (s < focusScore) { focusScore = s; focus = c; }
    }
    // remembered heavy units (missile/artillery) worth hunting even when unseen
    let huntMem = null;
    for (const m of memory.values()) {
      if ((m.kind === "missile" || m.kind === "artillery") && o.tick - m.seen < 300) {
        if (!huntMem || m.seen > huntMem.seen) huntMem = m;
      }
    }
    const enemyHasKite = seenKinds.has("missile") || seenKinds.has("artillery");
    // drone spotting us while no ground hull has shown for a while => the
    // carriers are kiting unseen (missile/artillery comp); go find them
    const kiteSuspect = o.tick > 520 && o.tick - lastDroneTick < 250 && o.tick - lastGroundTick > 180;
    const scoreLead = o.score[side] - o.score[1 - side];
    const ticksLeft = (rules.maxTicks ?? 4800) - o.tick;
    const lateGame = ticksLeft < 900;
    // role assignment: scouts sorted by id -> [centre/AA scout, flank/hunter scout]
    const scouts = alive.filter(u => u.kind === "scout").sort((a, b) => a.id - b.id);
    const mbts = alive.filter(u => u.kind === "mbt").sort((a, b) => a.id - b.id);
    const units = [];
    for (const u of alive) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      let st = unitState.get(u.id);
      if (!st) { st = { escapeUntil: 0, escapeDir: 1, hist: [], lastGoal: null }; unitState.set(u.id, st); }
      const isScout = u.kind === "scout";
      const scoutRole = isScout ? scouts.indexOf(u) : -1;   // 0 centre, 1 flank/hunter
      const mbtRole = u.kind === "mbt" ? mbts.indexOf(u) : -1;
      // nearest contacts
      let near = null, nearD = Infinity, nearDrone = null, nearDroneD = Infinity;
      for (const c of o.contacts) {
        const d = dist(u.x, u.y, c.x, c.y);
        if (c.kind === "drone") { if (d < nearDroneD) { nearDroneD = d; nearDrone = c; } continue; }
        if (d < nearD) { nearD = d; near = c; }
      }
      // target selection
      let target = null;
      const gun = spec.gun;
      const canHit = c => c && gun && gun.mode === "direct" && !(u.kind === "mbt" && c.kind === "drone");
      if (isScout && nearDrone && nearDroneD <= gun.maxRange * 1.15) target = nearDrone;      // AA first
      else if (gun && gun.mode === "direct") {
        // best hittable contact for THIS hull: priority, hp, range, LOS;
        // squad focus gets a bonus so fire still concentrates
        let bestS = Infinity;
        for (const c of o.contacts) {
          if (!canHit(c)) continue;
          const d = dist(u.x, u.y, c.x, c.y);
          if (d > gun.maxRange * 1.12) continue;
          let sc = (KIND_PRIORITY[c.kind] ?? 0.6) * 1.6 + (c.hpFrac / FP) * 0.7 + (d / FP) * 0.012;
          if (focus && c.id === focus.id) sc -= 0.35;
          if (d > gun.maxRange) sc += 0.8;
          else if (!losClear(u, c.x, c.y)) sc += 0.9;
          if (sc < bestS) { bestS = sc; target = c; }
        }
        if (!target && isScout && nearDrone) target = nearDrone;
      }
      const tD = target ? dist(u.x, u.y, target.x, target.y) : Infinity;
      let dodge = null;
      for (const inc of o.incoming || [])
        if (dist(u.x, u.y, inc.x, inc.y) < 4.5 * FP && inc.ticks < 30) dodge = inc;
      const hpFrac = u.hp / u.maxHp;
      // anti-wedge bookkeeping: commanded to move but going nowhere
      st.hist.push([o.tick, u.x, u.y]);
      while (st.hist.length && o.tick - st.hist[0][0] > 50) st.hist.shift();
      const stuck = st.hist.length > 40 && st.wantMove &&
        dist(u.x, u.y, st.hist[0][1], st.hist[0][2]) < 0.35 * FP;
      if (stuck && o.tick >= st.escapeUntil) { st.escapeUntil = o.tick + 26; st.escapeDir = -st.escapeDir; st.hist = []; }
      st.wantMove = false;
      if (o.canMove) {
        if (o.tick < st.escapeUntil && u.kind !== "drone") {
          // back out and turn toward open ground
          order.throttle = -FP;
          order.steer = st.escapeDir * FP;
          st.wantMove = true;
        } else if (dodge && u.kind !== "drone") {
          const away = angleTo(dodge.x, dodge.y, u.x, u.y);
          const rad = (away / FULL) * 2 * Math.PI;
          drive(order, u, [u.x + Math.cos(rad) * 9 * FP, u.y + Math.sin(rad) * 9 * FP], spec, 1);
          st.wantMove = true;
        } else if (u.kind === "drone") {
          let goal = centreGoal;
          const aa = o.contacts.filter(c => ["scout", "apc", "missile"].includes(c.kind));
          let threat = null, threatD = Infinity;
          for (const c of aa) { const d = dist(u.x, u.y, c.x, c.y); if (d < threatD) { threatD = d; threat = c; } }
          if (threat && threatD < 20 * FP) {
            const away = angleTo(threat.x, threat.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            goal = [u.x + Math.cos(rad) * 12 * FP, u.y + Math.sin(rad) * 12 * FP];
          } else if (focus) goal = [focus.x, focus.y];
          if (dist(u.x, u.y, goal[0], goal[1]) > 3 * FP) { drive(order, u, goal, spec, 0.95); st.wantMove = true; }
        } else if (u.kind === "missile") {
          // kite at lock range: retreat from anything closing, else shadow the focus
          const anchor = focus || huntMem;
          if (near && nearD < 19 * FP) {
            const away = angleTo(near.x, near.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            drive(order, u, [u.x + Math.cos(rad) * 12 * FP, u.y + Math.sin(rad) * 12 * FP], spec, 1);
            st.wantMove = true;
          } else if (anchor && dist(u.x, u.y, anchor.x, anchor.y) > 34 * FP) {
            drive(order, u, [anchor.x, anchor.y], spec, 0.9);
            st.wantMove = true;
          } else if (anchor) {
            faceToward(order, u, anchor.x, anchor.y, spec);
          } else {
            drive(order, u, centreGoal, spec, 0.8, centreField);
            st.wantMove = true;
          }
        } else if (isScout && scoutRole === 1 && (huntMem || (enemyHasKite && nearDrone))) {
          // hunter scout: kill the spotter, then close inside missile/artillery min range
          const prey = (nearDrone && nearDroneD < 26 * FP) ? nearDrone : huntMem;
          if (prey) {
            const pd = dist(u.x, u.y, prey.x, prey.y);
            if (prey.kind === "drone") {
              if (pd > 9 * FP) { drive(order, u, [prey.x, prey.y], spec, 1); st.wantMove = true; }
              else faceToward(order, u, prey.x, prey.y, spec);
            } else if (pd > 5 * FP) { drive(order, u, [prey.x, prey.y], spec, 1); st.wantMove = true; }
            else faceToward(order, u, prey.x, prey.y, spec);
          }
        } else if (target && tD <= gun.maxRange * 1.05 && target.kind !== "drone" &&
                   !(u.kind === "mbt" && target.kind === "scout" && centre && !centreOurs && o.tick < 750 &&
                     dist(u.x, u.y, centreGoal[0], centreGoal[1]) > centre.radius * 0.9)) {
          // combat: keep a band, halt to fire, hull toward the threat
          const band = u.kind === "mbt" ? [(target.kind === "scout" || target.kind === "missile" || target.kind === "artillery") ? 0 : 10, (target.kind === "missile" || target.kind === "artillery") ? 11 : 20] : isScout ? [10, 16] : [8, 12];
          const gunReadySoon = u.reload <= 14;
          if (tD < band[0] * FP && !(centre && dist(u.x, u.y, centreGoal[0], centreGoal[1]) <= centre.radius * 1.7 && !centreOurs)) {
            const away = angleTo(target.x, target.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            const gx = u.x + Math.cos(rad) * 9 * FP, gy = u.y + Math.sin(rad) * 9 * FP;
            if (passAt(tileOf(gx), tileOf(gy))) { drive(order, u, [gx, gy], spec, 1); st.wantMove = true; }
            else faceToward(order, u, target.x, target.y, spec);
          } else if (tD > band[1] * FP) {
            drive(order, u, [target.x, target.y], spec, 1);
            st.wantMove = true;
          } else if (!gunReadySoon && isScout) {
            // scout kites in a shallow arc while reloading (fast hull, cheap armour)
            const perp = angleTo(u.x, u.y, target.x, target.y) + (u.id % 2 ? 1 : -1) * (FULL / 5);
            const rad = (perp / FULL) * 2 * Math.PI;
            const gx = u.x + Math.cos(rad) * 7 * FP, gy = u.y + Math.sin(rad) * 7 * FP;
            if (passAt(tileOf(gx), tileOf(gy))) { drive(order, u, [gx, gy], spec, 0.75); st.wantMove = true; }
            else faceToward(order, u, target.x, target.y, spec);
          } else if (u.reload > 8) {
            faceToward(order, u, target.x, target.y, spec);
            // reload kite: back up slowly, front armour to the threat,
            // instead of sitting still as a target (not off the centre)
            if (u.kind === "mbt" && u.reload > 26 && target.kind === "mbt" &&
                !(centre && centreOurs && dist(u.x, u.y, centreGoal[0], centreGoal[1]) <= centre.radius * 1.15)) {
              const bx = u.x - Math.cos((u.heading / FULL) * 2 * Math.PI) * 4 * FP;
              const by = u.y - Math.sin((u.heading / FULL) * 2 * Math.PI) * 4 * FP;
              if (passAt(tileOf(bx), tileOf(by))) { order.throttle = -Math.round(FP * 0.55); st.wantMove = true; }
            }
          }
        } else {
          // objective play
          let goal = centreGoal, field = centreField, ob = centre;
          if (u.kind === "mbt" && huntMem && mbtRole < 2 && o.tick > 500) {
            // run down the missile/artillery carrier instead of sitting under its lock
            goal = [huntMem.x, huntMem.y]; field = null; ob = null;
          }
          else if (u.kind === "mbt" && (kiteSuspect || (enemyHasKite && !focus && o.tick > 520))) {
            // carriers unseen: sweep two lanes toward the enemy spawn while
            // the third MBT holds the centre (drones cannot contest it)
            const lane = mbtRole % 2;
            if (st.sweepStage === undefined) st.sweepStage = 0;
            const stages = mbtRole === 2 ? [[enemySpawnPt, searchFields[2]],[searchPts[0], searchFields[0]],[searchPts[1], searchFields[1]],[enemySpawnPt, searchFields[2]]] : [[searchPts[lane], searchFields[lane]],
                            [enemySpawnPt, searchFields[2]],
                            [searchPts[1 - lane], searchFields[1 - lane]],
                            [enemySpawnPt, searchFields[2]]];
            let stage = stages[Math.min(st.sweepStage, stages.length - 1)];
            if (dist(u.x, u.y, stage[0][0], stage[0][1]) < 8 * FP) {
              st.sweepStage = (st.sweepStage + 1) % stages.length;
              stage = stages[st.sweepStage];
            }
            goal = stage[0]; field = stage[1]; ob = null;
          }
          if (isScout && scoutRole === 1 && centreOurs && flankGoal && !enemyHasKite && o.tick > 650) {
            goal = flankGoal; field = flankField; ob = flankOb;      // spare scout takes a flank
          } else if (isScout && scoutRole === 0 && centreOurs && !near && o.tick > 650) {
            // centre scout screens toward the enemy side, staying in support range
            const gx = centreGoal[0] + (enemySpawnPt[0] - centreGoal[0]) * 0.22;
            const gy = centreGoal[1] + (enemySpawnPt[1] - centreGoal[1]) * 0.22;
            goal = [gx, gy]; field = null; ob = null;
          }
          // slot offsets so hulls don't stack on the point
          let gx = goal[0], gy = goal[1];
          if (ob && ob === centre) {
            const dx = spawnPt[0] - centreGoal[0], dy = spawnPt[1] - centreGoal[1];
            const len = Math.hypot(dx, dy) || 1;
            const back = u.kind === "mbt" ? 2.2 : 0.5;
            const lat = u.kind === "mbt" ? [-3.6, 0, 3.6][mbtRole] ?? 0 : (scoutRole === 0 ? -2.2 : 2.2);
            gx += (dx / len) * back * FP + (-dy / len) * lat * FP;
            gy += (dy / len) * back * FP + (dx / len) * lat * FP;
          }
          const arriveR = ob ? ob.radius * 0.5 : 3 * FP;
          if (dist(u.x, u.y, gx, gy) > arriveR) {
            drive(order, u, [gx, gy], spec, 1, field);
            st.wantMove = true;
          } else if (focus) {
            faceToward(order, u, focus.x, focus.y, spec);
          } else {
            faceToward(order, u, enemySpawnPt[0], enemySpawnPt[1], spec);
          }
          // wounded MBT on a held centre stays (presence denies 4 pts/tick);
          // only fall back when the centre is lost and hp is critical
          if (u.kind === "mbt" && hpFrac < 0.16 && centreTheirs && !(lateGame && scoreLead < 0)) {
            drive(order, u, spawnPt, spec, 1, spawnField);
            st.wantMove = true;
          }
        }
        // friendly separation: always, not just when idle
        if (u.kind !== "drone" && o.tick >= st.escapeUntil) {
          for (const f of ground) {
            if (f.id === u.id) continue;
            const d = dist(u.x, u.y, f.x, f.y);
            if (d < 3.2 * FP) {
              const away = angleTo(f.x, f.y, u.x, u.y);
              const rad = (away / FULL) * 2 * Math.PI;
              const gx = u.x + Math.cos(rad) * 6 * FP, gy = u.y + Math.sin(rad) * 6 * FP;
              if (passAt(tileOf(gx), tileOf(gy)) && (order.throttle === undefined || Math.abs(u.speed) < spec.maxSpeed * 0.25)) {
                drive(order, u, [gx, gy], spec, 0.65);
                st.wantMove = true;
              }
              break;
            }
          }
        }
      }
      // weapons
      if (u.kind === "missile" && gun) {
        if (focus) {
          order.target = focus.id;
          const fd = dist(u.x, u.y, focus.x, focus.y);
          if (u.lockTicks >= (gun.lockTicks ?? 50) && u.reload === 0 && u.ammo !== 0 &&
              fd >= (gun.minRange ?? 0) && fd <= gun.maxRange) order.fire = true;
        }
      } else if (target && gun && gun.mode === "direct") {
        const shellSpeed = gun.shellSpeed || (2.5 * FP);
        const flight = tD / shellSpeed;
        const mem = memory.get(target.id);
        let tvx, tvy;
        if (mem && mem.vx !== undefined && (mem.vx || mem.vy)) { tvx = mem.vx; tvy = mem.vy; }
        else { const rad = (target.heading / FULL) * 2 * Math.PI; tvx = Math.cos(rad) * target.speed; tvy = Math.sin(rad) * target.speed; }
        const lx = Math.round(target.x + tvx * flight);
        const ly = Math.round(target.y + tvy * flight);
        order.aimAt = [lx, ly];
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lx, ly))) <= gun.aimTolerance;
        const slowEnough = Math.abs(u.speed) <= spec.maxSpeed * (u.kind === "mbt" ? ((target.kind === "missile" || target.kind === "artillery") ? 0.7 : 0.4) : 0.55);
        const ammoOk = u.ammo !== 0 && !(u.kind === "mbt" && u.ammo > 0 && u.ammo <= 3 && tD > 22 * FP);
        // don't waste MBT shells on scouts at long range unless it kills
        const worthIt = !(u.kind === "mbt" && target.kind === "scout" && tD > 14 * FP && target.hpFrac > FP * 0.35 && Math.abs(target.speed) > 6000);
        if (u.reload === 0 && ammoOk && aimed && slowEnough && worthIt &&
            tD <= gun.maxRange && losClear(u, lx, ly) && !laneBlocked(u, lx, ly, alive)) {
          order.fire = true;
        }
      } else if (gun && gun.mode === "lock" && focus) {
        order.target = focus.id;
        if (u.lockTicks >= (gun.lockTicks ?? 40) && u.reload === 0 && u.ammo !== 0) order.fire = true;
      } else if (gun && gun.mode === "indirect" && focus) {
        const d = dist(u.x, u.y, focus.x, focus.y);
        if (u.reload === 0 && u.ammo !== 0 && d >= gun.minRange && d <= gun.maxRange) {
          const flightTicks = 40 + d / FP;
          const rad = (focus.heading / FULL) * 2 * Math.PI;
          order.fire = [Math.round(focus.x + Math.cos(rad) * focus.speed * flightTicks),
                        Math.round(focus.y + Math.sin(rad) * focus.speed * flightTicks)];
        }
      } else if (focus && gun && gun.mode === "direct") {
        // pre-aim turret at the focus even out of range
        order.aimAt = [focus.x, focus.y];
      }
      units.push(order);
    }
    return { units };
  },
};

};
const makeMissile = () => {
const FP = 65536, FULL = 4096;
let rules, map, side, W, H, passGrid, costGrid, objFields, spawnField, spawnPt, enemySpawnPt, objectives0;
let centreIdx = 0, flankIdx = [], enemySpawnField = null, urban = false;
let memory = new Map(), unitState = new Map(), seenKinds = new Set();
let inFlight = [];
let focusId = 0;

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function tileOf(v) { return Math.floor(v / FP); }
function passAt(tx, ty) { return tx >= 0 && ty >= 0 && tx < W && ty < H && passGrid[ty * W + tx] === 1; }
function clampPt(x, y) {
  x = Math.max(2 * FP, Math.min((W - 2) * FP, x));
  y = Math.max(2 * FP, Math.min((H - 2) * FP, y));
  if (passAt(tileOf(x), tileOf(y))) return [x, y];
  for (let r = 1; r < 10; r++)
    for (let dy = -r; dy <= r; dy++)
      for (let dx = -r; dx <= r; dx++)
        if (passAt(tileOf(x) + dx, tileOf(y) + dy)) return [x + dx * FP, y + dy * FP];
  return [x, y];
}
function distField(gx, gy) {
  const d = new Float64Array(W * H).fill(Infinity);
  if (!passAt(gx, gy)) {
    let found = false;
    for (let r = 1; r < 8 && !found; r++)
      for (let dy = -r; dy <= r && !found; dy++)
        for (let dx = -r; dx <= r; dx++)
          if (passAt(gx + dx, gy + dy)) { gx += dx; gy += dy; found = true; break; }
    if (!found) return d;
  }
  const heap = [gy * W + gx]; d[gy * W + gx] = 0;
  const push = v => { heap.push(v); let i = heap.length - 1; while (i > 0) { const p = (i - 1) >> 1; if (d[heap[p]] <= d[heap[i]]) break; const t = heap[p]; heap[p] = heap[i]; heap[i] = t; i = p; } };
  const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let i = 0; for (;;) { let l = 2 * i + 1, r = l + 1, m = i; if (l < heap.length && d[heap[l]] < d[heap[m]]) m = l; if (r < heap.length && d[heap[r]] < d[heap[m]]) m = r; if (m === i) break; const t = heap[m]; heap[m] = heap[i]; heap[i] = t; i = m; } } return top; };
  while (heap.length) {
    const c = pop(), cx = c % W, cy = (c / W) | 0, cd = d[c];
    for (let k = 0; k < 4; k++) {
      const nx = cx + [1, -1, 0, 0][k], ny = cy + [0, 0, 1, -1][k];
      if (!passAt(nx, ny)) continue;
      const n = ny * W + nx, nd = cd + costGrid[n];
      if (nd < d[n]) { d[n] = nd; push(n); }
    }
  }
  return d;
}
function fieldWaypoint(u, field, goal) {
  let cx = tileOf(u.x), cy = tileOf(u.y);
  if (!passAt(cx, cy) || !isFinite(field[cy * W + cx])) return goal;
  for (let step = 0; step < 10; step++) {
    let best = field[cy * W + cx], bx = cx, by = cy;
    for (let k = 0; k < 4; k++) {
      const nx = cx + [1, -1, 0, 0][k], ny = cy + [0, 0, 1, -1][k];
      if (!passAt(nx, ny)) continue;
      const v = field[ny * W + nx];
      if (v < best) { best = v; bx = nx; by = ny; }
    }
    if (bx === cx && by === cy) break;
    const tx = bx * FP + FP / 2, ty = by * FP + FP / 2;
    const steps = Math.max(2, Math.ceil(dist(u.x, u.y, tx, ty) / (FP * 0.5)));
    let clear = true;
    for (let i = 1; i < steps; i++) {
      if (!passAt(tileOf(u.x + (tx - u.x) * i / steps), tileOf(u.y + (ty - u.y) * i / steps))) { clear = false; break; }
    }
    if (!clear) break;
    cx = bx; cy = by;
    if (field[cy * W + cx] === 0) break;
  }
  if (cx === tileOf(u.x) && cy === tileOf(u.y)) {
    let best = field[cy * W + cx], bx = cx, by = cy;
    for (let k = 0; k < 4; k++) {
      const nx = cx + [1, -1, 0, 0][k], ny = cy + [0, 0, 1, -1][k];
      if (passAt(nx, ny) && field[ny * W + nx] < best) { best = field[ny * W + nx]; bx = nx; by = ny; }
    }
    return [bx * FP + FP / 2, by * FP + FP / 2];
  }
  return [cx * FP + FP / 2, cy * FP + FP / 2];
}
function drive(order, u, goal, spec, speedFrac, field) {
  const wp = (field && u.kind !== "drone") ? fieldWaypoint(u, field, goal) : goal;
  const want = angleTo(u.x, u.y, wp[0], wp[1]);
  const dd = ((want - u.heading) & (FULL - 1));
  const signed = dd > FULL / 2 ? dd - FULL : dd;
  order.steer = Math.max(-FP, Math.min(FP, Math.round((signed / spec.turnRate) * FP)));
  const base = speedFrac === undefined ? 1 : speedFrac;
  order.throttle = Math.round(FP * base * (Math.abs(signed) > 800 ? 0.15 : Math.abs(signed) > 400 ? 0.5 : Math.abs(signed) > 200 ? 0.8 : 1));
}
const PRIO = { missile: 0, artillery: 0.1, scout: 0.05, mbt: 0.55, apc: 0.7, engineer: 0.8, drone: 0.2 };
const estDmg = kind => kind === "drone" ? 140 : kind === "mbt" ? 55 : 63;

return {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["drone", "drone", "missile", "missile"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },
  hello(h) {
    rules = h.rules; map = h.map; side = h.side; W = map.width; H = map.height;
    urban = map.family === "city" || map.family === "bridge";
    objectives0 = h.objectives || [];
    passGrid = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) passGrid[i] = (rules.terrainSpeed[map.terrain[i]] ?? 0) > 0 ? 1 : 0;
    costGrid = new Float32Array(W * H);
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      const i = y * W + x;
      if (!passGrid[i]) { costGrid[i] = Infinity; continue; }
      const speed = Math.max(0.2, rules.terrainSpeed[map.terrain[i]] ?? 1);
      let c = 1 / speed, adj = 0;
      for (let k = 0; k < 4; k++) if (!passAt(x + [1, -1, 0, 0][k], y + [0, 0, 1, -1][k])) adj++;
      costGrid[i] = c + adj * 0.05;
    }
    objFields = objectives0.map(o => distField(tileOf(o.x), tileOf(o.y)));
    centreIdx = 0;
    objectives0.forEach((o, i) => { if (o.weight > objectives0[centreIdx].weight) centreIdx = i; });
    flankIdx = objectives0.map((o, i) => i).filter(i => i !== centreIdx);
    const sp = map.spawns[side], esp = map.spawns[1 - side];
    spawnPt = [sp[0] * FP + FP / 2, sp[1] * FP + FP / 2];
    enemySpawnPt = [esp[0] * FP + FP / 2, esp[1] * FP + FP / 2];
    spawnField = distField(sp[0], sp[1]);
    enemySpawnField = distField(esp[0], esp[1]);
    memory = new Map(); unitState = new Map(); seenKinds = new Set();
    inFlight = []; focusId = 0;
  },
  tick(o) {
    for (const c of o.contacts) {
      const prev = memory.get(c.id);
      let vx = 0, vy = 0;
      if (prev && o.tick > prev.seen && o.tick - prev.seen <= 5) {
        vx = (c.x - prev.x) / (o.tick - prev.seen);
        vy = (c.y - prev.y) / (o.tick - prev.seen);
        if (prev.vx !== undefined) { vx = vx * 0.6 + prev.vx * 0.4; vy = vy * 0.6 + prev.vy * 0.4; }
      }
      memory.set(c.id, { ...c, seen: o.tick, vx, vy });
      seenKinds.add(c.kind);
    }
    for (const [id, m] of memory) if (o.tick - m.seen > 600) memory.delete(id);
    inFlight = inFlight.filter(f => f.untilTick > o.tick);
    const alive = o.units.filter(u => u.alive);
    const carriers = alive.filter(u => u.kind === "missile").sort((a, b) => a.id - b.id);
    const drones = alive.filter(u => u.kind === "drone").sort((a, b) => a.id - b.id);
    const objs = o.objectives || [];
    const centre = objs[centreIdx];
    const centreGoal = centre ? [centre.x, centre.y] : spawnPt;
    const scoreLead = o.score[side] - o.score[1 - side];
    const ticksLeft = (rules.maxTicks ?? 4800) - o.tick;
    const totalWeight = objs.reduce((s, x) => s + x.weight, 0);
    const ammoTotal = carriers.reduce((s, u) => s + Math.max(0, u.ammo), 0);
    const foes = [];
    for (const m of memory.values()) if (o.tick - m.seen <= 300) foes.push(m);
    const foeGround = foes.filter(f => f.kind !== "drone");
    const seenNow = new Set(o.contacts.map(c => c.id));
    let focus = null, focusScore = Infinity;
    for (const c of o.contacts) {
      const hp = (c.hpFrac / FP) * (rules.units[c.kind]?.hp ?? 100);
      const inbound = inFlight.filter(f => f.targetId === c.id).reduce((s, f) => s + f.dmg, 0);
      if (inbound >= hp) continue;
      let s = (PRIO[c.kind] ?? 0.6) * 2 + (c.hpFrac / FP) * 0.8;
      if (c.id === focusId) s -= 0.5;
      if (centre && c.kind !== "drone" && dist(c.x, c.y, centreGoal[0], centreGoal[1]) <= centre.radius * 1.2) s -= 0.7;
      if (c.kind === "drone" && foeGround.length && !seenKinds.has("missile")) s += 3;
      if (s < focusScore) { focusScore = s; focus = c; }
    }
    if (focus) focusId = focus.id;
    let second = null, secondScore = Infinity;
    for (const c of o.contacts) {
      if (focus && c.id === focus.id) continue;
      const hp = (c.hpFrac / FP) * (rules.units[c.kind]?.hp ?? 100);
      const inbound = inFlight.filter(f => f.targetId === c.id).reduce((s, f) => s + f.dmg, 0);
      if (inbound >= hp) continue;
      const s = (PRIO[c.kind] ?? 0.6) * 2 + (c.hpFrac / FP) * 0.8;
      if (s < secondScore) { secondScore = s; second = c; }
    }
    const enemyCentroid = foeGround.length
      ? [foeGround.reduce((s, f) => s + f.x, 0) / foeGround.length, foeGround.reduce((s, f) => s + f.y, 0) / foeGround.length]
      : enemySpawnPt;
    const units = [];
    for (const u of alive) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      let st = unitState.get(u.id);
      if (!st) { st = { escapeUntil: 0, escapeDir: 1, hist: [], wantMove: false }; unitState.set(u.id, st); }
      st.hist.push([o.tick, u.x, u.y]);
      while (st.hist.length && o.tick - st.hist[0][0] > 50) st.hist.shift();
      const stuck = st.hist.length > 40 && st.wantMove && dist(u.x, u.y, st.hist[0][1], st.hist[0][2]) < 0.35 * FP;
      if (stuck && o.tick >= st.escapeUntil) { st.escapeUntil = o.tick + 26; st.escapeDir = -st.escapeDir; st.hist = []; }
      st.wantMove = false;
      let dodge = null;
      for (const inc of o.incoming || [])
        if (dist(u.x, u.y, inc.x, inc.y) < 4.5 * FP && inc.ticks < 30) dodge = inc;
      if (o.canMove) {
        if (o.tick < st.escapeUntil && u.kind !== "drone") {
          order.throttle = -FP; order.steer = st.escapeDir * FP; st.wantMove = true;
        } else if (dodge && u.kind !== "drone") {
          const rad = (angleTo(dodge.x, dodge.y, u.x, u.y) / FULL) * 2 * Math.PI;
          drive(order, u, clampPt(u.x + Math.cos(rad) * 9 * FP, u.y + Math.sin(rad) * 9 * FP), spec, 1);
          st.wantMove = true;
        } else if (u.kind === "drone") {
          const role = drones.indexOf(u);
          let anchor = enemyCentroid;
          if (!foeGround.length) {
            anchor = [centreGoal[0] + (enemySpawnPt[0] - centreGoal[0]) * 0.35,
                      centreGoal[1] + (enemySpawnPt[1] - centreGoal[1]) * 0.35];
          }
          const baseAng = Math.atan2(spawnPt[1] - anchor[1], spawnPt[0] - anchor[0]);
          const ang = baseAng + (role === 0 ? -0.55 : 0.55) + Math.sin(o.tick / 240 + role * 2.1) * 0.25;
          const orbitR = (seenKinds.has("scout") || seenKinds.has("apc")) ? 24 : 12;
          let gx = anchor[0] + Math.cos(ang) * orbitR * FP;
          let gy = anchor[1] + Math.sin(ang) * orbitR * FP;
          let threat = null, threatD = Infinity;
          for (const c of o.contacts) {
            if (!["scout", "apc", "missile", "engineer"].includes(c.kind)) continue;
            const d = dist(u.x, u.y, c.x, c.y);
            if (d < threatD) { threatD = d; threat = c; }
          }
          if (threat && threatD < 21 * FP) {
            const rad = (angleTo(threat.x, threat.y, u.x, u.y) / FULL) * 2 * Math.PI;
            gx = u.x + Math.cos(rad) * 14 * FP; gy = u.y + Math.sin(rad) * 14 * FP;
          }
          gx = Math.max(2 * FP, Math.min((W - 2) * FP, gx));
          gy = Math.max(2 * FP, Math.min((H - 2) * FP, gy));
          if (dist(u.x, u.y, gx, gy) > 2.5 * FP) { drive(order, u, [gx, gy], spec, 1); st.wantMove = true; }
        } else if (u.kind === "missile") {
          const role = carriers.indexOf(u);
          const myTarget = (role === 1 && focus && second &&
            inFlight.some(f => f.targetId === focus.id) &&
            (focus.hpFrac / FP) * (rules.units[focus.kind]?.hp ?? 100) <= estDmg(focus.kind) + 5)
            ? second : focus;
          let near = null, nearD = Infinity;
          for (const f of foeGround) {
            const d = dist(u.x, u.y, f.x, f.y);
            if (d < nearD) { nearD = d; near = f; }
          }
          const leadSafe = scoreLead > ticksLeft * totalWeight * 0.9 && o.tick > 1200;
          const needResupply = u.ammo === 0 && ammoTotal <= 1 && foeGround.length > 0 && !leadSafe;
          const enemyOnCentre = centre && foeGround.some(f => dist(f.x, f.y, centreGoal[0], centreGoal[1]) <= centre.radius * 1.1);
          const enemyNearCentre = foeGround.some(f => dist(f.x, f.y, centreGoal[0], centreGoal[1]) < 26 * FP);
          const enemyMbtsNearCentre = centre ? foeGround.filter(f => f.kind === "mbt" && dist(f.x, f.y, centreGoal[0], centreGoal[1]) < 30 * FP).length : 0;
          const contestCentre = centre && enemyOnCentre && o.tick > 600 && role === 0 && u.hp > 45 && !seenKinds.has("missile");
          const capCentre = centre && o.tick > 430 && role === 0 && (contestCentre || !foeGround.some(f => dist(f.x, f.y, centreGoal[0], centreGoal[1]) < 34 * FP));
          if (leadSafe) {
            if (dist(u.x, u.y, spawnPt[0], spawnPt[1]) > 6 * FP) { drive(order, u, spawnPt, spec, 1, spawnField); st.wantMove = true; }
          } else if (needResupply) {
            if (dist(u.x, u.y, spawnPt[0], spawnPt[1]) > 2.2 * FP) { drive(order, u, spawnPt, spec, 1, spawnField); st.wantMove = true; }
          } else if (near && nearD < (capCentre && centre && dist(u.x, u.y, centreGoal[0], centreGoal[1]) <= centre.radius * 1.3 ? 21 : 30) * FP) {
            const away = Math.atan2(u.y - near.y, u.x - near.x);
            const home = Math.atan2(spawnPt[1] - u.y, spawnPt[0] - u.x);
            let dh = home - away;
            while (dh > Math.PI) dh -= 2 * Math.PI;
            while (dh < -Math.PI) dh += 2 * Math.PI;
            const a = away + dh * 0.35 + (role === 0 ? -0.3 : 0.3);
            drive(order, u, clampPt(u.x + Math.cos(a) * 16 * FP, u.y + Math.sin(a) * 16 * FP), spec, 1, urban ? spawnField : null);
            st.wantMove = true;
          } else if (capCentre) {
            const dx = spawnPt[0] - centreGoal[0], dy = spawnPt[1] - centreGoal[1];
            const len = Math.hypot(dx, dy) || 1;
            const gx = centreGoal[0] + (dx / len) * 2 * FP + (-dy / len) * (role === 0 ? -3.5 : 3.5) * FP;
            const gy = centreGoal[1] + (dy / len) * 2 * FP + (dx / len) * (role === 0 ? -3.5 : 3.5) * FP;
            if (dist(u.x, u.y, gx, gy) > 2.2 * FP) {
              drive(order, u, clampPt(gx, gy), spec, 1, objFields[centreIdx]); st.wantMove = true;
            }
          } else if (myTarget) {
            const td = dist(u.x, u.y, myTarget.x, myTarget.y);
            if (td > 32 * FP) {
              const a = Math.atan2(u.y - myTarget.y, u.x - myTarget.x) + (role === 0 ? -0.35 : 0.35);
              drive(order, u, clampPt(myTarget.x + Math.cos(a) * 29 * FP, myTarget.y + Math.sin(a) * 29 * FP), spec, 1, urban ? enemySpawnField : null);
              st.wantMove = true;
            } else if (td < 27 * FP) {
              const a = Math.atan2(u.y - myTarget.y, u.x - myTarget.x);
              drive(order, u, clampPt(u.x + Math.cos(a) * 14 * FP, u.y + Math.sin(a) * 14 * FP), spec, 1, urban ? spawnField : null);
              st.wantMove = true;
            }
          } else {
            const dx = spawnPt[0] - centreGoal[0], dy = spawnPt[1] - centreGoal[1];
            const len = Math.hypot(dx, dy) || 1;
            const gx = centreGoal[0] + (dx / len) * 16 * FP + (-dy / len) * (role === 0 ? -9 : 9) * FP;
            const gy = centreGoal[1] + (dy / len) * 16 * FP + (dx / len) * (role === 0 ? -9 : 9) * FP;
            if (dist(u.x, u.y, gx, gy) > 3 * FP) { drive(order, u, clampPt(gx, gy), spec, 1, objFields[centreIdx]); st.wantMove = true; }
          }
          const gun = spec.gun;
          const tgt = myTarget;
          if (tgt && seenNow.has(tgt.id)) {
            order.target = tgt.id;
            const td = dist(u.x, u.y, tgt.x, tgt.y);
            const hp = (tgt.hpFrac / FP) * (rules.units[tgt.kind]?.hp ?? 100);
            const inbound = inFlight.filter(f => f.targetId === tgt.id).reduce((s, f) => s + f.dmg, 0);
            if (u.lockTicks >= (gun.lockTicks ?? 50) && u.reload === 0 && u.ammo > 0 &&
                td >= (gun.minRange ?? 0) + FP && td <= gun.maxRange - FP * 0.5 && inbound < hp) {
              order.fire = true;
              inFlight.push({ targetId: tgt.id, untilTick: o.tick + Math.ceil(td / FP / 1.4) + 6, dmg: estDmg(tgt.kind) });
            }
          }
        } else {
          if (dist(u.x, u.y, centreGoal[0], centreGoal[1]) > 4 * FP) {
            drive(order, u, centreGoal, spec, 1, objFields[centreIdx]); st.wantMove = true;
          }
        }
      }
      units.push(order);
    }
    return { units };
  },
};

};

globalThis.controller = {
  draft(h) { impl = (h.map && h.map.family === "nature") ? makeMissile() : makeMbt(); return impl.draft(h); },
  hello(h) { if (!impl) impl = (h.map && h.map.family === "nature") ? makeMissile() : makeMbt(); impl.hello(h); },
  tick(o) { return impl.tick(o); },
};
