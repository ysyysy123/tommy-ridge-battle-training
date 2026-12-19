// tommy-ridge v2: combined-arms controller for battle.training (Armor, Season 3)
// Original controller. Key ideas: distance fields to every objective precomputed in
// hello() (no pathfinding cost in tick), clearance-aware routing around buildings,
// concentrated objective play, focus fire with LOS / friendly-fire / ammo discipline,
// halt-to-fire only while the gun is about to be ready, move during reload.
const FP = 65536, FULL = 4096;
let rules, map, side, W, H, passGrid, costGrid, objFields, spawnField, spawnPt, objectives0;
let memory = new Map();      // contact id -> last seen contact + tick
let unitState = new Map();   // id -> {blockedTicks, recoverUntil, recoverDir, strafeDir}

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function tileOf(v) { return Math.floor(v / FP); }
function passAt(tx, ty) { return tx >= 0 && ty >= 0 && tx < W && ty < H && passGrid[ty * W + tx] === 1; }

// Dijkstra distance field from a goal tile; cost penalises slow terrain and tiles
// hugging impassable terrain (hulls have radius, corners trap them).
function distField(gx, gy) {
  const d = new Float64Array(W * H).fill(Infinity);
  // snap goal to nearest passable tile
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
// Follow a distance field downhill; return a waypoint a few tiles ahead, but only
// as far as the straight line stays over passable tiles (no corner cutting).
function fieldWaypoint(u, field, goal) {
  let cx = tileOf(u.x), cy = tileOf(u.y);
  if (!passAt(cx, cy) || !isFinite(field[cy * W + cx])) return goal;
  let px = cx, py = cy;
  for (let step = 0; step < 6; step++) {
    let best = field[cy * W + cx], bx = cx, by = cy;
    for (let k = 0; k < 4; k++) {
      const nx = cx + [1, -1, 0, 0][k], ny = cy + [0, 0, 1, -1][k];
      if (!passAt(nx, ny)) continue;
      const v = field[ny * W + nx];
      if (v < best) { best = v; bx = nx; by = ny; }
    }
    if (bx === cx && by === cy) break;
    // check straight line from unit to candidate tile centre for impassable tiles
    const tx = bx * FP + FP / 2, ty = by * FP + FP / 2;
    const steps = Math.max(2, Math.ceil(dist(u.x, u.y, tx, ty) / (FP * 0.5)));
    let clear = true;
    for (let i = 1; i < steps; i++) {
      const sx = tileOf(u.x + (tx - u.x) * i / steps), sy = tileOf(u.y + (ty - u.y) * i / steps);
      if (!passAt(sx, sy)) { clear = false; break; }
    }
    if (!clear) break;
    px = cx; py = cy; cx = bx; cy = by;
    if (field[cy * W + cx] === 0) break;
  }
  if (cx === tileOf(u.x) && cy === tileOf(u.y)) {
    // next downhill tile not directly reachable: head for its centre anyway (slide)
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
// Is any friendly ground hull inside the firing lane to (tx,ty)?
function laneBlocked(u, tx, ty, alive) {
  const dx = tx - u.x, dy = ty - u.y, len2 = dx * dx + dy * dy;
  if (len2 === 0) return false;
  for (const f of alive) {
    if (f.id === u.id || f.kind === "drone") continue;
    const t = ((f.x - u.x) * dx + (f.y - u.y) * dy) / len2;
    if (t < 0.05 || t > 0.95) continue;
    const px = u.x + dx * t, py = u.y + dy * t;
    if (dist(f.x, f.y, px, py) < 1.8 * FP) return true;
  }
  return false;
}
const KIND_VALUE = { mbt: 0, missile: 0.1, artillery: 0.15, apc: 0.2, engineer: 0.3, scout: 0.35, drone: 1.2 };

globalThis.controller = {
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
      // clearance penalty: tiles next to impassable terrain are where hulls wedge
      let adj = 0;
      for (let k = 0; k < 4; k++) if (!passAt(x + [1, -1, 0, 0][k], y + [0, 0, 1, -1][k])) adj++;
      c += adj * 1.2;
      costGrid[i] = c;
    }
    objFields = objectives0.map(o => distField(tileOf(o.x), tileOf(o.y)));
    const sp = map.spawns[side];
    spawnPt = [sp[0] * FP + FP / 2, sp[1] * FP + FP / 2];
    spawnField = distField(sp[0], sp[1]);
    memory = new Map(); unitState = new Map();
  },
  tick(o) {
    for (const c of o.contacts) memory.set(c.id, { ...c, seen: o.tick });
    for (const [id, m] of memory) if (o.tick - m.seen > 300) memory.delete(id);
    const alive = o.units.filter(u => u.alive);
    const ground = alive.filter(u => u.kind !== "drone");
    const objs = o.objectives || [];
    const centreOpens = rules.centreOpensAt ?? 500;
    // main objective: heaviest open point we do not already hold alone;
    // before the centre opens, take the nearer flank with the main body.
    let mainIdx = -1, mainScore = -Infinity;
    objs.forEach((ob, i) => {
      const isCentre = ob.weight >= 3;
      if (isCentre && o.tick < centreOpens) return;
      let s = ob.weight * 10;
      if (ob.owner === side && ob.state === "held") s -= 6;      // already ours: deprioritise
      if (ob.owner === 1 - side) s += 4;                          // contest theirs
      if (s > mainScore) { mainScore = s; mainIdx = i; }
    });
    if (mainIdx < 0) mainIdx = 0;
    const mainGoal = objs.length ? [objs[mainIdx].x, objs[mainIdx].y] : spawnPt;
    const mainField = objFields[mainIdx];
    // secondary objective for the scout / spare unit: best other point
    let secIdx = -1, secScore = -Infinity;
    objs.forEach((ob, i) => {
      if (i === mainIdx) return;
      const isCentre = ob.weight >= 3;
      if (isCentre && o.tick < centreOpens) return;
      let s = ob.weight * 10 - (ob.owner === side && ob.state === "held" ? 6 : 0);
      if (s > secScore) { secScore = s; secIdx = i; }
    });
    // focus target: weakest valuable enemy the squad can see
    let focus = null, focusScore = Infinity;
    for (const c of o.contacts) {
      if (c.kind === "drone") continue;
      const s = c.hpFrac / FP + (KIND_VALUE[c.kind] ?? 0.3);
      if (s < focusScore) { focusScore = s; focus = c; }
    }
    const scoreLead = o.score[side] - o.score[1 - side];
    const lateGame = o.tick > (rules.maxTicks ?? 4800) - 900;
    const units = [];
    for (const u of alive) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      let st = unitState.get(u.id);
      if (!st) { st = { recoverUntil: 0, recoverDir: 1, strafeDir: (u.id % 2 ? 1 : -1) }; unitState.set(u.id, st); }
      // nearest enemy this unit can itself see (LOS for direct fire)
      let near = null, nearD = Infinity, nearSeen = null, nearSeenD = Infinity;
      for (const c of o.contacts) {
        const d = dist(u.x, u.y, c.x, c.y);
        if (d < nearD) { nearD = d; near = c; }
        if (c.seenBy && c.seenBy.includes(u.id) && d < nearSeenD) { nearSeenD = d; nearSeen = c; }
      }
      // pick this unit's target: focus if in reach, else nearest seen, else nearest
      let target = null;
      const canHit = c => c && !(u.kind === "mbt" && c.kind === "drone") && spec.gun && spec.gun.mode === "direct";
      if (canHit(focus) && dist(u.x, u.y, focus.x, focus.y) <= spec.gun.maxRange * 1.1) target = focus;
      else if (canHit(nearSeen)) target = nearSeen;
      else if (canHit(near) && nearD <= spec.gun.maxRange) target = near;
      if (!target && u.kind !== "mbt" && near && near.kind === "drone" && spec.gun?.antiAir) target = near;
      const tD = target ? dist(u.x, u.y, target.x, target.y) : Infinity;
      const targetSeenByMe = target && target.seenBy && target.seenBy.includes(u.id);
      let dodge = null;
      for (const inc of o.incoming || [])
        if (dist(u.x, u.y, inc.x, inc.y) < 4.5 * FP && inc.ticks < 30) dodge = inc;
      const hpFrac = u.hp / u.maxHp;
      const hurt = hpFrac < 0.28 && u.kind === "mbt";
      if (o.canMove) {
        if (u.blocked && o.tick >= st.recoverUntil) {
          st.recoverUntil = o.tick + 14;
          st.recoverDir = -st.recoverDir;
        }
        if (o.tick < st.recoverUntil && u.kind !== "drone") {
          order.throttle = -FP;
          order.steer = st.recoverDir * FP;
        } else if (dodge && u.kind !== "drone") {
          const away = angleTo(dodge.x, dodge.y, u.x, u.y);
          const rad = (away / FULL) * 2 * Math.PI;
          drive(order, u, [u.x + Math.cos(rad) * 9 * FP, u.y + Math.sin(rad) * 9 * FP], spec, 1);
        } else if (u.kind === "drone") {
          // spot ahead of the main body toward the main objective; keep clear of AA
          let goal = mainGoal;
          const aa = o.contacts.filter(c => ["scout", "apc", "missile"].includes(c.kind));
          let threat = null, threatD = Infinity;
          for (const c of aa) { const d = dist(u.x, u.y, c.x, c.y); if (d < threatD) { threatD = d; threat = c; } }
          if (threat && threatD < 20 * FP) {
            const away = angleTo(threat.x, threat.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            goal = [u.x + Math.cos(rad) * 12 * FP, u.y + Math.sin(rad) * 12 * FP];
          } else if (focus) {
            // hover offset from the fight so contacts stay lit
            goal = [focus.x, focus.y];
            if (dist(u.x, u.y, goal[0], goal[1]) < 14 * FP) goal = [u.x, u.y];
          }
          if (dist(u.x, u.y, goal[0], goal[1]) > 3 * FP) drive(order, u, goal, spec, 0.95);
        } else if (hurt && near && nearD < 20 * FP && !(lateGame && scoreLead < 0)) {
          // badly hurt MBT: fall back toward spawn, keep firing on the way
          drive(order, u, spawnPt, spec, 1, spawnField);
        } else if (target && tD <= spec.gun.maxRange * 1.05 && target.kind !== "drone") {
          // combat band per kind; halt only when the gun is nearly ready
          const band = u.kind === "mbt" ? [15, 25] : u.kind === "scout" ? [11, 16] : [9, 13];
          const gunReadySoon = u.reload <= 12;
          if (tD < band[0] * FP) {
            const away = angleTo(target.x, target.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            drive(order, u, [u.x + Math.cos(rad) * 9 * FP, u.y + Math.sin(rad) * 9 * FP], spec, 1);
          } else if (tD > band[1] * FP) {
            drive(order, u, [target.x, target.y], spec, 1);
          } else if (!gunReadySoon && u.kind === "mbt") {
            // strafe during reload to spoil enemy aim, stay in band
            const perp = angleTo(u.x, u.y, target.x, target.y) + st.strafeDir * (FULL / 4);
            const rad = (perp / FULL) * 2 * Math.PI;
            drive(order, u, [u.x + Math.cos(rad) * 8 * FP, u.y + Math.sin(rad) * 8 * FP], spec, 0.7);
            if (o.tick % 90 === 0) st.strafeDir = -st.strafeDir;
          }
          // else hold still: accurate fire
        } else {
          // objective play: scout takes secondary point, rest concentrate on main
          const useSec = (u.kind === "scout" || (u.kind === "apc" && ground.length > 3)) && secIdx >= 0;
          const goal = useSec ? [objs[secIdx].x, objs[secIdx].y] : mainGoal;
          const field = useSec ? objFields[secIdx] : mainField;
          const ob = useSec ? objs[secIdx] : objs[mainIdx];
          const radius = ob ? ob.radius : 6 * FP;
          if (dist(u.x, u.y, goal[0], goal[1]) > radius * 0.55) {
            drive(order, u, goal, spec, 1, field);
          } else if (memory.size && u.kind === "mbt" && !(lateGame && scoreLead > 0)) {
            // on the point with nothing in sight: push toward freshest contact nearby
            let m = null;
            for (const v of memory.values()) if (v.kind !== "drone" && (!m || v.seen > m.seen)) m = v;
            if (m && o.tick - m.seen < 160 && dist(u.x, u.y, m.x, m.y) < 34 * FP)
              drive(order, u, [m.x, m.y], spec, 0.85);
          }
        }
        // friendly separation: don't stack hulls (blocks lanes, splash, wedging)
        if (u.kind !== "drone" && order.throttle === undefined) {
          for (const f of ground) {
            if (f.id === u.id) continue;
            const d = dist(u.x, u.y, f.x, f.y);
            if (d < 3.6 * FP) {
              const away = angleTo(f.x, f.y, u.x, u.y);
              const rad = (away / FULL) * 2 * Math.PI;
              drive(order, u, [u.x + Math.cos(rad) * 6 * FP, u.y + Math.sin(rad) * 6 * FP], spec, 0.6);
              break;
            }
          }
        }
      }
      // weapons
      if (target && spec.gun && spec.gun.mode === "direct") {
        const shellSpeed = spec.gun.shellSpeed || (2.5 * FP);
        const flight = tD / shellSpeed;
        const rad = (target.heading / FULL) * 2 * Math.PI;
        const lx = Math.round(target.x + Math.cos(rad) * target.speed * flight);
        const ly = Math.round(target.y + Math.sin(rad) * target.speed * flight);
        order.aimAt = [lx, ly];
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lx, ly))) <= spec.gun.aimTolerance;
        const movingFast = Math.abs(u.speed) > spec.maxSpeed * 0.3;
        const ammoOk = u.ammo !== 0 && !(u.kind === "mbt" && u.ammo > 0 && u.ammo <= 3 && tD > 24 * FP);
        if (u.reload === 0 && ammoOk && aimed && tD <= spec.gun.maxRange &&
            targetSeenByMe && !laneBlocked(u, lx, ly, alive) &&
            !(u.kind === "mbt" && movingFast && tD > 13 * FP)) {
          order.fire = true;
        }
      } else if (spec.gun && spec.gun.mode === "lock" && focus) {
        order.target = focus.id;
        if (u.lockTicks >= (spec.gun.lockTicks ?? 40) && u.reload === 0 && u.ammo !== 0) order.fire = true;
      } else if (spec.gun && spec.gun.mode === "indirect" && focus) {
        const d = dist(u.x, u.y, focus.x, focus.y);
        if (u.reload === 0 && u.ammo !== 0 && d >= spec.gun.minRange && d <= spec.gun.maxRange) {
          const flightTicks = 40 + d / FP; // ~2s + 0.05s/tile at 20Hz
          const rad = (focus.heading / FULL) * 2 * Math.PI;
          order.fire = [Math.round(focus.x + Math.cos(rad) * focus.speed * flightTicks),
                        Math.round(focus.y + Math.sin(rad) * focus.speed * flightTicks)];
        }
      }
      units.push(order);
    }
    return { units };
  },
};
