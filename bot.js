// tommy-ridge: combined-arms controller for battle.training (Armor, Season 3)
// Draft: 2 MBT + drone spotter + scout. BFS pathfinding over passable terrain,
// focus fire on the weakest visible enemy, contact memory, objective split,
// halt-to-fire for MBTs, artillery dodge, retreat when badly hurt.
const FP = 65536, FULL = 4096;
let rules, map, side, hill, W, H, passGrid, pathCache;
let memory = new Map(); // contact id -> {x,y,kind,hpFrac,heading,speed,seen}
let assignments = new Map();

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function tilePass(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passGrid[ty * W + tx] === 1;
}
// BFS from goal tile over passable tiles; returns dist field (cached per goal tile)
function distField(gx, gy) {
  const key = gy * W + gx;
  if (pathCache.has(key)) return pathCache.get(key);
  const d = new Int32Array(W * H).fill(-1);
  if (tilePass(gx, gy)) {
    const q = [key]; d[key] = 0;
    for (let i = 0; i < q.length; i++) {
      const c = q[i], cx = c % W, cy = (c / W) | 0;
      const nb = [c - 1, c + 1, c - W, c + W];
      const ok = [cx > 0, cx < W - 1, cy > 0, cy < H - 1];
      for (let k = 0; k < 4; k++) {
        if (!ok[k]) continue;
        const n = nb[k];
        if (d[n] === -1 && passGrid[n] === 1) { d[n] = d[c] + 1; q.push(n); }
      }
    }
  }
  if (pathCache.size > 24) pathCache.clear();
  pathCache.set(key, d);
  return d;
}
// waypoint: neighbour tile with lowest BFS distance to goal, looking a few tiles ahead
function waypoint(u, goal) {
  const gx = Math.min(W - 1, Math.max(0, Math.floor(goal[0] / FP)));
  const gy = Math.min(H - 1, Math.max(0, Math.floor(goal[1] / FP)));
  const ux = Math.floor(u.x / FP), uy = Math.floor(u.y / FP);
  if (Math.abs(gx - ux) + Math.abs(gy - uy) <= 2) return goal;
  const d = distField(gx, gy);
  let cx = ux, cy = uy;
  if (d[cy * W + cx] < 0) return goal; // unreachable by BFS: head straight
  for (let step = 0; step < 3; step++) {
    let best = d[cy * W + cx], bx = cx, by = cy;
    const cand = [[cx - 1, cy], [cx + 1, cy], [cx, cy - 1], [cx, cy + 1]];
    for (const [nx, ny] of cand) {
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const v = d[ny * W + nx];
      if (v >= 0 && v < best) { best = v; bx = nx; by = ny; }
    }
    if (bx === cx && by === cy) break;
    cx = bx; cy = by;
    if (cx === gx && cy === gy) break;
  }
  return [cx * FP + FP / 2, cy * FP + FP / 2];
}
function drive(order, u, goal, spec, speedFrac) {
  const wp = u.kind === "drone" ? goal : waypoint(u, goal);
  const want = angleTo(u.x, u.y, wp[0], wp[1]);
  const dd = angDiff(u.heading, want);
  order.steer = Math.max(-FP, Math.min(FP, Math.round((dd / spec.turnRate) * FP)));
  const base = speedFrac === undefined ? 1 : speedFrac;
  order.throttle = Math.round(FP * base * (Math.abs(dd) > 700 ? 0.25 : Math.abs(dd) > 350 ? 0.6 : 1));
  if (u.blocked) { order.throttle = -FP; order.steer = FP; }
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "drone", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },
  hello(h) {
    rules = h.rules; map = h.map; side = h.side; W = map.width; H = map.height;
    hill = [Math.floor(W / 2) * FP + FP / 2, Math.floor(H / 2) * FP + FP / 2];
    passGrid = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) passGrid[i] = (rules.terrainSpeed[map.terrain[i]] ?? 0) > 0 ? 1 : 0;
    pathCache = new Map(); memory = new Map(); assignments = new Map();
  },
  tick(o) {
    for (const c of o.contacts) memory.set(c.id, { ...c, seen: o.tick });
    for (const [id, m] of memory) if (o.tick - m.seen > 240) memory.delete(id);
    const alive = o.units.filter(u => u.alive);
    const ground = alive.filter(u => u.kind !== "drone");
    // objective assignment: heaviest unheld first, nearest ground unit; rest converge
    const objs = (o.objectives || []).slice().sort((a, b) => b.weight - a.weight);
    assignments.clear();
    const taken = new Set();
    for (const ob of objs) {
      if (ob.owner === side && ob.state === "held") continue;
      let bestU = null, bestD = Infinity;
      for (const u of ground) {
        if (taken.has(u.id)) continue;
        const d = dist(u.x, u.y, ob.x, ob.y);
        if (d < bestD) { bestD = d; bestU = u; }
      }
      if (bestU) { assignments.set(bestU.id, [ob.x, ob.y]); taken.add(bestU.id); }
    }
    const mainGoal = objs.length ? [objs[0].x, objs[0].y] : hill;
    // focus target: weakest visible enemy, prefer armed kinds
    let focus = null, focusScore = Infinity;
    for (const c of o.contacts) {
      const s = c.hpFrac / FP + (c.kind === "drone" ? 0.6 : 0) + (c.kind === "scout" ? 0.15 : 0);
      if (s < focusScore) { focusScore = s; focus = c; }
    }
    const units = [];
    for (const u of alive) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      // nearest visible enemy to this unit
      let near = null, nearD = Infinity;
      for (const c of o.contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < nearD) { nearD = d; near = c; } }
      const target = (focus && dist(u.x, u.y, focus.x, focus.y) <= spec.gun.maxRange * 1.15) ? focus : near;
      const tD = target ? dist(u.x, u.y, target.x, target.y) : Infinity;
      // dodge incoming artillery
      let dodge = null;
      for (const inc of o.incoming || []) {
        if (dist(u.x, u.y, inc.x, inc.y) < 4 * FP && inc.ticks < 30) dodge = inc;
      }
      const hurt = u.hp / u.maxHp < 0.3;
      if (o.canMove) {
        if (dodge && u.kind !== "drone") {
          const away = angleTo(dodge.x, dodge.y, u.x, u.y);
          const rad = (away / FULL) * 2 * Math.PI;
          drive(order, u, [u.x + Math.cos(rad) * 8 * FP, u.y + Math.sin(rad) * 8 * FP], spec, 1);
        } else if (u.kind === "drone") {
          // hover near main objective, offset toward enemy side for spotting, keep distance from guns
          let goal = [mainGoal[0], mainGoal[1]];
          if (near && nearD < 16 * FP) {
            const away = angleTo(near.x, near.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            goal = [u.x + Math.cos(rad) * 10 * FP, u.y + Math.sin(rad) * 10 * FP];
          }
          if (dist(u.x, u.y, goal[0], goal[1]) > 3 * FP) drive(order, u, goal, spec, 0.9);
        } else if (target && tD <= spec.gun.maxRange) {
          // in range: MBT halts to fire accurately; scout kites at band edge
          if (u.kind === "scout") {
            if (tD < 10 * FP) {
              const away = angleTo(target.x, target.y, u.x, u.y);
              const rad = (away / FULL) * 2 * Math.PI;
              drive(order, u, [u.x + Math.cos(rad) * 8 * FP, u.y + Math.sin(rad) * 8 * FP], spec, 1);
            } else if (tD > 15 * FP) drive(order, u, [target.x, target.y], spec, 1);
          } else if (hurt && tD < 14 * FP) {
            const away = angleTo(target.x, target.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            drive(order, u, [u.x + Math.cos(rad) * 10 * FP, u.y + Math.sin(rad) * 10 * FP], spec, 1);
          }
          // else: hold position (throttle 0) for accurate fire
        } else {
          const goal = assignments.get(u.id) || mainGoal;
          if (dist(u.x, u.y, goal[0], goal[1]) > 2 * FP) drive(order, u, goal, spec, 1);
          else if (memory.size && u.kind === "mbt") {
            // push toward freshest remembered contact near objective
            let m = null;
            for (const v of memory.values()) if (!m || v.seen > m.seen) m = v;
            if (m && o.tick - m.seen < 120) drive(order, u, [m.x, m.y], spec, 0.8);
          }
        }
      }
      // weapons with target lead
      if (target && spec.gun.mode === "direct") {
        const shellSpeed = spec.gun.shellSpeed || (2.5 * FP);
        const flight = tD / shellSpeed; // ticks
        const rad = (target.heading / FULL) * 2 * Math.PI;
        const lx = Math.round(target.x + Math.cos(rad) * target.speed * flight);
        const ly = Math.round(target.y + Math.sin(rad) * target.speed * flight);
        order.aimAt = [lx, ly];
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lx, ly))) <= spec.gun.aimTolerance;
        const moving = Math.abs(u.speed) > spec.maxSpeed * 0.35;
        if (u.reload === 0 && u.ammo !== 0 && aimed && tD <= spec.gun.maxRange && !(u.kind === "mbt" && moving && tD > 12 * FP)) {
          order.fire = true;
        }
      }
      units.push(order);
    }
    return { units };
  },
};
