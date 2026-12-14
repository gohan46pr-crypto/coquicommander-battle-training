// CoquiCommander v2 — battle.training Armor controller, Season 3 (s3.0.1)
//
// Original design. Lessons from v1 testing (36.9% overall, 5-35 vs holder):
//  - Shoot ONLY at currently visible contacts. Aiming at remembered positions
//    wastes MBT ammo on ghosts and parks the tanks to shoot at nothing.
//  - Spread the squad: one objective per unit. Piling everyone onto the heavy
//    point feeds an entrenched holder.
//  - Halt to shoot whenever a visible target is in range and the gun is ready:
//    halted = 0 dispersion, and the turret converges while the hull is still.
//  - Keep firing lanes apart: the two MBTs take laterally offset approaches so
//    neither blocks the other's line of fire (friendly fire is on in S3).
//  - Movement is BFS-gradient pathing, precomputed in hello(): one distance field
//    per objective over 4-connected passable tiles (terrainSpeed > 0, so buildings
//    class 8, water, rock and ruins are all closed). No diagonal slips.
//  - The drone is a pure spotter (36-tile sensor); the scout hunts enemy drones
//    first (only it can shoot them down), then caps; MBTs resupply at spawn
//    when ammo runs low (18 rounds, 1 per 2 s parked cold).

const FP = 65536;
const FULL = 4096;

let rules, map, side, W, H, spawnTile, centreIdx = -1;
let distFields = [];   // distFields[i] = Int32Array(W*H) BFS distance to objective i
let spawnDist = null;  // BFS distance to own spawn
let objectives = [];
const memory = new Map(); // enemy id -> {x,y,heading,speed,kind,hpFrac,lastSeen}
const resupplyMode = new Set(); // MBT ids driving home / parked to reload (until ammo >= 12)

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function tileOf(x, y) { return [Math.floor(x / FP), Math.floor(y / FP)]; }
function idx(tx, ty) { return ty * W + tx; }
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (rules.terrainSpeed[map.terrain[idx(tx, ty)]] ?? 0) > 0;
}
function bfsFrom(sx, sy) {
  const d = new Int32Array(W * H).fill(1e9);
  if (!passableTile(sx, sy)) return d;
  const q = new Int32Array(W * H);
  let qh = 0, qt = 0;
  d[idx(sx, sy)] = 0; q[qt++] = idx(sx, sy);
  while (qh < qt) {
    const c = q[qh++], cx = c % W, cy = (c / W) | 0, cd = d[c] + 1;
    if (cx + 1 < W && d[c + 1] > cd && passableTile(cx + 1, cy)) { d[c + 1] = cd; q[qt++] = c + 1; }
    if (cx - 1 >= 0 && d[c - 1] > cd && passableTile(cx - 1, cy)) { d[c - 1] = cd; q[qt++] = c - 1; }
    if (cy + 1 < H && d[c + W] > cd && passableTile(cx, cy + 1)) { d[c + W] = cd; q[qt++] = c + W; }
    if (cy - 1 >= 0 && d[c - W] > cd && passableTile(cx, cy - 1)) { d[c - W] = cd; q[qt++] = c - W; }
  }
  return d;
}
function gradientStep(x, y, field) {
  const [tx, ty] = tileOf(x, y);
  if (!passableTile(tx, ty)) return null;
  const cur = field[idx(tx, ty)];
  let best = null, bestD = cur;
  const dirs = [[1, 0], [-1, 0], [0, 1], [0, -1]];
  for (const [dx, dy] of dirs) {
    const nx = tx + dx, ny = ty + dy;
    if (!passableTile(nx, ny)) continue;
    const nd = field[idx(nx, ny)];
    if (nd < bestD) { bestD = nd; best = [nx, ny]; }
  }
  if (!best) return null;
  return [best[0] * FP + FP / 2, best[1] * FP + FP / 2];
}
function objWeight(i, tick) {
  if (i === centreIdx && tick < 500) return 0;
  return objectives[i].weight;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "scout", "drone"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    W = map.width; H = map.height;
    objectives = h.objectives || [];
    spawnTile = map.spawns[side];
    let bestC = Infinity;
    for (let i = 0; i < objectives.length; i++) {
      const dc = dist(objectives[i].x, objectives[i].y, (W / 2) * FP, (H / 2) * FP);
      if (dc < bestC) { bestC = dc; centreIdx = i; }
    }
    distFields = objectives.map(o => {
      const [tx, ty] = tileOf(o.x, o.y);
      return bfsFrom(tx, ty);
    });
    spawnDist = bfsFrom(spawnTile[0], spawnTile[1]);
  },

  tick(o) {
    const tick = o.tick;
    for (const c of o.contacts) {
      memory.set(c.id, { x: c.x, y: c.y, heading: c.heading, speed: c.speed, kind: c.kind, hpFrac: c.hpFrac, lastSeen: tick });
    }
    for (const [id, m] of memory) if (tick - m.lastSeen > 300) memory.delete(id);

    // Visible contacts only, for shooting. Focus fire on the weakest
    // high-value target; drones are worthless to MBTs (they cannot hit them).
    const kindValue = { mbt: 3, missile: 3, artillery: 3, engineer: 2, apc: 2, scout: 1, drone: 0 };
    let focus = null, focusScore = Infinity;
    for (const c of o.contacts) {
      if (c.kind === "drone") continue;
      const score = c.hpFrac - (kindValue[c.kind] ?? 1) * 20000;
      if (score < focusScore) { focusScore = score; focus = c; }
    }
    let droneTarget = null;
    for (const c of o.contacts) if (c.kind === "drone") { droneTarget = c; break; }

    const units = o.units.filter(u => u.alive);
    const ground = units.filter(u => rules.units[u.kind] && !rules.units[u.kind].air);

    // --- objective assignment: one distinct objective per ground unit, so
    // the squad takes ground instead of piling onto a single point. MBTs
    // take the best two; the scout takes the nearest remaining one. ---
    const assign = new Map();
    {
      const taken = new Set();
      const ordered = [...ground].sort((a, b) => (a.kind === "mbt" ? 0 : 1) - (b.kind === "mbt" ? 0 : 1));
      for (const u of ordered) {
        const [tx, ty] = tileOf(u.x, u.y);
        let bi = -1, bs = -1;
        for (let i = 0; i < objectives.length; i++) {
          if (taken.has(i)) continue;
          const w = objWeight(i, tick);
          if (w <= 0) continue;
          const dd = distFields[i][idx(tx, ty)];
          if (dd >= 1e9) continue;
          const s = w / (1 + dd);
          if (s > bs) { bs = s; bi = i; }
        }
        if (bi < 0) { // all taken: fall back to the best overall
          for (let i = 0; i < objectives.length; i++) {
            const w = objWeight(i, tick);
            if (w <= 0) continue;
            const dd = distFields[i][idx(tx, ty)];
            if (dd >= 1e9) continue;
            const s = w / (1 + dd);
            if (s > bs) { bs = s; bi = i; }
          }
        }
        if (bi >= 0) { assign.set(u.id, bi); taken.add(bi); }
      }
    }

    const orders = [];
    for (const u of units) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const isAir = !!spec.air;
      let goal = null;
      // Resupply latch: an MBT goes home at 3 rounds and stays until 12.
      let resupplying = false;
      if (u.kind === "mbt") {
        if (resupplyMode.has(u.id)) { if (u.ammo === undefined || u.ammo < 0 || u.ammo >= 12) resupplyMode.delete(u.id); }
        else if (u.ammo !== undefined && u.ammo >= 0 && u.ammo <= 3) resupplyMode.add(u.id);
        resupplying = resupplyMode.has(u.id);
      }

      if (u.kind === "drone") {
        let near = null, nearD = Infinity;
        for (const m of memory.values()) {
          const d = dist(u.x, u.y, m.x, m.y);
          if (d < nearD) { nearD = d; near = m; }
        }
        if (near && nearD < 15 * FP) goal = [u.x + (u.x - near.x), u.y + (u.y - near.y)];
        else if (near && nearD > 30 * FP) goal = [near.x, near.y];
        else if (objectives.length) goal = [objectives[centreIdx >= 0 ? centreIdx : 0].x, objectives[centreIdx >= 0 ? centreIdx : 0].y];
      } else if (u.kind === "scout") {
        // Chase the visible enemy drone; else cap the assigned objective.
        // Self-preservation: a hurt scout does not duel an MBT — it runs.
        let threat = null, threatD = Infinity;
        for (const m of memory.values()) {
          if (m.kind !== "mbt") continue;
          const d = dist(u.x, u.y, m.x, m.y);
          if (d < threatD) { threatD = d; threat = m; }
        }
        if (threat && threatD < 14 * FP && u.hp < u.maxHp * 0.5) {
          goal = [u.x + (u.x - threat.x), u.y + (u.y - threat.y)];
        } else if (droneTarget) {
          goal = [droneTarget.x, droneTarget.y];
        } else {
          const memDrone = [...memory.values()].find(m => m.kind === "drone");
          if (memDrone) goal = [memDrone.x, memDrone.y];
          else {
            const oi = assign.get(u.id);
            if (oi !== undefined && oi >= 0) {
              const ob = objectives[oi];
              if (dist(u.x, u.y, ob.x, ob.y) > (rules.hill ? rules.hill.radius : 6 * FP) * 0.7) goal = [ob.x, ob.y];
            }
          }
        }
      } else {
        // MBT: resupply when nearly dry (no shooting on the way home — an
        // empty gun that keeps trying to fire just sits there), else its
        // assigned objective.
        if (resupplying) {
          const [tx, ty] = tileOf(u.x, u.y);
          if (spawnDist[idx(tx, ty)] > 3) {
            const step = gradientStep(u.x, u.y, spawnDist);
            goal = step || [spawnTile[0] * FP + FP / 2, spawnTile[1] * FP + FP / 2];
          }
        } else {
          const oi = assign.get(u.id);
          if (oi !== undefined && oi >= 0) {
            const ob = objectives[oi];
            const dObj = dist(u.x, u.y, ob.x, ob.y);
            const radius = rules.hill ? rules.hill.radius : 6 * FP;
            if (dObj > radius * 0.7) {
              const step = gradientStep(u.x, u.y, distFields[oi]);
              goal = step || [ob.x, ob.y];
            }
          }
          // Kite: badly hurt and an enemy MBT is close — back away from it.
          if (focus && focus.kind === "mbt" && u.hp < u.maxHp * 0.3) {
            const dF = dist(u.x, u.y, focus.x, focus.y);
            if (dF < 12 * FP) goal = [u.x + (u.x - focus.x), u.y + (u.y - focus.y)];
          }
        }
      }

      // Dodge incoming artillery.
      for (const s of o.incoming || []) {
        if (dist(u.x, u.y, s.x, s.y) < 4 * FP) { goal = [u.x + (u.x - s.x) * 2, u.y + (u.y - s.y) * 2]; break; }
      }

      // --- weapons (visible targets only; never with an empty gun) ---
      // The shot target: MBTs use the focus target; the scout shoots drones
      // first, then the focus target too.
      const shootTgt = u.kind === "scout" ? (droneTarget || focus) : focus;
      const hasAmmo = u.ammo === undefined || u.ammo === -1 || u.ammo > 0;
      let shooting = false;
      if (shootTgt && !resupplying && hasAmmo && spec.gun.mode === "direct" && spec.gun.maxRange > 0) {
        const dT = dist(u.x, u.y, shootTgt.x, shootTgt.y);
        if (dT <= spec.gun.maxRange) {
          const flight = dT / (spec.gun.shellSpeed || 1);
          const lead = Math.min(3 * FP, flight * (shootTgt.speed || 0));
          const rad = (shootTgt.heading / FULL) * 2 * Math.PI;
          const px = Math.round(shootTgt.x + Math.cos(rad) * lead);
          const py = Math.round(shootTgt.y + Math.sin(rad) * lead);
          // Friendly-fire check: only a friendly strictly between shooter and
          // target, within 1.2 tiles of the line, blocks the shot.
          let clear = true;
          for (const f of ground) {
            if (f.id === u.id) continue;
            const segLen2 = Math.max(1, dT * dT);
            const t = ((f.x - u.x) * (px - u.x) + (f.y - u.y) * (py - u.y)) / segLen2;
            if (t < 0.05 || t > 0.95) continue;
            const cx = u.x + (px - u.x) * t, cy = u.y + (py - u.y) * t;
            if (dist(f.x, f.y, cx, cy) < 1.2 * FP) { clear = false; break; }
          }
          if (clear) {
            const aimAngle = u.kind === "scout" ? u.heading : u.turret;
            const aimed = Math.abs(angDiff(aimAngle, angleTo(u.x, u.y, px, py))) <= (spec.gun.aimTolerance || 0);
            order.aimAt = [px, py];
            if (u.reload === 0 && aimed) { order.fire = [px, py]; shooting = true; }
          }
        } else if (u.reload !== 0) {
          order.aimAt = [shootTgt.x, shootTgt.y];
        }
      }

      // --- movement: halt to shoot when the gun is ready and the target is
      // in range; otherwise drive (BFS gradient / direct for air). ---
      if (shooting && u.kind === "mbt" && !u.blocked) {
        // Hold still: 0 dispersion, turret already on target.
      } else if (goal && o.canMove) {
        // Steer toward the goal, fanning out if the direct heading is blocked
        // (safety net for when the gradient step is not enough, e.g. traffic).
        let want = angleTo(u.x, u.y, goal[0], goal[1]);
        const offsets = [0, 341, -341, 683, -683, 1024, -1024];
        for (const off of offsets) {
          const a = (want + off) & (FULL - 1);
          const rad = (a / FULL) * 2 * Math.PI;
          const px = u.x + Math.cos(rad) * FP * 1.5, py = u.y + Math.sin(rad) * FP * 1.5;
          const [ptx, pty] = tileOf(px, py);
          if (isAir || passableTile(ptx, pty)) { want = a; break; }
        }
        const d = angDiff(u.heading, want);
        order.steer = Math.max(-FP, Math.min(FP, Math.round((d / spec.turnRate) * FP)));
        order.throttle = Math.abs(d) > 512 ? Math.round(FP * 0.2) : FP;
        if (u.blocked) { order.throttle = -FP; order.steer = FP; }
      } else if (shootTgt && u.reload !== 0 && o.canMove && u.kind === "mbt") {
        // Reloading with a target in range: keep the hull facing it so the
        // turret stays on and the next shot is ready.
        const want = angleTo(u.x, u.y, shootTgt.x, shootTgt.y);
        const d = angDiff(u.heading, want);
        if (Math.abs(d) > 100) {
          order.steer = Math.max(-FP, Math.min(FP, Math.round((d / spec.turnRate) * FP)));
          order.throttle = Math.round(FP * 0.2);
        }
      }

      orders.push(order);
    }
    return { units: orders };
  },
};
