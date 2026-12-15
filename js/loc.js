/* MobileFR3DuoSim – Lokalisierung (Monte-Carlo / Partikelfilter nach AMCL) und Kartierung (Occupancy Grid, Log-Odds) */
(function () {
  'use strict';
  const FD = window.FD;
  const W = FD.world;

  const L = (FD.loc = {
    on: true,
    cfg: { n: 400, a1: 0.05, a2: 0.02, a3: 0.05, a4: 0.02, sigma: 0.08, zHit: 0.9, beams: 60, inject: 0.0, resampleNeff: 0.5 },
    p: [], // Partikel { x, y, th, w }
    est: null, // Schätzung { x, y, th, sx, sy, sth }
    lastOdom: null,
    neff: 0,
    updates: 0,
  });

  L.init = function (pose, spread) {
    const n = L.cfg.n;
    L.p = [];
    spread = spread || { xy: 0.15, th: 0.1 };
    for (let i = 0; i < n; i++) L.p.push({ x: pose.x + FD.randn() * spread.xy, y: pose.y + FD.randn() * spread.xy, th: FD.wrapPi(pose.th + FD.randn() * spread.th), w: 1 / n });
    L.lastOdom = Object.assign({}, FD.sim.odom);
    estimate();
  };
  /** Globale Lokalisierung: Partikel gleichverteilt im freien Raum */
  L.global = function () {
    const n = L.cfg.n;
    const [x0, y0, x1, y1] = W.bounds;
    L.p = [];
    let guard = 0;
    while (L.p.length < n && guard++ < n * 50) {
      const x = x0 + Math.random() * (x1 - x0),
        y = y0 + Math.random() * (y1 - y0);
      if (W.dist(x, y, 'dNav') < 0.35) continue;
      L.p.push({ x, y, th: (Math.random() * 2 - 1) * Math.PI, w: 1 / n });
    }
    L.lastOdom = Object.assign({}, FD.sim.odom);
    estimate();
  };
  L.reset = function () {
    L.updates = 0;
    L.init(FD.sim.base, { xy: 0.05, th: 0.03 });
    M.clear();
  };

  /** Bewegungsmodell (Odometrie, Thrun et al.: rot1 – trans – rot2), für holonome Basis mit Querfahrt erweitert */
  function motion(dOdom) {
    const c = L.cfg;
    const { dx, dy, dth } = dOdom; // im alten Odometrie-KS
    const trans = Math.hypot(dx, dy);
    for (const p of L.p) {
      const sx = c.a3 * trans + c.a4 * Math.abs(dth),
        sth = c.a1 * Math.abs(dth) + c.a2 * trans;
      const ddx = dx + FD.randn() * sx,
        ddy = dy + FD.randn() * sx;
      const ct = Math.cos(p.th),
        st = Math.sin(p.th);
      p.x += ct * ddx - st * ddy;
      p.y += st * ddx + ct * ddy;
      p.th = FD.wrapPi(p.th + dth + FD.randn() * sth);
    }
  }
  /** Messmodell: Likelihood-Field (Abstand Scanpunkt → nächstes Hindernis der Karte) */
  function measure() {
    const c = L.cfg;
    const beams = FD.sim.scan.beams.filter((b) => b.hit && b.r < 12);
    if (!beams.length) return;
    const step = Math.max(1, Math.floor(beams.length / c.beams));
    const sel = [];
    for (let i = 0; i < beams.length; i += step) sel.push(beams[i]);
    const pts = sel.map((b) => [b.lx + Math.cos(b.a) * b.r, b.ly + Math.sin(b.a) * b.r]);
    const inv2s = 1 / (2 * c.sigma * c.sigma);
    const zr = (1 - c.zHit) / 12;
    let wsum = 0;
    for (const p of L.p) {
      const ct = Math.cos(p.th),
        st = Math.sin(p.th);
      let logw = 0;
      for (const q of pts) {
        const x = p.x + ct * q[0] - st * q[1],
          y = p.y + st * q[0] + ct * q[1];
        const d = Math.min(W.dist(x, y, 'dScan'), 2);
        logw += Math.log(c.zHit * Math.exp(-d * d * inv2s) + zr);
      }
      p.lw = logw;
    }
    const mx = Math.max(...L.p.map((p) => p.lw));
    for (const p of L.p) {
      p.w *= Math.exp((p.lw - mx) / Math.max(1, pts.length / 12)); // Abschwächung (Messungen sind korreliert)
      wsum += p.w;
    }
    for (const p of L.p) p.w = wsum > 0 ? p.w / wsum : 1 / L.p.length;
    L.wAvg = Math.exp(mx / pts.length);
  }
  /** Systematisches Resampling (Low Variance) mit optionaler Zufallsinjektion */
  function resample() {
    const n = L.cfg.n;
    const neff = 1 / L.p.reduce((s, p) => s + p.w * p.w, 0);
    L.neff = neff;
    if (neff > L.cfg.resampleNeff * L.p.length && L.p.length === n) return false;
    const out = [];
    const r = Math.random() / n;
    let c = L.p[0].w,
      i = 0;
    const nInj = Math.round(n * L.cfg.inject);
    for (let m = 0; m < n - nInj; m++) {
      const u = r + m / n;
      while (u > c && i < L.p.length - 1) c += L.p[++i].w;
      const p = L.p[i];
      out.push({ x: p.x, y: p.y, th: p.th, w: 1 / n });
    }
    const [x0, y0, x1, y1] = W.bounds;
    for (let m = 0; m < nInj; m++) {
      let x, y, g = 0;
      do {
        x = x0 + Math.random() * (x1 - x0);
        y = y0 + Math.random() * (y1 - y0);
      } while (W.dist(x, y, 'dNav') < 0.35 && g++ < 30);
      out.push({ x, y, th: (Math.random() * 2 - 1) * Math.PI, w: 1 / n });
    }
    L.p = out;
    return true;
  }
  function estimate() {
    let x = 0,
      y = 0,
      cs = 0,
      sn = 0,
      ws = 0;
    for (const p of L.p) {
      x += p.w * p.x;
      y += p.w * p.y;
      cs += p.w * Math.cos(p.th);
      sn += p.w * Math.sin(p.th);
      ws += p.w;
    }
    x /= ws;
    y /= ws;
    const th = Math.atan2(sn, cs);
    let vx = 0,
      vy = 0,
      vt = 0;
    for (const p of L.p) {
      vx += p.w * (p.x - x) ** 2;
      vy += p.w * (p.y - y) ** 2;
      vt += p.w * FD.wrapPi(p.th - th) ** 2;
    }
    L.est = { x, y, th, sx: Math.sqrt(vx / ws), sy: Math.sqrt(vy / ws), sth: Math.sqrt(vt / ws) };
  }

  /** Aufruf nach jedem Scan: Bewegungs-Update (Odometrie seit letztem Scan), Mess-Update, Resampling, Kartierung */
  L.onScan = function () {
    const S = FD.sim;
    if (!L.lastOdom) L.lastOdom = Object.assign({}, S.odom);
    const o0 = L.lastOdom,
      o1 = S.odom;
    const c = Math.cos(o0.th),
      s = Math.sin(o0.th);
    const gx = o1.x - o0.x,
      gy = o1.y - o0.y;
    const d = { dx: c * gx + s * gy, dy: -s * gx + c * gy, dth: FD.wrapPi(o1.th - o0.th) };
    const moved = Math.hypot(d.dx, d.dy) > 0.01 || Math.abs(d.dth) > 0.01;
    if (L.on && L.p.length && moved) {
      motion(d);
      L.lastOdom = Object.assign({}, o1);
      measure();
      resample();
      estimate();
      L.updates++;
    } else if (!moved && L.on && L.forceUpdate) {
      L.forceUpdate = false;
      measure();
      resample();
      estimate();
    }
    if (M.on) M.update();
  };
  /** Pose für Navigation/Kartierung je nach Quelle: truth | odom | amcl */
  L.pose = function (src) {
    const S = FD.sim;
    if (src === 'odom') return S.odom;
    if (src === 'amcl' && L.est) return L.est;
    return S.base;
  };
  /** Odometrie auf eine Pose setzen (z. B. Startpose bekannt) */
  L.resetOdom = function (pose) {
    const S = FD.sim;
    S.odom = Object.assign({}, pose || S.base);
    L.lastOdom = Object.assign({}, S.odom);
  };

  // ------------------------------------------------------------------
  // Kartierung mit bekannter Pose (Occupancy Grid Mapping, inverses Sensormodell, Log-Odds)
  // ------------------------------------------------------------------
  // use = Lidare, deren Strahlen in die Karte eingehen (0 vorn links, 1 hinten rechts – Reiter „SLAM & Karte“)
  const M = (FD.mapping = { on: false, src: 'truth', lo: null, lOcc: 0.85, lFree: -0.4, lMax: 4, version: 0, use: [true, true] });
  M.clear = function () {
    const g = W.grid;
    if (!g) return;
    M.lo = new Float32Array(g.nx * g.ny);
    M.version++;
  };
  M.update = function () {
    const S = FD.sim,
      g = W.grid;
    if (!M.lo || M.lo.length !== g.nx * g.ny) M.clear();
    const pose = L.pose(M.src);
    const c = Math.cos(pose.th),
      s = Math.sin(pose.th);
    const beams = S.scan.beams;
    for (let k = 0; k < beams.length; k++) {
      const b = beams[k];
      if (M.use && b.li != null && !M.use[b.li]) continue;
      const r = Math.min(b.r, 8);
      const ox = pose.x + c * b.lx - s * b.ly,
        oy = pose.y + s * b.lx + c * b.ly;
      const aw = pose.th + b.a;
      const ex = ox + Math.cos(aw) * r,
        ey = oy + Math.sin(aw) * r;
      // Bresenham über das Raster
      let [i0, j0] = W.cell(ox, oy);
      const [i1, j1] = W.cell(ex, ey);
      const di = Math.abs(i1 - i0),
        dj = Math.abs(j1 - j0),
        si = i0 < i1 ? 1 : -1,
        sj = j0 < j1 ? 1 : -1;
      let err = di - dj;
      let guard = 0;
      while ((i0 !== i1 || j0 !== j1) && guard++ < 400) {
        if (i0 >= 0 && j0 >= 0 && i0 < g.nx && j0 < g.ny) {
          const id = j0 * g.nx + i0;
          M.lo[id] = Math.max(-M.lMax, M.lo[id] + M.lFree);
        }
        const e2 = 2 * err;
        if (e2 > -dj) {
          err -= dj;
          i0 += si;
        }
        if (e2 < di) {
          err += di;
          j0 += sj;
        }
      }
      if (b.hit && b.r < 8 && i1 >= 0 && j1 >= 0 && i1 < g.nx && j1 < g.ny) {
        const id = j1 * g.nx + i1;
        M.lo[id] = Math.min(M.lMax, M.lo[id] + M.lOcc - M.lFree);
      }
    }
    M.version++;
  };
  /** Belegtheitswahrscheinlichkeit aus Log-Odds */
  M.prob = (id) => 1 - 1 / (1 + Math.exp(M.lo[id]));
  /** Karte als PGM (ROS map_server-Format) */
  M.exportPGM = function () {
    const g = W.grid;
    let head = `P2\n# MobileFR3DuoSim Karte, Auflösung ${g.res} m, Ursprung ${g.ox.toFixed(3)} ${g.oy.toFixed(3)}\n${g.nx} ${g.ny}\n255\n`;
    const rows = [];
    for (let j = g.ny - 1; j >= 0; j--) {
      const r = [];
      for (let i = 0; i < g.nx; i++) {
        const l = M.lo ? M.lo[j * g.nx + i] : 0;
        r.push(l === 0 ? 205 : Math.round(255 * (1 - M.prob(j * g.nx + i))));
      }
      rows.push(r.join(' '));
    }
    return head + rows.join('\n') + '\n';
  };
})();
