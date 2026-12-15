/* MobileFR3DuoSim – Navigation: Kostenkarte, globale Planung (A*, Dijkstra, Greedy), Glättung, holonomer Pure Pursuit, Andocken */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const W = FD.world;

  const N = (FD.nav = {
    src: 'amcl', // Positionsquelle: truth | odom | amcl
    cfg: { planner: 'astar', diag: true, smooth: true, hw: 1.0, rInsc: 0.33, rInfl: 0.8, wInfl: 4, vmax: 0.6, ld: 0.6, kth: 2.0, heading: 'path', tolP: 0.04, tolTh: 0.035, dynamic: true },
    state: 'idle',
    goal: null,
    path: null,
    rawPath: null,
    stats: null,
    expanded: null,
    queue: [],
    loop: false,
    via: [], // noch anzufahrende Zwischenpunkte (Mehrpunkt-Route, durchfahren)
    viaMarks: [], // Pfadindex je Zwischenpunkt
    // Mehrpunkt-Route: pts = [{ x, y, th, name }], mode 'pass' (durchfahren) | 'stop' (an jedem Punkt anhalten und ausrichten)
    route: { pts: [], loop: false, mode: 'pass', running: false, cur: -1, laps: 0, sel: -1 }, // sel = ausgewählter Punkt (Drehgriffe in 3D)
    blockedT: 0,
    replans: 0,
    msg: '',
  });

  // ------------------------------------------------------------------
  // Kostenkarte
  // ------------------------------------------------------------------
  // Planungsraster: Standard W.grid (Umgebung der Simulation); eine Fahrt kann ein eigenes Raster mitbringen
  // (opts.grid, z. B. die SLAM-Karte des realen TMR aus js/slam.js – gleiche Felder nx, ny, ox, oy, res, nav, dNav)
  N.grid = null;
  const grid = () => N.grid || W.grid;
  const cellOf = (g, x, y) => [Math.floor((x - g.ox) / g.res), Math.floor((y - g.oy) / g.res)];
  const centerOf = (g, i, j) => [g.ox + (i + 0.5) * g.res, g.oy + (j + 0.5) * g.res];
  /** Hindernisse aus dem aktuellen Scan in ein Zusatzraster eintragen (lokale Kostenkarte) */
  function dynamicObstacles(pose) {
    if (N.grid) return null; // fremde Karte: Scan der Simulation passt nicht dazu
    const g = W.grid;
    const extra = new Uint8Array(g.nx * g.ny);
    if (!N.cfg.dynamic) return extra;
    const r = Math.ceil(N.cfg.rInsc / g.res);
    for (const [x, y] of FD.sim.scanPoints(pose)) {
      if (W.dist(x, y, 'dScan') < 0.12) continue; // bekannt
      const [ci, cj] = W.cell(x, y);
      for (let j = cj - r; j <= cj + r; j++)
        for (let i = ci - r; i <= ci + r; i++) {
          if (i < 0 || j < 0 || i >= g.nx || j >= g.ny) continue;
          if ((i - ci) ** 2 + (j - cj) ** 2 <= r * r) extra[j * g.nx + i] = 1;
        }
    }
    return extra;
  }
  N.costAt = function (i, j, extra, gr) {
    const g = gr || grid();
    const id = j * g.nx + i;
    if (extra && extra[id]) return Infinity;
    const d = g.dNav[id];
    if (d < N.cfg.rInsc) return Infinity;
    if (d < N.cfg.rInfl) return 1 + (N.cfg.wInfl * (N.cfg.rInfl - d)) / (N.cfg.rInfl - N.cfg.rInsc);
    return 1;
  };

  // ------------------------------------------------------------------
  // Globale Planung auf dem Raster
  // ------------------------------------------------------------------
  class Heap {
    constructor() {
      this.a = [];
    }
    push(n) {
      const a = this.a;
      a.push(n);
      let i = a.length - 1;
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (a[p].f <= a[i].f) break;
        [a[p], a[i]] = [a[i], a[p]];
        i = p;
      }
    }
    pop() {
      const a = this.a;
      const top = a[0],
        last = a.pop();
      if (a.length) {
        a[0] = last;
        let i = 0;
        for (;;) {
          const l = 2 * i + 1,
            r = l + 1;
          let m = i;
          if (l < a.length && a[l].f < a[m].f) m = l;
          if (r < a.length && a[r].f < a[m].f) m = r;
          if (m === i) break;
          [a[m], a[i]] = [a[i], a[m]];
          i = m;
        }
      }
      return top;
    }
    get size() {
      return this.a.length;
    }
  }

  N.plan = function (start, goal, extra) {
    const g = grid();
    const t0 = performance.now();
    const [si, sj] = cellOf(g, start.x, start.y);
    const [gi, gj] = cellOf(g, goal.x, goal.y);
    const inside = (i, j) => i >= 0 && j >= 0 && i < g.nx && j < g.ny;
    if (!inside(si, sj)) return { ok: false, msg: 'Start liegt außerhalb der Karte' };
    if (!inside(gi, gj) || N.costAt(gi, gj, extra) === Infinity) return { ok: false, msg: N.grid ? 'Ziel liegt außerhalb der bekannten freien Fläche bzw. zu nah an einem Hindernis' : 'Ziel liegt im Hindernis bzw. zu nah an einem Hindernis' };
    const nCells = g.nx * g.ny;
    const gs = new Float64Array(nCells).fill(Infinity);
    const par = new Int32Array(nCells).fill(-1);
    const closed = new Uint8Array(nCells);
    const alg = N.cfg.planner;
    const hw = alg === 'dijkstra' ? 0 : alg === 'greedy' ? 1 : N.cfg.hw;
    const h = (i, j) => {
      const dx = Math.abs(i - gi),
        dy = Math.abs(j - gj);
      return N.cfg.diag ? Math.max(dx, dy) + (Math.SQRT2 - 1) * Math.min(dx, dy) : dx + dy;
    };
    const sid = sj * g.nx + si,
      gid = gj * g.nx + gi;
    gs[sid] = 0;
    const open = new Heap();
    open.push({ id: sid, f: hw * h(si, sj) });
    const nb = N.cfg.diag
      ? [
          [1, 0, 1],
          [-1, 0, 1],
          [0, 1, 1],
          [0, -1, 1],
          [1, 1, Math.SQRT2],
          [1, -1, Math.SQRT2],
          [-1, 1, Math.SQRT2],
          [-1, -1, Math.SQRT2],
        ]
      : [
          [1, 0, 1],
          [-1, 0, 1],
          [0, 1, 1],
          [0, -1, 1],
        ];
    let expanded = 0;
    const exp = [];
    // Start im Sperrbereich (z. B. nach Kollision): Startfeld trotzdem zulassen
    while (open.size) {
      const cur = open.pop();
      if (closed[cur.id]) continue;
      closed[cur.id] = 1;
      expanded++;
      if (exp.length < 60000) exp.push(cur.id);
      if (cur.id === gid) break;
      const ci = cur.id % g.nx,
        cj = (cur.id / g.nx) | 0;
      for (const [di, dj, dc] of nb) {
        const ni = ci + di,
          nj = cj + dj;
        if (!inside(ni, nj)) continue;
        const nid = nj * g.nx + ni;
        if (closed[nid]) continue;
        const c = N.costAt(ni, nj, extra);
        if (c === Infinity && cur.id !== sid) continue;
        if (c === Infinity && N.costAt(ci, cj, extra) !== Infinity) continue;
        const ng = alg === 'greedy' ? 0 : gs[cur.id] + dc * (c === Infinity ? 50 : c);
        if (alg !== 'greedy' ? ng < gs[nid] : gs[nid] === Infinity) {
          gs[nid] = ng;
          par[nid] = cur.id;
          open.push({ id: nid, f: ng + hw * h(ni, nj) });
        }
      }
    }
    const ms = performance.now() - t0;
    if (par[gid] < 0 && gid !== sid) return { ok: false, msg: 'Kein Pfad gefunden', stats: { expanded, ms }, expanded: exp };
    const cells = [];
    for (let id = gid; id >= 0; id = par[id]) {
      cells.push(id);
      if (id === sid) break;
    }
    cells.reverse();
    let pts = cells.map((id) => centerOf(g, id % g.nx, (id / g.nx) | 0));
    pts[0] = [start.x, start.y];
    pts[pts.length - 1] = [goal.x, goal.y];
    const raw = pts.slice();
    if (N.cfg.smooth) pts = smooth(pts, extra);
    const len = (p) => p.reduce((s, q, i) => (i ? s + Math.hypot(q[0] - p[i - 1][0], q[1] - p[i - 1][1]) : 0), 0);
    return { ok: true, path: densify(pts, 0.05), raw, stats: { expanded, ms, length: len(pts), rawLength: len(raw), cells: cells.length }, expanded: exp };
  };
  /** Planung über Zwischenpunkte: Teilpfade start → via[0] → … → goal aneinanderhängen; marks = Pfadindex je Zwischenpunkt */
  N.planVia = function (start, via, goal, extra) {
    if (!via || !via.length) {
      const r = N.plan(start, goal, extra);
      if (r.ok) r.marks = [];
      return r;
    }
    const pts = [start].concat(via, [goal]);
    const out = { ok: true, path: [], raw: [], marks: [], expanded: [], stats: { expanded: 0, ms: 0, length: 0, rawLength: 0, cells: 0 } };
    for (let k = 1; k < pts.length; k++) {
      const r = N.plan(pts[k - 1], pts[k], k === 1 ? extra : null);
      if (r.stats) {
        out.stats.expanded += r.stats.expanded;
        out.stats.ms += r.stats.ms;
      }
      if (r.expanded) out.expanded = out.expanded.concat(r.expanded);
      if (!r.ok) return { ok: false, msg: r.msg + ' (Abschnitt ' + k + ': ' + (pts[k].name || 'Punkt ' + k) + ')', stats: out.stats, expanded: out.expanded };
      out.path = out.path.concat(out.path.length ? r.path.slice(1) : r.path);
      out.raw = out.raw.concat(out.raw.length ? r.raw.slice(1) : r.raw);
      if (k < pts.length - 1) out.marks.push(out.path.length - 1);
      out.stats.length += r.stats.length;
      out.stats.rawLength += r.stats.rawLength;
      out.stats.cells += r.stats.cells;
    }
    return out;
  };
  /**
   * Gerade Fahrt ohne Planer (holonom): Strecken Start → Zwischenpunkte → Ziel, Ausrichtung je Abschnitt vom
   * Ausgangs- zum Zielwinkel interpoliert. Geprüft wird der Footprint der Basis (mit Spine-Säule) gegen die Hindernisse
   * der Umgebung alle 5 cm – mit interpoliertem und mit dem Zielwinkel, weil der Regler die Zielausrichtung früh
   * einnimmt. Rückgabe im Format von planVia.
   */
  N.straightVia = function (start, via, goal) {
    const pts = [start].concat(via || [], [goal]);
    const out = { ok: true, path: [], raw: [], marks: [], expanded: null, stats: { expanded: 0, ms: 0, length: 0, rawLength: 0, cells: 0 } };
    let th = start.th;
    for (let k = 1; k < pts.length; k++) {
      const a = pts[k - 1],
        b = pts[k];
      const thB = b.th != null ? b.th : th;
      const d = Math.hypot(b.x - a.x, b.y - a.y);
      const n = Math.max(1, Math.ceil(d / 0.05));
      for (let i = k === 1 ? 0 : 1; i <= n; i++) {
        const t = i / n;
        const x = a.x + (b.x - a.x) * t,
          y = a.y + (b.y - a.y) * t;
        for (const tt of [th + FD.wrapPi(thB - th) * t, thB]) {
          const hit = k === 1 && i === 0 ? null : N.grid ? gridFootprint(x, y, tt) : FD.sim.baseCollision({ x, y, th: tt });
          if (hit) return { ok: false, msg: `Gerade blockiert durch „${hit}“ (Abschnitt ${k}: ${b.name || 'Punkt ' + k})`, stats: out.stats };
        }
        out.path.push([x, y]);
      }
      if (k < pts.length - 1) out.marks.push(out.path.length - 1);
      out.stats.length += d;
      th = thB;
    }
    out.stats.rawLength = out.stats.length;
    out.raw = [out.path[0], out.path[out.path.length - 1]];
    return out;
  };
  /** Footprint der Basis (Rechteck, 3 cm Reserve) gegen ein fremdes Planungsraster: belegt oder unbekannt → Name */
  function gridFootprint(x, y, th) {
    const g = N.grid,
      t = C.tmr;
    const c = Math.cos(th),
      s = Math.sin(th);
    const hl = t.L / 2 + 0.03,
      hw = t.W / 2 + 0.03;
    for (let u = -hl; u <= hl + 1e-9; u += g.res)
      // Längsseiten (a = u, b = ±hw) und Stirnseiten (a = ±hl, b = u·hw/hl)
      for (const v of [-hw, hw]) for (const [a, b] of [[u, v], [v * (hl / hw), u * (hw / hl)]]) {
        const [i, j] = cellOf(g, x + c * a - s * b, y + s * a + c * b);
        if (i < 0 || j < 0 || i >= g.nx || j >= g.ny || g.nav[j * g.nx + i]) return 'Hindernis/unbekannt (SLAM-Karte)';
      }
    return null;
  }
  /** Sichtlinie auf dem Raster (alle Zellen der Strecke frei und außerhalb der Kostenzone?) */
  function lineFree(a, b, extra) {
    const g = grid();
    const d = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const n = Math.ceil(d / (g.res * 0.5));
    for (let k = 0; k <= n; k++) {
      const x = a[0] + ((b[0] - a[0]) * k) / n,
        y = a[1] + ((b[1] - a[1]) * k) / n;
      const [i, j] = cellOf(g, x, y);
      const c = N.costAt(i, j, extra);
      if (c === Infinity || c > 1 + N.cfg.wInfl * 0.35) return false;
    }
    return true;
  }
  /** Abkürzungen über Sichtlinien (String Pulling) */
  function smooth(p, extra) {
    const out = [p[0]];
    let i = 0;
    while (i < p.length - 1) {
      let j = p.length - 1;
      while (j > i + 1 && !lineFree(p[i], p[j], extra)) j--;
      out.push(p[j]);
      i = j;
    }
    return out;
  }
  function densify(p, ds) {
    const out = [p[0]];
    for (let i = 1; i < p.length; i++) {
      const a = p[i - 1],
        b = p[i];
      const n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / ds));
      for (let k = 1; k <= n; k++) out.push([a[0] + ((b[0] - a[0]) * k) / n, a[1] + ((b[1] - a[1]) * k) / n]);
    }
    return out;
  }

  // ------------------------------------------------------------------
  // Ablauf
  // ------------------------------------------------------------------
  /** Ziel anfahren; goal = { x, y, th, name?, dock? }; cb(ok) nach Ende;
   *  opts: via (Zwischenpunkte), straight (gerade Strecken statt Planer), heading ('path' = Front in Fahrtrichtung | 'goal' = gleich auf
   *  die Zielausrichtung | 'interp' = Ausrichtung je Abschnitt gleichmäßig von Start- zu Zielwinkel, sonst cfg.heading),
   *  src (Positionsquelle statt N.src), fr3 (Fahrt aus „FR3 Control“ – geht im Zwilling auch an den Roboter) */
  N.go = function (goal, cb, opts) {
    N.cancel(true);
    N.goal = Object.assign({}, goal);
    N.via = ((opts && opts.via) || []).map((p) => Object.assign({}, p));
    N.cb = cb || null;
    N.replans = 0;
    N.opts = opts || {};
    N.grid = N.opts.grid || null;
    return replan();
  };
  /** Positionsquelle der laufenden Fahrt (opts.src, sonst N.src) */
  const srcNow = () => (N.opts && N.opts.src) || N.src;
  function replan(extra) {
    const pose = FD.loc.pose(srcNow());
    const r = N.opts && N.opts.straight ? N.straightVia(pose, N.via, N.goal) : N.planVia(pose, N.via, N.goal, extra);
    N.stats = r.stats || null;
    N.expanded = N.grid ? null : r.expanded || null; // Suchraum nur auf dem Raster der Simulation anzeigen
    FD.emit('navplan', r);
    if (!r.ok) {
      N.state = 'fail';
      N.msg = r.msg;
      finish(false);
      return false;
    }
    N.path = r.path;
    N.rawPath = r.raw;
    N.viaMarks = r.marks || [];
    N.pathTh = N.opts && N.opts.heading === 'interp' ? headingProfile(pose, N.via, N.goal, r.path, N.viaMarks) : null;
    N.idx = 0;
    N.state = 'drive';
    N.msg = '';
    N.blockedT = 0;
    return true;
  }
  /**
   * Sollausrichtung je Pfadpunkt für heading 'interp': in jedem Abschnitt (Start → Zwischenpunkte → Ziel) über die
   * Bogenlänge linear vom Anfangs- zum Endwinkel (kürzester Drehsinn). So fährt die Basis eine in der Vorschau seitlich
   * oder rückwärts gesetzte Pose auch seitlich bzw. rückwärts an, statt sich in Fahrtrichtung zu drehen.
   */
  function headingProfile(pose, via, goal, path, marks) {
    const ends = [0].concat(marks, [path.length - 1]);
    const ths = [pose.th];
    for (const p of via.concat([goal])) ths.push(p.th != null ? p.th : ths[ths.length - 1]);
    const out = new Array(path.length).fill(ths[ths.length - 1]);
    for (let k = 0; k + 1 < ends.length; k++) {
      const i0 = ends[k],
        i1 = ends[k + 1];
      const cum = [0];
      for (let i = i0 + 1; i <= i1; i++) cum.push(cum[cum.length - 1] + Math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]));
      const L = cum[cum.length - 1] || 1;
      const d = FD.wrapPi(ths[k + 1] - ths[k]);
      for (let i = i0; i <= i1; i++) out[i] = FD.wrapPi(ths[k] + (d * cum[i - i0]) / L);
    }
    return out;
  }
  /** Nur planen (ohne zu fahren) */
  N.planOnly = function (goal, via, opts) {
    N.cancel(true);
    N.goal = Object.assign({}, goal);
    N.via = (via || []).map((p) => Object.assign({}, p));
    N.opts = opts || {};
    N.grid = N.opts.grid || null;
    const src = N.opts.src || N.src;
    const r = N.opts.straight ? N.straightVia(FD.loc.pose(src), N.via, N.goal) : N.planVia(FD.loc.pose(src), N.via, N.goal, N.cfg.dynamic ? dynamicObstacles(FD.loc.pose(src)) : null);
    N.stats = r.stats || null;
    N.expanded = r.expanded || null;
    if (N.grid) N.expanded = null;
    N.path = r.ok ? r.path : null;
    N.rawPath = r.ok ? r.raw : null;
    N.state = r.ok ? 'planned' : 'fail';
    N.msg = r.ok ? '' : r.msg;
    FD.emit('navplan', r);
    return r;
  };
  N.cancel = function (silent) {
    const wasActive = N.active();
    N.state = 'idle';
    N.path = silent ? N.path : null;
    if (wasActive) FD.sim.setBaseCmd(0, 0, 0, 'nav');
    if (FD.sim.safety.muted) FD.sim.safety.muted = false;
    if (!silent) {
      N.queue = [];
      N.cb = null;
      if (N.route.running) {
        N.route.running = false;
        FD.emit('route');
      }
    }
  };
  N.active = () => ['drive', 'rotate', 'dock', 'wait'].includes(N.state);
  function finish(ok) {
    FD.sim.setBaseCmd(0, 0, 0, 'nav');
    const cb = N.cb;
    N.cb = null;
    if (ok) N.state = 'done';
    // Fahrten aus „FR3 Control“: Pfad nach dem Ende ausblenden (der Reiter zeigt ihn nicht zur Analyse; sonst bliebe
    // er bis zur nächsten Planung stehen). Navigation-Reiter: Pfad bleibt zum Vergleich der Planer sichtbar.
    if (N.opts && N.opts.fr3) N.path = N.rawPath = N.look = null;
    FD.emit('navdone', ok);
    if (cb) cb(ok);
    if (ok && N.queue.length) {
      const next = N.queue.shift();
      if (N.loop) N.queue.push(next);
      setTimeout(() => N.go(next, null, { keepQueue: true }), 300);
    }
  }

  // ------------------------------------------------------------------
  // Mehrpunkt-Route (Wegpunkte wie in der MobileRobotSim: per Klick setzen, der Reihe nach abfahren)
  // ------------------------------------------------------------------
  const RT = N.route;
  // Schlüssel der gespeicherten Route: je Szenario; mit SLAM-Karte des realen TMR eigener Satz (js/slam.js)
  const routeKey = () => N.routeKeyOverride || 'route:' + (W.scenario || 'labor');
  N.routeLoad = function () {
    const r = FD.store.get(routeKey(), null);
    RT.pts = r && Array.isArray(r.pts) ? r.pts : [];
    RT.running = false;
    RT.cur = -1;
    RT.sel = -1;
    FD.emit('route');
  };
  N.routeChanged = function () {
    FD.store.set(routeKey(), { pts: RT.pts });
    FD.emit('route');
  };
  N.routeAdd = function (p) {
    RT.pts.push({ x: p.x, y: p.y, th: p.th, name: p.name || 'P' + (RT.pts.length + 1) });
    RT.sel = RT.pts.length - 1; // neu gesetzter Punkt ist ausgewählt → direkt drehbar
    N.routeChanged();
  };
  /** Punkt i auswählen (-1 = keiner) */
  N.routeSelect = function (i) {
    RT.sel = i >= 0 && i < RT.pts.length ? i : -1;
    FD.emit('route');
  };
  /** Ausrichtung von Punkt i setzen; save=false während des Ziehens (nur neu zeichnen, nicht speichern) */
  N.routeSetTh = function (i, th, save) {
    const p = RT.pts[i];
    if (!p) return;
    p.th = Math.atan2(Math.sin(th), Math.cos(th));
    if (save === false) FD.emit('route');
    else N.routeChanged();
  };
  /** Punkt i um dth drehen (ohne Ausrichtung: ausgehend von 0) */
  N.routeRotate = function (i, dth) {
    const p = RT.pts[i];
    if (p) N.routeSetTh(i, (p.th != null ? p.th : 0) + dth);
  };
  /** Punkt i entfernen (ohne i: letzten Punkt – „Rückgängig“) */
  N.routeRemove = function (i) {
    if (RT.running) N.cancel();
    if (i == null) i = RT.pts.length - 1;
    RT.pts.splice(i, 1);
    if (RT.sel === i) RT.sel = -1;
    else if (RT.sel > i) RT.sel--;
    RT.pts.forEach((p, k) => /^P\d+$/.test(p.name) && (p.name = 'P' + (k + 1)));
    RT.cur = -1;
    N.routeChanged();
  };
  N.routeClear = function () {
    if (RT.running) N.cancel();
    RT.pts = [];
    RT.cur = -1;
    RT.sel = -1;
    N.routeChanged();
  };
  /** Punkte der Route als Ziele (bei Rundkurs zurück zum ersten Punkt) */
  function routeGoals() {
    const g = RT.pts.map((p, i) => Object.assign({}, p, { wp: i }));
    if (RT.loop && g.length > 1) g.push(Object.assign({}, g[0], { wp: 0 }));
    return g;
  }
  /** Gesamtpfad planen und anzeigen (ohne zu fahren) */
  N.routePlan = function () {
    if (!RT.pts.length) return FD.toast('Keine Wegpunkte gesetzt', 'warn');
    const g = routeGoals();
    return N.planOnly(g[g.length - 1], g.slice(0, -1));
  };
  /** Route abfahren: 'pass' = ein durchgehender Pfad über alle Punkte (Ausrichtung nur am letzten Punkt),
   *  'stop' = jeden Punkt einzeln anfahren, dort anhalten und ausrichten; opts wie bei N.go (straight, heading) */
  N.routeRun = function (opts) {
    if (!RT.pts.length) return FD.toast('Keine Wegpunkte gesetzt', 'warn');
    N.cancel();
    RT.running = true;
    RT.laps = 0;
    const g = routeGoals();
    const done = (ok) => {
      RT.running = false;
      if (ok) N.msg = 'Route abgefahren';
      FD.emit('route');
    };
    if (RT.mode === 'stop') {
      const step = (k) => {
        if (!RT.running) return;
        if (k >= g.length) {
          RT.laps++;
          if (RT.loop && g.length > 2) return step(1); // nächste Runde ab Punkt 2 (der Roboter steht auf Punkt 1)
          return done(true);
        }
        RT.cur = g[k].wp;
        FD.emit('route');
        N.go(g[k], (ok) => (ok ? setTimeout(() => step(k + 1), 300) : done(false)), opts);
      };
      step(0);
    } else {
      const lap = (first) => {
        if (!RT.running) return;
        const gg = first ? g : g.slice(1); // weitere Runden beginnen hinter Punkt 1 (dort steht der Roboter)
        RT.cur = gg[0].wp;
        FD.emit('route');
        N.go(
          gg[gg.length - 1],
          (ok) => {
            if (!ok || !RT.loop || g.length < 3) return done(ok);
            RT.laps++;
            setTimeout(() => lap(false), 300);
          },
          Object.assign({}, opts, { via: gg.slice(0, -1) })
        );
      };
      lap(true);
    }
  };
  FD.on('world', () => N.routeLoad());
  /** Rundfahrt über mehrere Ziele */
  N.goSeq = function (goals, loop) {
    if (!goals.length) return;
    N.cancel();
    N.loop = !!loop;
    N.queue = goals.slice(1);
    if (loop) N.queue.push(goals[0]);
    N.go(goals[0]);
  };
  /** Andocken: Anfahrpose vor der Station, dann langsam rückwärts mit stummgeschalteten Schutzfeldern */
  N.dock = function (cb) {
    const ch = W.charger;
    if (!ch) return FD.toast('In diesem Szenario gibt es keine Ladestation', 'warn');
    const d = ch.dock;
    const pre = { x: d.x + Math.cos(d.th) * 0.9, y: d.y + Math.sin(d.th) * 0.9, th: d.th, name: 'Vor Ladestation' };
    N.go(pre, (ok) => {
      if (!ok) return cb && cb(false);
      N.goal = Object.assign({}, d, { name: 'Ladestation' });
      N.state = 'dock';
      N.cb = cb || null;
      FD.sim.safety.muted = true;
    });
  };

  // ------------------------------------------------------------------
  // Regler (holonomer Pure Pursuit) – Aufruf in jedem Simulationsschritt
  // ------------------------------------------------------------------
  N.tick = function (dt) {
    const S = FD.sim;
    if (!N.active() || S.estop) return;
    const pose = FD.loc.pose(srcNow());
    const cfg = N.cfg;
    if (N.state === 'dock') {
      const g = N.goal;
      const c = Math.cos(pose.th),
        s = Math.sin(pose.th);
      const ex = g.x - pose.x,
        ey = g.y - pose.y;
      const bx = c * ex + s * ey,
        by = -s * ex + c * ey;
      const eth = FD.wrapPi(g.th - pose.th);
      if (Math.hypot(ex, ey) < 0.01 && Math.abs(eth) < 0.01) {
        S.safety.muted = false;
        N.msg = 'Angedockt';
        return finish(true);
      }
      const v = Math.min(0.08, Math.hypot(bx, by) * 1.5 + 0.005);
      const n = Math.hypot(bx, by) || 1;
      S.setBaseCmd((bx / n) * v, (by / n) * v, FD.clamp(2 * eth, -0.3, 0.3), 'nav');
      if (S.bump) {
        N.state = 'fail';
        N.msg = 'Andocken fehlgeschlagen (Kollision)';
        S.safety.muted = false;
        finish(false);
      }
      return;
    }
    const path = N.path;
    if (!path || !path.length) return;
    // nächster Pfadpunkt (nur vorwärts suchen)
    let best = N.idx,
      bd = Infinity;
    for (let k = N.idx; k < Math.min(path.length, N.idx + 80); k++) {
      const d = Math.hypot(path[k][0] - pose.x, path[k][1] - pose.y);
      if (d < bd) {
        bd = d;
        best = k;
      }
    }
    N.idx = best;
    N.crossErr = bd;
    // Zwischenpunkte der Route: erreicht, sobald der Pfadindex die Marke passiert (oder der Punkt nahe ist)
    while (N.via.length && N.viaMarks.length && (best >= N.viaMarks[0] - 2 || Math.hypot(N.via[0].x - pose.x, N.via[0].y - pose.y) < 0.15)) {
      N.via.shift();
      N.viaMarks.shift();
      if (N.route.running) {
        N.route.cur = N.via.length ? N.via[0].wp : N.goal.wp;
        FD.emit('route');
      }
    }
    const goal = N.goal;
    // solange Zwischenpunkte offen sind, zählt die Restlänge des Pfades (Rundkurs: Ziel = Startpunkt)
    const dGoal = N.via.length ? Math.max(0.6, (path.length - 1 - best) * 0.05) : Math.hypot(goal.x - pose.x, goal.y - pose.y);
    let vx = 0,
      vy = 0,
      w = 0;
    const thGoal = goal.th != null ? goal.th : pose.th;
    const heading = (N.opts && N.opts.heading) || cfg.heading;
    if (N.state === 'drive') {
      // Vorausschaupunkt
      let k = best,
        acc = 0;
      while (k < path.length - 1 && acc < cfg.ld) {
        acc += Math.hypot(path[k + 1][0] - path[k][0], path[k + 1][1] - path[k][1]);
        k++;
      }
      N.look = path[k];
      const dx = path[k][0] - pose.x,
        dy = path[k][1] - pose.y;
      const dn = Math.hypot(dx, dy) || 1;
      const vmax = Math.min(cfg.vmax, C.tmr.vmax * S.vScale);
      const v = Math.min(vmax, Math.sqrt(2 * 0.6 * C.tmr.amax * dGoal) + 0.03);
      const c = Math.cos(pose.th),
        s = Math.sin(pose.th);
      const gx = (dx / dn) * v,
        gy = (dy / dn) * v;
      vx = c * gx + s * gy;
      vy = -s * gx + c * gy;
      let thDes = pose.th;
      if (heading === 'interp' && N.pathTh) thDes = N.pathTh[Math.min(N.pathTh.length - 1, best + 4)]; // ≈ 20 cm voraus
      else if (heading === 'path' && dGoal > 0.5) thDes = Math.atan2(dy, dx);
      else if (heading === 'goal' && N.via.length && N.via[0].th != null) thDes = N.via[0].th; // Ausrichtung des nächsten Wegpunkts
      else if (heading === 'goal' || dGoal <= 0.5) thDes = thGoal;
      w = FD.clamp(cfg.kth * FD.wrapPi(thDes - pose.th), -C.tmr.wmax, C.tmr.wmax);
      // große Kursabweichung: erst drehen (sonst schwenkt die lange Seite aus)
      if (heading === 'path' && Math.abs(FD.wrapPi(thDes - pose.th)) > 1.0 && dGoal > 0.5) {
        vx *= 0.2;
        vy *= 0.2;
      }
      if (dGoal < cfg.tolP) N.state = 'rotate';
    }
    if (N.state === 'rotate') {
      const eth = FD.wrapPi(thGoal - pose.th);
      const c = Math.cos(pose.th),
        s = Math.sin(pose.th);
      const ex = goal.x - pose.x,
        ey = goal.y - pose.y;
      vx = 0.8 * (c * ex + s * ey);
      vy = 0.8 * (-s * ex + c * ey);
      w = FD.clamp(cfg.kth * eth, -0.8, 0.8);
      if (Math.abs(w) < 0.06 && Math.abs(eth) > cfg.tolTh * 0.5) w = 0.06 * Math.sign(eth);
      if (Math.abs(eth) < cfg.tolTh && dGoal < cfg.tolP * 1.5) {
        N.msg = 'Ziel erreicht';
        return finish(true);
      }
    }
    S.setBaseCmd(vx, vy, w, 'nav');
    // Blockade (Schutzfeld oder Kollision) → warten, dann mit lokaler Kostenkarte neu planen
    if (N.grid) return; // realer Roboter auf SLAM-Karte: Schutzfelder wirken am Roboter (nanoScan3), nicht in der Simulation
    if (S.safety.state === 'schutz' || S.bump) N.blockedT += dt;
    else N.blockedT = Math.max(0, N.blockedT - dt);
    if (N.blockedT > 2.0) {
      N.blockedT = 0;
      N.replans++;
      if (N.replans > 4) {
        N.state = 'fail';
        N.msg = 'Weg dauerhaft blockiert';
        FD.toast('Navigation abgebrochen: Weg blockiert', 'err');
        return finish(false);
      }
      N.msg = 'Blockiert – plane neu (' + N.replans + ')';
      replan(dynamicObstacles(pose));
    }
  };
})();
