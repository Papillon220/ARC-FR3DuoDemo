/* MobileFR3DuoSim – Mobile Manipulation: Grundposen, Greifposen, Basisplatzierung, Erreichbarkeitskarte, Ablaufsteuerung */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const K = FD.kin,
    M4 = FD.M4,
    V = FD.V3,
    W = FD.world;

  // ------------------------------------------------------------------
  // Grundposen (per IK berechnet, Basis im Ursprung, Spine nominal)
  // ------------------------------------------------------------------
  const P = (FD.poses = { home: {}, carry: {}, up: {} });
  /** Greifer senkrecht nach unten, um die Hochachse gedreht */
  P.down = (p, yaw) => M4.mul(M4.trans(p[0], p[1], p[2]), M4.mul(M4.rotZ(yaw || 0), M4.rotY(Math.PI)));
  // linker Arm; rechter Arm gespiegelt (q1, q3, q5, q7 mit umgekehrtem Vorzeichen). Gefunden per IK mit Zufallsstartwerten,
  // bewertet nach Abstand zu den Gelenkgrenzen und Manipulierbarkeit (TCP senkrecht nach unten)
  const HOME_L = [-0.5828, 1.0838, 1.1909, -2.4305, -0.8247, 3.0627, -1.8238]; // TCP (0,95 | ±0,25 | 0,85) m im TMR-KS
  // q7 um −π gegenüber der IK-Lösung gedreht (Greifer ist π-symmetrisch): sonst liegt die Transportpose 3,5 rad in q7 von
  // der Grundstellung entfernt und jeder Wechsel kostet eine fast volle Drehung um die Greiferachse
  const CARRY_L = [-1.1196, 1.4061, 1.985, -2.666, 2.256, 3.8679, 1.7216 - Math.PI]; // TCP (0,80 | ±0,28 | 1,05) m
  const mirror = (q) => q.map((v, i) => (i % 2 === 0 ? -v : v));
  P.compute = function () {
    P.home = { L: HOME_L.slice(), R: mirror(HOME_L) };
    P.carry = { L: CARRY_L.slice(), R: mirror(CARRY_L) };
    P.up = { L: [0, 0, 0, -0.16, 0, Math.PI / 2, Math.PI / 4], R: [0, 0, 0, -0.16, 0, Math.PI / 2, -Math.PI / 4] };
    P.ready = { L: C.qHome.slice(), R: mirror(C.qHome) };
  };
  P.get = (name, side) => (P[name] ? P[name][side] : null) || C.qHome;

  // ------------------------------------------------------------------
  // Greifplanung
  // ------------------------------------------------------------------
  /** Gier-Winkel des Objekts (um z) */
  const yawOf = (T) => Math.atan2(T[4], T[0]);
  /** Greifer-Gier passend zu den Objektkanten, möglichst nah an der Armrichtung (schont Gelenk 7) */
  function graspYaw(o, base, side) {
    const y0 = yawOf(o.T);
    const sym = FD.sim.twoArm(o) ? Math.PI : Math.PI / 2;
    const pref = base.th + (side === 'L' ? 0.25 : -0.25);
    let best = y0,
      bd = Infinity;
    for (let k = -4; k <= 4; k++) {
      const y = y0 + k * sym;
      const d = Math.abs(FD.wrapPi(y - pref));
      if (d < bd) {
        bd = d;
        best = y;
      }
    }
    return best;
  }
  /** Greifpose (Welt) für ein Objekt bzw. einen Griff des Tabletts */
  FD.grasp = {
    pose(o, side, base, lift) {
      const gps = FD.sim.graspPoints(o);
      let gp = gps[0];
      if (gps.length > 1) {
        // Tablett, Kiste: Griff auf der Seite des Arms (im TMR-KS links/rechts)
        const Tb = M4.inv(K.baseT(base));
        const ys = gps.map((g) => M4.apply(Tb, M4.apply(o.T, g))[1]);
        gp = side === 'L' ? gps[ys[0] > ys[1] ? 0 : 1] : gps[ys[0] > ys[1] ? 1 : 0];
      }
      const p = M4.apply(o.T, gp);
      // Tablett, Kiste: Backen schließen quer zum Griff (Griffachse = lokale y-Achse)
      const two = FD.sim.twoArm(o);
      const yaw = two ? yawOf(o.T) + Math.PI / 2 : graspYaw(o, base, side);
      const yawFix = two ? nearestYaw(yaw, base.th, Math.PI) : yaw;
      return P.down([p[0], p[1], p[2] + (lift || 0)], yawFix);
    },
  };
  function nearestYaw(y, pref, sym) {
    let best = y,
      bd = Infinity;
    for (let k = -4; k <= 4; k++) {
      const c = y + k * sym;
      const d = Math.abs(FD.wrapPi(c - pref));
      if (d < bd) (bd = d), (best = c);
    }
    return best;
  }
  /** Ablagepose auf einer Fläche für ein gehaltenes Objekt (Objektmitte über dem Ziel) */
  FD.grasp.placePose = function (o, side, base, p, lift) {
    const Trel = o.held && o.held[side] ? o.held[side] : M4.I();
    // gewünschte Objektlage: aufrecht, Gier wie jetzt
    const To = M4.mul(M4.trans(p[0], p[1], p[2] + o.size[2] / 2 + 0.004 + (lift || 0)), M4.rotZ(yawOf(o.T)));
    return M4.mul(To, M4.inv(Trel));
  };

  /** IK mit mehreren Startwerten; mode 'arm' oder 'spine' */
  function solve(side, T, base, s, seed, mode) {
    const seeds = [seed, P.get('carry', side), P.get('home', side), C.qHome, K.qMid].filter(Boolean);
    let best = null;
    for (const q of seeds) {
      const r = K.ik({ side, target: T, q, s, base, mode: mode || 'arm', iters: 150, rest: P.get('home', side) });
      if (r.ok) {
        const st = { qL: side === 'L' ? r.q : FD.sim.arm.L.qc, qR: side === 'R' ? r.q : FD.sim.arm.R.qc, s: r.s, base };
        const col = FD.sim.allCollisions(st);
        r.col = col;
        if (!col.length) return r;
      }
      if (!best || r.ep < best.ep) best = r;
    }
    return Object.assign(best || {}, { ok: false });
  }
  FD.grasp.solve = solve;

  /** Gelenkraum-Gerade q0 → q1 (so fährt der PTP-MotionGenerator) bei Spine-Hub s kollisionsfrei? (Sicherheitsabstand 5 mm) */
  function pathFree(side, q0, q1, s, base, margin) {
    const other = side === 'L' ? FD.sim.arm.R.qc : FD.sim.arm.L.qc;
    // Verlauf des PTP-MotionGenerators abtasten (synchronisiert, aber je Gelenk eigene Beschleunigungsphasen – nicht
    // exakt gerade im Gelenkraum)
    const gen = FD.traj.motionGenerator(q0.slice(), q1.slice(), 0.5);
    // fein genug, dass auch eine 12-mm-Kistenwand nicht zwischen zwei Abtastpunkten liegt (≤ 0,02 rad je Gelenk)
    const n = Math.max(20, Math.ceil(Math.max(...q1.map((v, i) => Math.abs(v - q0[i]))) / 0.02));
    for (let k = 1; k <= n; k++) {
      const q = gen.at((gen.duration * k) / n);
      const st = { qL: side === 'L' ? q : other, qR: side === 'R' ? q : other, s, base };
      if (K.checkCollisions(st, margin || 0.005).length || FD.sim.envCollisions(st, 0.01).length) return false;
    }
    return true;
  }
  FD.grasp.pathFree = pathFree;
  FD.grasp.linFree = (...a) => linFree(...a);
  /**
   * LIN-Bewegung T0 → T1 so nachrechnen, wie sie der Player ausführt (kartesische Interpolation, IK je Stützpunkt mit
   * Startwert vom vorigen), auf Kollision (Abstand 10 mm) und Konfigurationssprünge prüfen → Gelenkwinkel am Ziel oder null
   */
  function linFree(side, q0, T0, T1, s, base) {
    const other = side === 'L' ? FD.sim.arm.R.qc : FD.sim.arm.L.qc;
    let q = q0,
      pPrev = M4.pos(T0);
    // der Player rechnet je Simulationsschritt (5 ms) 20 IK-Iterationen – die Nullraum-Rückführung zur Starthaltung wirkt
    // dort sehr oft; 60 Stützpunkte × 60 Iterationen bilden die Armhaltung entlang der Geraden ausreichend genau nach
    const n = 60;
    for (let k = 1; k <= n; k++) {
      const Tg = FD.traj.interpPose(T0, T1, FD.traj.quintic(k / n));
      const r = K.ik({ side, target: Tg, q, s, base, iters: 60, rest: q0 }); // wie der LIN-Player
      if (!r.ok && r.ep > 0.01) return null;
      // Konfigurationssprung (z. B. an einer Gelenkgrenze): der Arm folgt mit begrenzter Gelenkgeschwindigkeit und
      // verlässt dabei die Gerade. Bewegung im Nullraum (TCP bleibt) ist erlaubt – geprüft wird die TCP-Lage auf halbem
      // Weg zwischen den Gelenkstellungen gegen die Mitte des Geradenstücks
      const pk = M4.pos(Tg);
      const qm = q.map((v, i) => (v + r.q[i]) / 2);
      if (V.dist(M4.pos(K.chain(side, qm, s, base)[9]), V.scale(V.add(pPrev, pk), 0.5)) > 0.01) return null;
      pPrev = pk;
      q = r.q;
      const st = { qL: side === 'L' ? q : other, qR: side === 'R' ? q : other, s, base };
      if (K.checkCollisions(st, 0.01).length || FD.sim.envCollisions(st, 0.01).length) return null;
    }
    return q;
  }
  /**
   * IK für eine PTP-Zielpose, bei der auch der Weg dorthin frei ist. sIk = Hub der Zielpose, sRun = Hub während der
   * Bewegung (Weg wird bei beiden geprüft); followTs = anschließende LIN-Ziele (werden wie vom Player nachgerechnet).
   * sym = Symmetriewinkel um die Greiferachse (Würfel π/2, Robotiq-Greifer π): alle gleichwertigen Gierlagen werden
   * versucht und die Lösung mit dem kürzesten Gelenkweg gewählt (Handgelenk q7 doppelt gewichtet) – ohne das liefert
   * die IK je nach Startwert Lösungen, für die sich der Greifer fast einmal ganz um seine Achse dreht.
   * Ergebnis: IK-Ergebnis mit rot (gewählte Drehung um die Greiferachse, auf T und followTs anzuwenden)
   */
  /** feste pseudozufällige Störungen der Startwerte (reproduzierbare Planung statt Math.random) */
  const SEED_OFFSETS = (() => {
    let x = 12345;
    const rnd = () => ((x = (x * 1103515245 + 12345) % 2147483648) / 2147483648 - 0.5) * 1.2;
    return [0, 1, 2, 3].map(() => [0, 1, 2, 3, 4, 5, 6].map(rnd));
  })();
  FD.grasp.solvePath = function (side, T, base, sIk, sRun, followTs, sym) {
    const q0 = FD.sim.arm[side].qc.slice();
    const rots = [0];
    if (sym) for (let r = sym; r < 2 * Math.PI - 1e-6; r += sym) rots.push(r, -r);
    const seeds = [q0, P.get('home', side), P.get('carry', side), C.qHome, K.qMid];
    for (const d of SEED_OFFSETS) seeds.push(P.get('home', side).map((v, i) => v + d[i]));
    const cands = [];
    const why = { ik: 0, col: 0, weg: 0, lin: 0 }; // Gründe für verworfene Kandidaten (Diagnose: FD.grasp.lastWhy)
    FD.grasp.lastWhy = why;
    for (const rot of [...new Set(rots.map((r) => +FD.wrapPi(r).toFixed(6)))]) {
      const Tr = M4.mul(T, M4.rotZ(rot));
      for (const seed of seeds) {
        const r = K.ik({ side, target: Tr, q: seed, s: sIk, base, mode: 'arm', iters: 150, rest: q0 });
        if (!r.ok) {
          why.ik++;
          continue;
        }
        const st = { qL: side === 'L' ? r.q : FD.sim.arm.L.qc, qR: side === 'R' ? r.q : FD.sim.arm.R.qc, s: sIk, base };
        if (FD.sim.allCollisions(st).length) {
          why.col++;
          continue;
        }
        const cost = r.q.reduce((a, v, i) => a + Math.abs(v - q0[i]) * (i === 6 ? 2 : 1), 0);
        cands.push(Object.assign(r, { rot, cost }));
      }
    }
    cands.sort((a, b) => a.cost - b.cost);
    for (const r of cands) {
      if (!pathFree(side, q0, r.q, sRun, base) || !pathFree(side, q0, r.q, sIk, base)) {
        why.weg++;
        continue;
      }
      // Folgeposen (z. B. LIN-Absenken auf Greif-/Ablagepose) von dieser Armstellung aus erreichbar und frei?
      let q = r.q,
        Tc = K.chain(side, q, sIk, base)[9],
        ok = true;
      for (const Tf of followTs || []) {
        const Tfr = M4.mul(Tf, M4.rotZ(r.rot));
        q = linFree(side, q, Tc, Tfr, sIk, base);
        if (!q) {
          ok = false;
          break;
        }
        Tc = Tfr;
      }
      if (ok) return r;
      why.lin++;
    }
    // kein Weg ohne Sicherheitsabstand: wenigstens eine kollisionsfreie Zielpose (Reflex fängt den Rest ab)
    return cands.length ? Object.assign(cands[0], { pathWarn: true }) : { ok: false, rot: 0 };
  };

  /** Drehfreiheit: 0,3 m hinter der Basispose kann der TMR auf der Stelle drehen (Umkreis + Schutzfeld frei) */
  FD.grasp.turnFree = (b) => W.dist(b.x - 0.3 * Math.cos(b.th), b.y - 0.3 * Math.sin(b.th), 'dNav') > Math.hypot(C.tmr.L, C.tmr.W) / 2 + 0.06;

  /** vordere Ecken der Basis in Pose b mindestens 0,1 m von Hindernissen der Scan-Ebene entfernt (Schutzfeld löst nicht aus) */
  FD.grasp.cornersClear = function (b) {
    const c = Math.cos(b.th),
      s = Math.sin(b.th);
    for (const sy of [-1, 1]) {
      const u = C.tmr.L / 2,
        v = (sy * C.tmr.W) / 2;
      if (W.dist(b.x + c * u - s * v, b.y + s * u + c * v, 'dScan') < 0.1) return false;
    }
    return true;
  };

  /** günstige Spine-Stellung: Schulter etwa 0,4 m über dem Greifpunkt */
  FD.grasp.spineFor = (z) => FD.clamp(z + 0.4 - C.spine.j2Min, 0, C.spine.stroke);

  /**
   * Basisplatzierung: Kandidaten vor der Kante der Fläche, auf der das Objekt liegt; bewertet über IK-Erfolg und Manipulierbarkeit
   * Ergebnis: { base, s, side, w } oder null
   */
  FD.grasp.placeBase = function (target, sideSel, opts) {
    opts = opts || {};
    const surf = W.surfaceAt(target[0], target[1], target[2]);
    const S = FD.sim;
    const cands = [];
    const sides = sideSel === 'LR' ? ['L'] : sideSel ? [sideSel] : ['L', 'R'];
    const edges = [];
    if (surf) {
      const c = Math.cos(surf.rot),
        s = Math.sin(surf.rot);
      for (const [nx, ny, half] of [
        [1, 0, surf.w / 2],
        [-1, 0, surf.w / 2],
        [0, 1, surf.d / 2],
        [0, -1, surf.d / 2],
      ]) {
        const wx = c * nx - s * ny,
          wy = s * nx + c * ny;
        // Abstand Objekt → Kante
        const dObj = half - ((target[0] - surf.x) * wx + (target[1] - surf.y) * wy);
        edges.push({ wx, wy, dObj, dBase: Math.hypot(target[0] + wx * (dObj + C.tmr.L / 2) - S.base.x, target[1] + wy * (dObj + C.tmr.L / 2) - S.base.y) });
      }
      edges.sort((a, b) => a.dObj - b.dObj);
      // nahezu gleich nahe Kanten (±10 cm): die vom Roboter aus nähere zuerst
      const near = edges.filter((e) => e.dObj < edges[0].dObj + 0.1).sort((a, b) => a.dBase - b.dBase);
      edges.splice(0, near.length, ...near);
    } else edges.push({ wx: -Math.cos(S.base.th), wy: -Math.sin(S.base.th), dObj: 0 });
    for (const e of edges.slice(0, 2)) {
      if (e.dObj > 0.75) continue;
      const th = Math.atan2(-e.wy, -e.wx);
      for (const side of sides) {
        const lat0 = sideSel === 'LR' ? 0 : side === 'L' ? 0.2 : -0.2;
        for (const lat of [lat0, lat0 * 0.5, lat0 * 1.5])
          for (const gap of [0.03, 0.08, 0.15]) {
            // Abstand der TMR-Mitte zum Objekt entlang der Kantennormalen
            const along = e.dObj + C.tmr.L / 2 + gap;
            // Objekt soll im TMR-KS bei y = lat liegen
            const b = { x: target[0] + e.wx * along + Math.sin(th) * lat, y: target[1] + e.wy * along - Math.cos(th) * lat, th };
            if (S.baseCollision(b)) continue;
            // vom Lidar gesehene Front (z. B. Schrank) näher als das Schutzfeld → Anfahrt würde gestoppt
            if (W.dist(b.x + Math.cos(th) * C.tmr.L / 2, b.y + Math.sin(th) * C.tmr.L / 2, 'dScan') < 0.08) continue;
            // dto. an den vorderen Ecken (z. B. Tischbein an der Tischecke beim seitlichen Heranfahren)
            if (!FD.grasp.cornersClear(b)) continue;
            if (sideSel === 'LR') {
              // zweiarmig: Griffachse (Objekt-x) quer zur Fahrtrichtung, sonst kreuzen sich die Arme; danach mit der Last wegdrehen können
              const o = opts.obj;
              if (o && Math.abs(o.T[0] * Math.cos(th) + o.T[4] * Math.sin(th)) > 0.5) continue;
              if (!FD.grasp.turnFree(b)) continue;
            }
            cands.push({ base: b, side, edge: e });
          }
      }
    }
    let best = null;
    for (const c of cands) {
      if (best && c.edge !== best.edge) break; // objektnächste Kante mit gültiger Pose bevorzugen
      const s = FD.grasp.spineFor(target[2]);
      const o = opts.obj;
      const T = o ? FD.grasp.pose(o, c.side, c.base, 0) : P.down(target, c.base.th);
      const Tpre = o ? FD.grasp.pose(o, c.side, c.base, 0.12) : P.down([target[0], target[1], target[2] + 0.12], c.base.th);
      const r = solve(c.side, T, c.base, s, P.get('home', c.side), 'spine');
      if (!r.ok) continue;
      const r2 = solve(c.side, Tpre, c.base, r.s, r.q, 'arm');
      if (!r2.ok) continue;
      if (sideSel === 'LR') {
        const r3 = solve('R', FD.grasp.pose(o, 'R', c.base, 0), c.base, r.s, P.get('home', 'R'), 'arm');
        if (!r3.ok) continue;
      }
      const w = K.manipulability(K.jacobian(K.chain(c.side, r.q, r.s, c.base)));
      if (!best || w > best.w) best = { base: c.base, s: r.s, side: c.side, w, q: r.q, edge: c.edge };
    }
    return best;
  };

  /**
   * Erreichbarkeitskarte (inverse Reachability) um einen Zielpunkt: Basispositionen auf einem Raster,
   * Orientierung so, dass der gewählte Arm auf das Ziel zeigt; Wert = Manipulierbarkeit (0 = nicht erreichbar / Kollision)
   */
  FD.grasp.reachMap = function (target, side, opts) {
    opts = opts || {};
    const R = opts.radius || 1.3,
      step = opts.step || 0.1;
    const cells = [];
    const s = opts.s != null ? opts.s : FD.grasp.spineFor(target[2]);
    const sg = side === 'L' ? 1 : -1;
    let wMax = 0;
    const t0 = performance.now();
    for (let dx = -R; dx <= R + 1e-9; dx += step)
      for (let dy = -R; dy <= R + 1e-9; dy += step) {
        const d = Math.hypot(dx, dy);
        if (d > R || d < 0.35) continue;
        const x = target[0] + dx,
          y = target[1] + dy;
        // TMR blickt zum Ziel, seitlich um den Armversatz verschoben
        const th = Math.atan2(-dy, -dx) - sg * Math.atan2(0.25, Math.max(0.3, d));
        const b = { x, y, th };
        let w = 0,
          coll = false;
        if (FD.sim.baseCollision(b) || W.dist(x, y, 'dNav') < FD.nav.cfg.rInsc) coll = true; // auch: Navigation käme nicht hin
        else {
          const r = K.ik({ side, target: P.down(target, th), q: P.get('home', side), s, base: b, iters: 60, rest: P.get('home', side) });
          if (r.ok) {
            const st = { qL: side === 'L' ? r.q : P.get('carry', 'L'), qR: side === 'R' ? r.q : P.get('carry', 'R'), s, base: b };
            if (!FD.sim.allCollisions(st).length) w = K.manipulability(K.jacobian(K.chain(side, r.q, s, b)));
          }
        }
        if (w > wMax) wMax = w;
        cells.push({ x, y, th, w, coll });
      }
    return { cells, wMax, step, target, side, s, ms: performance.now() - t0 };
  };

  // ------------------------------------------------------------------
  // Ablaufsteuerung (Schrittkette)
  // ------------------------------------------------------------------
  const T = (FD.task = { steps: [], i: -1, running: false, name: '', status: '', log: [], t: 0 });
  const bothSides = (side) => (side === 'LR' ? ['L', 'R'] : [side]);
  // Zwilling: nächster Schritt erst, wenn auch der reale Arm angekommen ist
  const twinBusy = (side) => !!(FD.twin && FD.twin.armBusy && FD.twin.armBusy(side));

  T.run = function (name, steps) {
    T.stop(true);
    T.name = name;
    T.steps = steps.map((s) => Object.assign({ state: 'offen' }, s));
    T.i = -1;
    T.running = true;
    T.log = [];
    T.next();
    FD.emit('task');
  };
  T.stop = function (silent) {
    const was = T.running;
    T.running = false;
    if (was) {
      FD.nav.cancel();
      for (const side of C.arms) FD.sim.stopPlayer(side);
      if (!silent) {
        T.status = 'abgebrochen';
        if (T.steps[T.i]) T.steps[T.i].state = 'abgebrochen';
      }
      FD.emit('task');
    }
  };
  function fail(msg) {
    const st = T.steps[T.i];
    if (st) st.state = 'Fehler';
    T.status = 'Fehler: ' + msg;
    T.running = false;
    T.log.push('✗ ' + msg);
    FD.nav.cancel();
    FD.toast(T.name + ': ' + msg, 'err');
    FD.emit('task');
  }
  T.next = function () {
    if (T.i >= 0 && T.steps[T.i]) T.steps[T.i].state = 'erledigt';
    T.i++;
    if (T.i >= T.steps.length) {
      T.running = false;
      T.status = 'fertig';
      FD.emit('task');
      FD.emit('taskdone', T.name);
      return;
    }
    const st = T.steps[T.i];
    st.state = 'läuft';
    st.el = 0;
    T.status = st.label;
    FD.emit('task');
    try {
      start(st);
    } catch (e) {
      console.error(e);
      fail(e.message);
    }
  };
  function start(st) {
    const S = FD.sim;
    if (st.make) Object.assign(st, st.make(st) || {});
    if (st.error) return fail(st.error);
    switch (st.t) {
      case 'nav':
        FD.nav.go(typeof st.goal === 'function' ? st.goal() : st.goal, (ok) => (ok ? T.running && T.next() : T.running && fail(FD.nav.msg || 'Navigation fehlgeschlagen')));
        break;
      case 'dock':
        FD.nav.dock((ok) => (ok ? T.running && T.next() : T.running && fail('Andocken fehlgeschlagen')));
        break;
      case 'spine':
        S.setSpine(st.s);
        break;
      case 'ptp':
        for (const side of bothSides(st.side)) {
          const q = typeof st.q === 'string' ? P.get(st.q, side) : st.q[side] || st.q;
          S.playPTP(side, q, st.speed || 0.4);
        }
        break;
      case 'lin':
        for (const side of bothSides(st.side)) S.playLIN(side, st.T[side] || st.T, st.v || 0.08);
        break;
      case 'grip':
        for (const side of bothSides(st.side)) S.setGrip(side, st.w);
        break;
      case 'path': // Bahnen aus Gelenk-Stützstellen je Arm {L: {qs, dur}, R: …} (z. B. kartesische Geraden), gleichzeitig
        {
          const sides = Object.keys(st.paths);
          // realer Roboter: mehrere Arme als Gruppe -> twin_arms startet sie gemeinsam
          if (FD.twin && sides.length > 1) FD.twin.syncGroup = { id: 'g' + Date.now().toString(36) + Math.random().toString(36).slice(2, 6), n: sides.length };
          try {
            for (const side of sides) S.playPath(side, st.paths[side].qs, st.paths[side].dur, undefined, st.paths[side].segs);
          } finally {
            if (FD.twin) FD.twin.syncGroup = null;
          }
        }
        break;
      case 'fn':
        if (st.fn() === false) return fail(st.error || 'Schritt fehlgeschlagen');
        break;
    }
  }
  T.tick = function (dt) {
    if (!T.running) return;
    const S = FD.sim;
    const st = T.steps[T.i];
    if (!st || S.hold) return;
    if (S.estop || S.reflex) return fail(S.reflex ? 'Kollision (Reflex) – ' + S.reflex.a + ' / ' + S.reflex.b : 'Not-Halt');
    st.el += dt;
    let done = false;
    const kind = st.t;
    if (kind === 'spine') done = Math.abs(S.spine.s - st.s) < 0.002 && Math.abs(S.spine.v) < 0.005;
    else if (kind === 'ptp' || kind === 'lin') done = bothSides(st.side).every((side) => !S.players[side] && !twinBusy(side));
    else if (kind === 'path') done = Object.keys(st.paths).every((side) => !S.players[side] && !twinBusy(side));
    else if (kind === 'grip') {
      const closing = st.w < 0.01;
      done = bothSides(st.side).every((side) => {
        const a = S.arm[side];
        return closing ? a.held || Math.abs(a.grip - a.gripCmd) < 1e-4 : Math.abs(a.grip - a.gripCmd) < 1e-4;
      });
      if (done && closing && st.expect && !bothSides(st.side).every((side) => S.arm[side].held)) return fail('Objekt nicht gegriffen');
    } else if (kind === 'wait') done = st.el >= st.dur;
    else if (kind === 'fn') done = true;
    if (done) T.next();
  };
})();
