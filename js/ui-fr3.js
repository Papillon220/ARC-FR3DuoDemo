/* MobileFR3DuoSim – Reiter „FR3 Control“: kompaktes Bedienpult für Simulation und realen TMR (digitaler Zwilling)
 *
 * Links:  Verbindung & Totmann, Basis fahren (Direkt | Vorschau der Zielpose), Wegpunkte (Route), Spine, Arm-Demo
 * Rechts: Arm wählen + Greifer + Grundposen, Gelenke, kartesisch, Teach-In  (ersetzt in diesem Reiter das Panel „Umgebung“)
 * Alles ohne Scrollen auf einem Bildschirm ab ca. 1600 × 900. Befehle gehen im Zwilling-Modus zusätzlich an den
 * realen Roboter (js/twin.js); Totmann: Shift halten oder RB am Controller.
 */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const C = FD.config;
  const R2D = FD.R2D;

  let el = {};
  const S = () => FD.sim;

  // ---------------- Vorschau der Armkonfiguration (Gelenke und kartesisch) ----------------
  // Im Modus „Vorschau“ verändern Gelenkschieber und kartesisches Tippen nur eine Zielkonfiguration P.q (graue
  // Silhouette); „Config übernehmen“ prüft den Weg und fährt per PTP dorthin (im Zwilling auch den realen Roboter).
  const P = { on: false, q: { L: null, R: null }, jog: null, ikWarn: '', path: FD.store.get('fr3Path', 'ptp') };
  const pathSels = [];
  const PREV_GREY = 0x4b5563,
    PREV_RED = 0xe03131;
  const CART = { v: 0.08, w: 0.4 }; // m/s, rad/s beim Tippen der Vorschau
  const modeSegs = [],
    applyRows = [];
  // Vorschau-Zustand je Arm: dirty = Ziel vom Benutzer verändert (sonst folgt P.q der aktuellen Konfiguration),
  // ref = Konfiguration beim Beginn der Änderung (bewegt sich der Arm anderweitig, wird die Vorschau verworfen),
  // run = eigene, per „Config übernehmen“ gestartete Fahrt (Player-Objekt der Simulation)
  P.dirty = { L: false, R: false };
  P.ref = { L: null, R: null };
  P.run = { L: null, R: null };
  const qDiff = (x, y) => Math.max(...x.map((v, i) => Math.abs(v - y[i])));
  function markEdit(side) {
    if (!P.dirty[side]) {
      P.dirty[side] = true;
      P.ref[side] = S().arm[side].qc.slice();
    }
  }
  /** Vorschau eines Arms mit dem Ist-Zustand abgleichen (bei jedem UI-Update) */
  function syncPrev(side) {
    const Sm = S(),
      a = Sm.arm[side],
      pl = Sm.players[side];
    if (P.run[side]) {
      if (pl === P.run[side]) return; // eigene Fahrt läuft (auch bei losgelassenem Totmann) – Ziel bleibt sichtbar
      P.run[side] = null;
      // Ziel erreicht → Vorschau fertig; gestoppt/abgebrochen → unerreichtes Ziel bleibt grau stehen
      P.dirty[side] = !!P.q[side] && qDiff(P.q[side], a.qc) > 0.002;
      P.ref[side] = a.qc.slice();
    }
    if (P.dirty[side] && (pl || qDiff(a.qc, P.ref[side]) > 0.002)) {
      P.dirty[side] = false; // Arm wurde anderweitig bewegt (Kompakt, Home, Demo, Teach-In, Gamepad, Roboter …)
      P.ikWarn = '';
      FD.toast(`Vorschau ${side === 'L' ? 'links' : 'rechts'} verworfen – Arm wurde anderweitig bewegt`);
    }
    if (!P.dirty[side]) P.q[side] = a.qc.slice();
  }
  function setPreview(on) {
    P.on = on;
    P.q = { L: null, R: null };
    P.dirty = { L: false, R: false };
    P.run = { L: null, R: null };
    P.jog = null;
    P.ikWarn = '';
    if (on) for (const s of C.arms) P.q[s] = S().arm[s].qc.slice();
    for (const sg of modeSegs) sg.set(on ? 'preview' : 'direct');
    for (const r of applyRows) r.style.display = on ? '' : 'none';
    if (!on) for (const s of C.arms) FD.view.setGhost(s, null, 'prev');
  }
  const cartFrame = () => (U.cartCfg && U.cartCfg.frame) || 'base';
  const frameSegs = [];
  function frameSeg() {
    const sg = U.seg(
      [
        ['base', 'TMR', 'TMR-KS: x Längsrichtung (vorn), y Querrichtung (links), z oben'],
        ['world', 'Welt', 'Welt-KS der Simulation'],
        ['tool', 'Wkz', 'Werkzeug-KS (Greifer)'],
      ],
      cartFrame(),
      (v) => {
        if (U.cartCfg) U.cartCfg.frame = v;
        FD.store.set('cartFrame', v);
        FD.emit('cartFrame');
      }
    );
    frameSegs.push(sg);
    return sg;
  }
  function modeSeg() {
    const sg = U.seg(
      [
        ['direct', 'Direkt', 'Schieber und Tippen bewegen den Arm sofort'],
        ['preview', 'Vorschau', 'Schieber und Tippen verändern eine graue Zielkonfiguration; Übernahme mit „Config übernehmen“'],
      ],
      P.on ? 'preview' : 'direct',
      (v) => setPreview(v === 'preview')
    );
    modeSegs.push(sg);
    return sg;
  }
  function applyRow() {
    const info = h('span', { class: 'f3-small f3-pinfo' });
    const apply = U.btn('Config übernehmen', applyPreview, 'small primary f3-papply', 'Weg prüfen und den Arm per PTP in die Zielkonfiguration fahren (im Zwilling auch den realen Roboter)');
    const reset = U.btn('Zurücksetzen', () => {
      P.q[U.activeArm] = S().arm[U.activeArm].qc.slice();
      P.dirty[U.activeArm] = false;
      P.ikWarn = '';
    }, 'small', 'Vorschau auf die aktuelle Konfiguration setzen');
    const pathSel = U.sel(
      [
        ['ptp', 'PTP'],
        ['lin', 'LIN'],
      ],
      P.path,
      (v) => {
        P.path = v;
        FD.store.set('fr3Path', v);
        for (const s of pathSels) s.value = v;
      }
    );
    pathSel.title = 'Bahn zur Zielkonfiguration: PTP = Gerade im Gelenkraum, LIN = kartesische Gerade des TCP';
    pathSels.push(pathSel);
    const row = h('div', { class: 'row f3-row', style: { display: P.on ? '' : 'none' } }, apply, pathSel, reset, info);
    row._apply = apply;
    row._info = info;
    applyRows.push(row);
    return row;
  }
  /** Kartesisches Tippen der Vorschau im gewählten KS (TMR-KS, Welt-KS, Werkzeug – gemeinsam mit dem Reiter „Manuelle
   *  Steuerung“): Zielpose der Vorschau verschieben/drehen, IK ab der Vorschau-Konfiguration */
  function jogPreview(cart, rot, dt) {
    const Sm = S(),
      K = FD.kin,
      M4 = FD.M4;
    const side = U.activeArm;
    const q0 = P.q[side] || (P.q[side] = Sm.arm[side].qc.slice());
    const Tc = K.chain(side, q0, Sm.spine.cmd, Sm.base)[9];
    let d = cart.map((x) => x * CART.v * dt);
    let r = (rot || [0, 0, 0]).map((x) => x * CART.w * dt);
    const fr = cartFrame();
    if (fr !== 'world') {
      const Tf = fr === 'tool' ? Tc : K.baseT(Sm.base);
      d = M4.rotVec(Tf, d);
      r = M4.rotVec(Tf, r);
    }
    let Tg = new Float64Array(Tc);
    const ang = Math.hypot(r[0], r[1], r[2]);
    if (ang > 1e-9) {
      const k = r.map((x) => x / ang);
      const Rk = M4.I(),
        c = Math.cos(ang),
        s = Math.sin(ang),
        v = 1 - c;
      Rk[0] = k[0] * k[0] * v + c;
      Rk[1] = k[0] * k[1] * v - k[2] * s;
      Rk[2] = k[0] * k[2] * v + k[1] * s;
      Rk[4] = k[1] * k[0] * v + k[2] * s;
      Rk[5] = k[1] * k[1] * v + c;
      Rk[6] = k[1] * k[2] * v - k[0] * s;
      Rk[8] = k[2] * k[0] * v - k[1] * s;
      Rk[9] = k[2] * k[1] * v + k[0] * s;
      Rk[10] = k[2] * k[2] * v + c;
      Tg = M4.mul(Rk, Tg);
      Tg[3] = Tc[3];
      Tg[7] = Tc[7];
      Tg[11] = Tc[11];
    }
    Tg[3] += d[0];
    Tg[7] += d[1];
    Tg[11] += d[2];
    const res = K.ik({ side, target: Tg, q: q0, s: Sm.spine.cmd, base: Sm.base, mode: 'arm', iters: 30, rest: q0 });
    if (res.ep < 0.0005 && res.eo < 0.01) {
      markEdit(side);
      P.q[side] = K.clampQ(res.q);
      P.ikWarn = '';
    } else P.ikWarn = 'Ziel nicht erreichbar (Arbeitsraum/Gelenkgrenze)';
  }
  // Tastatur (Pfeile, Bild↑/↓) im Vorschau-Modus auf die Vorschau umlenken
  U.cartPreviewJog = (cart, dt) => {
    if (!P.on || U.active !== 'fr3') return false;
    jogPreview(cart, null, dt);
    return true;
  };
  FD.on('frame', (dt) => {
    if (P.on && P.jog && !S().paused) jogPreview(P.jog.c, P.jog.r, dt);
  });
  function applyPreview() {
    const side = U.activeArm,
      q = P.q[side];
    if (!q) return;
    const Sm = S();
    const q0 = Sm.arm[side].qc.slice();
    if (Math.max(...q.map((x, i) => Math.abs(x - q0[i]))) < 0.002) return FD.toast('Vorschau entspricht der aktuellen Konfiguration');
    if (Sm.estop || Sm.reflex) return FD.toast('Erst Not-Halt bzw. Reflex quittieren', 'warn');
    const who = `${side === 'L' ? 'linker' : 'rechter'} Arm fährt${FD.twin && FD.twin.active() ? ' (Simulation und Roboter, Totmann halten)' : ''}`;
    if (P.path === 'lin') {
      const r = linPath(side, q0, q);
      if (!r.ok) return FD.toast('LIN nicht möglich: ' + r.reason, 'err');
      P.q[side] = r.qs[r.qs.length - 1].slice(); // Endkonfiguration der Geraden (Redundanz) als neue Vorschau
      Sm.playPath(side, r.qs, r.dur); // im Zwilling geht dieselbe Stützstellenfolge an den Roboter
      P.run[side] = Sm.players[side] || null;
      return FD.toast(`LIN übernommen (${(r.len * 1000).toFixed(0)} mm, ${r.qs.length} Stützstellen) – ${who}`, 'ok');
    }
    if (FD.armdemo && !FD.armdemo.pathFree(side, q0, q)) return FD.toast('Config nicht übernommen: Weg dorthin nicht kollisionsfrei', 'err');
    Sm.playPTP(side, q.slice(), 0.15); // ≈ 0,3 rad/s; im Zwilling geht derselbe Gelenkzielbefehl an den Roboter
    P.run[side] = Sm.players[side] || null;
    FD.toast('Config übernommen (PTP) – ' + who, 'ok');
  }
  /**
   * Kartesische Gerade von der aktuellen zur Ziel-Pose als Gelenk-Stützstellen: TCP-Pose linear (Orientierung über
   * den Drehvektor) alle ≤ 1 cm bzw. ≤ 3°, IK jeweils ab der vorigen Stützstelle (gleiche Armhaltung), Prüfung auf
   * Erreichbarkeit, Konfigurationssprünge und Kollision zwischen den Stützstellen.
   */
  const LIN = { v: 0.1, w: 0.5, step: 0.01, rstep: 0.05 };
  function linPath(side, q0, qT) {
    const Sm = S(),
      K = FD.kin,
      M4 = FD.M4;
    const T0 = K.chain(side, q0, Sm.spine.cmd, Sm.base)[9],
      T1 = K.chain(side, qT, Sm.spine.cmd, Sm.base)[9];
    const len = FD.V3.dist(M4.pos(T0), M4.pos(T1)),
      ang = FD.V3.norm(K.rotErr(T0, T1));
    const n = Math.max(2, Math.ceil(Math.max(len / LIN.step, ang / LIN.rstep)));
    const qs = [q0.slice()];
    for (let k = 1; k <= n; k++) {
      const u = k / n;
      const Tk = FD.traj.interpPose(T0, T1, u);
      const prev = qs[qs.length - 1];
      // Redundanz (7 Gelenke, 6 FHG): Nullraum zur Gelenkraum-Interpolation zwischen Start und Ziel ziehen – sonst
      // verteilt die IK z. B. eine reine q7-Drehung auf alle Gelenke und endet in einer anderen Konfiguration.
      // Erfüllt die interpolierte Konfiguration die Stützstelle schon (z. B. nur q7 verstellt), wird sie direkt genommen.
      const qi = q0.map((x, i) => x + (qT[i] - x) * u);
      let q;
      if (k === n) q = qT.slice();
      else {
        const Ti = K.chain(side, qi, Sm.spine.cmd, Sm.base)[9];
        if (FD.V3.dist(M4.pos(Ti), M4.pos(Tk)) < 0.0002 && FD.V3.norm(K.rotErr(Ti, Tk)) < 0.002) q = qi;
        else {
          const r = K.ik({ side, target: Tk, q: prev, s: Sm.spine.cmd, base: Sm.base, mode: 'arm', iters: 60, rest: qi });
          if (!(r.ep < 0.0005 && r.eo < 0.01)) return { ok: false, reason: `Stützstelle ${k}/${n} nicht erreichbar (Arbeitsraum/Gelenkgrenze)` };
          q = K.clampQ(r.q);
        }
      }
      if (Math.max(...q.map((x, i) => Math.abs(x - prev[i]))) > 0.25) return { ok: false, reason: `Konfigurationswechsel bei Stützstelle ${k}/${n} (nahe Singularität)` };
      if (FD.armdemo && !FD.armdemo.pathFree(side, prev, q)) return { ok: false, reason: `Kollision bei Stützstelle ${k}/${n}` };
      qs.push(q);
    }
    const dur = 1.875 * Math.max(len / LIN.v, ang / LIN.w, 0.3);
    return { ok: true, qs, dur, len };
  }

  // ---------------- Cart-Demo: beide Arme fahren kartesische Geraden vor dem Roboter (aus der Home-Stellung) ----------------
  // 1. abwechselnd hoch/runter (gegenphasig, 2×), 2. synchron links – rechts – Mitte, 3. synchron vor – zurück – Mitte.
  // Versätze im TMR-KS bezogen auf die Home-TCP-Lage; jedes Teilstück = LIN beider Arme mit gemeinsamer Dauer (synchron).
  // Alle Teilstücke bilden EINE durchgehende Bahn je Arm (im Zwilling ein Auftrag an den Roboter, ohne Pausen).
  const CD = { dz: 0.1, dy: 0.1, dx: 0.1, tol: 0.05 };
  function cartDemo() {
    const Sm = S(),
      K = FD.kin,
      M4 = FD.M4;
    const off = C.arms.filter((side) => Math.max(...Sm.arm[side].qc.map((x, i) => Math.abs(x - FD.poses.get('home', side)[i]))) > CD.tol);
    if (off.length) return FD.toast('Cart-Demo nur aus der Home-Stellung – zuerst ' + off.map((s) => (s === 'L' ? 'linken' : 'rechten')).join(' und ') + ' Arm auf „Home“', 'warn');
    // Home-TCP im TMR-KS (Basis darf sich zwischendurch nicht bewegen; Ziele werden je Schritt in Welt umgerechnet)
    const s0 = Sm.spine.cmd;
    const home = {};
    for (const side of C.arms) home[side] = K.chain(side, FD.poses.get('home', side), s0, { x: 0, y: 0, th: 0 })[9];
    const { dx, dy, dz } = CD;
    const seq = [];
    for (let k = 1; k <= 2; k++) {
      seq.push([`hoch/runter ${k}a: L hoch, R runter`, { L: [0, 0, dz], R: [0, 0, -dz] }]);
      seq.push([`hoch/runter ${k}b: L runter, R hoch`, { L: [0, 0, -dz], R: [0, 0, dz] }]);
    }
    seq.push(['Mitte', { L: [0, 0, 0], R: [0, 0, 0] }]);
    seq.push(['synchron links', { L: [0, dy, 0], R: [0, dy, 0] }]);
    seq.push(['synchron rechts', { L: [0, -dy, 0], R: [0, -dy, 0] }]);
    seq.push(['Mitte', { L: [0, 0, 0], R: [0, 0, 0] }]);
    seq.push(['synchron vor', { L: [dx, 0, 0], R: [dx, 0, 0] }]);
    seq.push(['synchron zurück', { L: [-dx, 0, 0], R: [-dx, 0, 0] }]);
    seq.push(['Mitte', { L: [0, 0, 0], R: [0, 0, 0] }]);
    // Alle Teilstücke vorab planen und je Arm zu EINER Bahn aneinanderhängen (Teilstück = Gerade mit eigenem
    // Polynom 5. Ordnung, Halt nur an den Umkehrpunkten) – Simulation und Roboter fahren sie ohne Pausen
    const plan = () => {
      const Sx = S(),
        K2 = FD.kin;
      const keep = {};
      for (const side of C.arms) keep[side] = { q: Sx.arm[side].q.slice(), qc: Sx.arm[side].qc.slice() };
      const cur = {},
        out = {};
      for (const side of C.arms) {
        cur[side] = Sx.arm[side].qc.slice();
        out[side] = { qs: [cur[side].slice()], segs: [] };
      }
      try {
        for (const [label, o] of seq) {
          const seg = {};
          // Kollisionsprüfung der Simulation gegen den anderen Arm an dessen Startstellung dieses Teilstücks
          for (const side of C.arms) Sx.arm[side].q = Sx.arm[side].qc = cur[side].slice();
          for (const side of C.arms) {
            const Th = new Float64Array(home[side]);
            Th[3] += o[side][0];
            Th[7] += o[side][1];
            Th[11] += o[side][2];
            const Tg = M4.mul(K2.baseT(Sx.base), Th);
            let qT;
            if (!o[side].some((v) => v)) qT = FD.poses.get('home', side).slice(); // Mitte = exakt Home (Demo neu startbar)
            else {
              const r = K2.ik({ side, target: Tg, q: cur[side], s: Sx.spine.cmd, base: Sx.base, mode: 'arm', iters: 80, rest: FD.poses.get('home', side) });
              if (!(r.ep < 0.0005 && r.eo < 0.01)) return { error: `${side === 'L' ? 'links' : 'rechts'}: Ziel „${label}“ nicht erreichbar` };
              qT = K2.clampQ(r.q);
            }
            const lp = linPath(side, cur[side], qT);
            if (!lp.ok) return { error: `${side === 'L' ? 'links' : 'rechts'}, „${label}“: ${lp.reason}` };
            seg[side] = lp;
          }
          const dur = Math.max(...C.arms.map((sd) => seg[sd].dur)); // gemeinsame Dauer je Teilstück -> synchron
          for (const side of C.arms) {
            out[side].qs.push(...seg[side].qs.slice(1));
            out[side].segs.push({ n: seg[side].qs.length, dur, label });
            cur[side] = seg[side].qs[seg[side].qs.length - 1].slice();
          }
        }
      } finally {
        for (const side of C.arms) Object.assign(Sx.arm[side], { q: keep[side].q, qc: keep[side].qc });
      }
      const paths = {};
      for (const side of C.arms) paths[side] = { qs: out[side].qs, dur: out[side].segs.reduce((x, sg) => x + sg.dur, 0), segs: out[side].segs };
      return { paths };
    };
    const steps = [{ t: 'path', label: `Cart-Demo: ${seq.length} Teilstücke durchgehend`, make: plan }];
    FD.task.run('Cart-Demo', steps);
  }
  U.cartDemo = cartDemo; // auch fuer das Gamepad (RB + X)

  // ---------------- Vorschau der Fahrt (Basis) und Wegpunkte ----------------
  // Im Modus „Vorschau“ verschieben Fahrtasten, Steuerkreuz und Controller nur eine graue Zielpose der Basis (mit
  // Spine-Säule und Armen); „Pose anfahren“ fährt dorthin, „+ Wegpunkt“ hängt sie an die Mehrpunkt-Route an
  // (dieselbe Route wie im Reiter Navigation). Bahn: A*-Planer (umfährt Hindernisse, Ausrichtung am Ziel) oder Gerade
  // (Verbindungslinie); beide holonom mit gleichmäßig übergehender Ausrichtung wie in der Vorschau. Im Zwilling regelt die Simulation auf der Odometrie des
  // Roboters und sendet die Fahrbefehle an ihn (nur bei gedrücktem Totmann).
  const B = { on: false, pose: null, dirty: false, bahn: FD.store.get('fr3Bahn', 'plan'), coll: null };
  const baseSegs = [],
    baseRows = [],
    bahnSels = [];
  const poseOf = (b) => ({ x: b.x, y: b.y, th: b.th });
  const poseDiff = (a, b) => Math.max(Math.hypot(a.x - b.x, a.y - b.y), Math.abs(FD.wrapPi(a.th - b.th)) * 0.3);
  function setBasePreview(on) {
    B.on = on;
    B.dirty = false;
    B.pose = poseOf(S().base);
    for (const sg of baseSegs) sg.set(on ? 'preview' : 'direct');
    for (const r of baseRows) r.style.display = on ? '' : 'none';
    if (!on) hideBaseGhost();
  }
  function hideBaseGhost() {
    FD.view.setBaseGhost(null);
    for (const s of C.arms) FD.view.setGhost(s, null, 'bprev');
  }
  // Fahrtasten (W/A/S/D/Q/E), Steuerkreuz-Knöpfe und Controller bewegen in der Vorschau nur die Zielpose
  U.basePreviewDrive = (vx, vy, w, dt) => {
    if (!B.on || U.active !== 'fr3' || S().paused) return false;
    const Sm = S();
    const p = B.pose || (B.pose = poseOf(Sm.base));
    const vm = Math.max(0.15, C.tmr.vmax * Sm.vScale),
      wm = C.tmr.wmax * Math.max(0.3, Sm.vScale);
    let gx = vx,
      gy = vy;
    if (U.driveFrame !== 'world') {
      const c = Math.cos(p.th),
        s = Math.sin(p.th);
      [gx, gy] = [c * vx - s * vy, s * vx + c * vy];
    }
    p.x += gx * vm * dt;
    p.y += gy * vm * dt;
    p.th = FD.wrapPi(p.th + w * wm * dt);
    B.dirty = true;
    return true;
  };
  function bahnSel() {
    const sel = U.sel(
      [
        ['plan', 'A*-Planer'],
        ['line', 'Gerade'],
      ],
      B.bahn,
      (v) => {
        B.bahn = v;
        FD.store.set('fr3Bahn', v);
        for (const s of bahnSels) s.value = v;
      }
    );
    sel.title = 'A*-Planer: kollisionsfreier Weg um Hindernisse · Gerade: Verbindungslinie (Footprint wird gegen die Karte geprüft). In beiden Fällen fährt die Basis holonom: die Ausrichtung geht je Abschnitt gleichmäßig in die Zielausrichtung über – seitlich oder rückwärts gesetzte Posen werden seitlich bzw. rückwärts angefahren';
    bahnSels.push(sel);
    return sel;
  }
  /** Optionen einer Fahrt aus diesem Reiter (Bahn, im Zwilling Positionsquelle = Odometrie des Roboters) */
  function driveOpts() {
    // Ausrichtung je Abschnitt gleichmäßig vom Start- zum Zielwinkel: die Basis fährt so, wie die Zielpose in der
    // Vorschau verschoben wurde (seitlich, rückwärts, mit Drehung) – kein Drehen in Fahrtrichtung
    const o = { fr3: true, heading: 'interp' };
    if (B.bahn === 'line') o.straight = true;
    if (FD.twin && FD.twin.active()) o.src = 'truth'; // Basislage der Simulation = Odometrie des Roboters
    // mit SLAM am Roboter (twin_slam): Basislage = SLAM-Pose, geplant wird auf der Karte des Roboters
    if (FD.slam && FD.slam.robotPose()) FD.slam.navOpts(o);
    return o;
  }
  function canDrive() {
    const Sm = S();
    if (Sm.estop) return FD.toast('Erst Not-Halt quittieren', 'warn'), false;
    if (FD.task.running) FD.task.stop();
    return true;
  }
  const whoDrives = () => (FD.twin && FD.twin.active() ? ' – Simulation und Roboter fahren bei gedrücktem Totmann' : '');
  function goPose(p, name) {
    if (!canDrive()) return;
    const ok = FD.nav.go(Object.assign({ name: name || 'Zielpose' }, p), null, driveOpts());
    if (ok !== false) FD.toast(`${name || 'Zielpose'} wird angefahren (${B.bahn === 'line' ? 'Gerade' : 'A*-Planer'})${whoDrives()}`, 'ok');
  }
  function runRoute() {
    const N = FD.nav;
    if (!N.route.pts.length) return FD.toast('Keine Wegpunkte gesetzt', 'warn');
    if (!canDrive()) return;
    N.routeRun(driveOpts());
    if (N.route.running) FD.toast(`Route mit ${N.route.pts.length} Wegpunkten (${N.route.mode === 'stop' ? 'an jedem Punkt ausrichten' : 'durchfahren'})${whoDrives()}`, 'ok');
  }
  FD.on('navdone', (ok) => {
    const N = FD.nav;
    if (!N.opts || !N.opts.fr3) return;
    if (!ok) FD.toast('Fahrt abgebrochen: ' + (N.msg || 'Fehler'), 'err');
    else if (B.dirty && B.pose && N.goal && !N.route.running && poseDiff(B.pose, N.goal) < 0.03) B.dirty = false; // Zielpose erreicht
  });
  function baseApplyRow() {
    const apply = U.btn('Anfahren', () => B.pose && goPose(poseOf(B.pose)), 'small primary', 'Basis in die graue Zielpose fahren (im Zwilling auch den realen Roboter)');
    const add = U.btn('+ Wegpunkt', () => {
      FD.nav.routeAdd(poseOf(B.pose || S().base));
      FD.toast('Wegpunkt P' + FD.nav.route.pts.length + ' angehängt');
    }, 'small', 'Zielpose (x, y, Ausrichtung) als Wegpunkt an die Route anhängen');
    const reset = U.btn('↺', () => {
      B.dirty = false;
      B.pose = poseOf(S().base);
    }, 'small', 'Zielpose auf die aktuelle Pose zurücksetzen');
    const row = h('div', { class: 'row f3-row f3-nowrap', style: { display: B.on ? '' : 'none' } }, apply, bahnSel(), add, reset);
    row._apply = apply;
    baseRows.push(row);
    return row;
  }
  function routeCard() {
    const N = FD.nav,
      RT = N.route;
    const list = h('div', { class: 'f3-tlist f3-rlist' });
    el.rinfo = h('span', { class: 'f3-small muted f3-rinfo', title: 'Dieselbe Route wie im Reiter Navigation (je Szenario gespeichert); Ausrichtung in 3D: Mausrad über dem Punkt' });
    const rmode = U.seg(
      [
        ['pass', 'Durchfahren', 'ein durchgehender Weg über alle Punkte ohne Halt; Ausrichtung geht zwischen den Punkten gleichmäßig über'],
        ['stop', 'Anhalten', 'jeden Punkt einzeln anfahren, dort anhalten und ausrichten'],
      ],
      RT.mode,
      (v) => (RT.mode = v)
    );
    const pick = U.btn('＋ 3D', () => {
      FD.toast('Wegpunkt auf den Boden klicken, zum Ausrichten ziehen (Esc bricht ab)');
      FD.view.pick((g) => N.routeAdd(g));
    }, 'small', 'Wegpunkt per Klick in die 3D-Ansicht setzen (Ziehen = Ausrichtung)');
    const fill = () => {
      rmode.set(RT.mode);
      list.innerHTML = '';
      if (!RT.pts.length) return list.appendChild(h('div', { class: 'muted f3-small' }, B.on ? 'Noch keine Wegpunkte – Zielpose einstellen und „+ Wegpunkt“.' : 'Noch keine Wegpunkte – „+ Ist-Pose“, „＋ 3D“ oder Vorschau.'));
      RT.pts.forEach((p, i) =>
        list.appendChild(
          h(
            'div',
            {
              class: 'f3-trow f3-rrow hov' + (RT.sel === i ? ' sel' : '') + (RT.running && RT.cur === i ? ' cur' : ''),
              title: 'Zeile anklicken: Punkt auswählen' + (B.on ? ' und als Zielpose übernehmen' : ''),
              onclick: () => {
                N.routeSelect(RT.sel === i ? -1 : i);
                if (B.on) {
                  B.pose = { x: p.x, y: p.y, th: p.th != null ? p.th : S().base.th };
                  B.dirty = true;
                }
              },
            },
            h('span', { class: 'mono' }, String(i + 1)),
            h('span', { class: 'f3-tname' }, p.name),
            h('span', { class: 'mono muted' }, `${p.x.toFixed(2)} | ${p.y.toFixed(2)} · ${p.th != null ? (p.th * R2D).toFixed(0) + '°' : '–'}`),
            h(
              'span',
              { class: 'nowrap', onclick: (e) => e.stopPropagation() },
              U.btn('▶', () => goPose({ x: p.x, y: p.y, th: p.th }, 'Wegpunkt ' + p.name), 'small icon', 'nur diesen Punkt anfahren'),
              U.btn('⟳', () => {
                const q = B.on && B.pose ? B.pose : S().base;
                Object.assign(p, poseOf(q));
                N.routeChanged();
              }, 'small icon', B.on ? 'mit der Zielpose der Vorschau überschreiben' : 'mit der aktuellen Pose überschreiben'),
              U.btn('✕', () => N.routeRemove(i), 'small icon', 'löschen')
            )
          )
        )
      );
    };
    FD.on('route', fill);
    fill();
    return U.card(
      'Wegpunkte (Route)',
      h(
        'div',
        { class: 'row f3-row' },
        U.btn('+ Ist-Pose', () => N.routeAdd(poseOf(S().base)), 'small', 'aktuelle Pose der Basis als Wegpunkt anhängen'),
        pick,
        U.btn('↶', () => N.routeRemove(), 'small', 'letzten Wegpunkt entfernen'),
        U.btn('Alle löschen', () => N.routeClear(), 'small'),
        el.rinfo
      ),
      h('div', { class: 'row f3-row' }, U.btn('▶ Route', runRoute, 'small primary', 'alle Wegpunkte der Reihe nach abfahren (im Zwilling auch den realen Roboter)'), U.btn('■', () => N.cancel(), 'small', 'Fahrt stoppen'), rmode, bahnSel()),
      list
    );
  }

  /** Karte mit Bedienelement in der Kopfzeile (spart eine Zeile) */
  const headCard = (title, extra, ...children) => h('div', { class: 'card' }, h('h3', { class: 'f3-head' }, h('span', null, title), extra), ...children);

  // ---------------- linke Spalte ----------------
  function buildLeft(pane) {
    const TW = FD.twin,
      AD = FD.armdemo;
    // Verbindung & Totmann
    const urlIn = h('input', { type: 'text', value: TW.url, class: 'mono f3-url', title: 'twin_node auf dem Companion-PC (ws://192.0.2.50:9090) oder Test-Roboter (ws://localhost:9090)' });
    el.conBtn = U.btn('Verbinden', () => (TW.connected || TW.ws ? TW.disconnect() : TW.connect(urlIn.value.trim())), 'small primary');
    const target = U.sel(
      [
        ['ws://192.0.2.50:9090', 'realer TMR'],
        ['ws://localhost:9090', 'Test-Roboter'],
      ],
      TW.url,
      (v) => (urlIn.value = v)
    );
    el.mode = U.seg(
      [
        ['shadow', 'Schatten', 'Simulation zeigt den realen Roboter (nur lesen)'],
        ['twin', 'Zwilling', 'Befehle gehen an Simulation und Roboter'],
      ],
      TW.mode,
      (v) => TW.setMode(v)
    );
    el.dead = h('div', { class: 'f3-dead' }, 'Totmann: Shift oder RB halten');
    el.con = h('div', { class: 'kv f3-kv' });
    pane.appendChild(headCard('Verbindung', el.mode, h('div', { class: 'row f3-row' }, target, urlIn, el.conBtn), el.dead, el.con));

    // Basis fahren
    const dirs = [
      ['↖', 1, 1],
      ['↑', 1, 0],
      ['↗', 1, -1],
      ['←', 0, 1],
      ['■', 0, 0],
      ['→', 0, -1],
      ['↙', -1, 1],
      ['↓', -1, 0],
      ['↘', -1, -1],
    ];
    const pad = h('div', { class: 'dpad f3-dpad' });
    for (const [l, vx, vy] of dirs) {
      if (l === '■') pad.appendChild(U.btn('■', () => S().setBaseCmd(0, 0, 0, 'manual'), 'stopbtn', 'Stopp'));
      else pad.appendChild(U.holdBtn(l, () => Object.assign(U.manual, { vx, vy, w: 0 }), () => Object.assign(U.manual, { vx: 0, vy: 0, w: 0 }), '', 'Tasten W/A/S/D'));
    }
    const rot = h('div', { class: 'f3-rot' }, U.holdBtn('⟲', () => (U.manual.w = 1), () => (U.manual.w = 0), '', 'Drehen links (Q)'), U.holdBtn('⟳', () => (U.manual.w = -1), () => (U.manual.w = 0), '', 'Drehen rechts (E)'));
    const vSl = U.slider('v_max', S().vScale, 0.05, 1, 0.05, (v) => (S().vScale = v), { factor: C.tmr.vmax, unit: 'm/s', digits: 2 });
    const frame = U.seg(
      [
        ['robot', 'Roboter-KS'],
        ['world', 'Welt-KS'],
      ],
      U.driveFrame,
      (v) => {
        U.driveFrame = v;
        FD.store.set('driveFrame', v);
      }
    );
    el.base = h('div', { class: 'kv f3-kv mono' });
    const bmode = U.seg(
      [
        ['direct', 'Direkt', 'Fahrtasten bewegen den Roboter sofort'],
        ['preview', 'Vorschau', 'Fahrtasten verschieben eine graue Zielpose; Fahrt mit „Pose anfahren“ oder über Wegpunkte'],
      ],
      'direct',
      (v) => setBasePreview(v === 'preview')
    );
    baseSegs.push(bmode);
    bmode.title = 'Vorschau: W/A/S/D, Q/E, Pfeilknöpfe oder Controller verschieben die graue Zielpose, der Roboter steht';
    el.bapply = baseApplyRow();
    pane.appendChild(headCard('Basis fahren', bmode, h('div', { class: 'f3-drive' }, pad, h('div', { class: 'f3-drive-side' }, rot, frame, el.base)), vSl, el.bapply));
    pane.appendChild(routeCard());

    // Spine
    el.spineSl = U.slider('', S().spine.cmd, 0, C.spine.stroke, 0.001, (v) => S().setSpine(v), { factor: 1000, unit: 'mm', digits: 0 });
    pane.appendChild(
      headCard(
        'Spine',
        el.spineSl,
        h(
          'div',
          { class: 'row f3-row' },
          U.holdBtn('▲', () => (U.manual.spine = 1), () => (U.manual.spine = 0), 'small', 'heben (R)'),
          U.holdBtn('▼', () => (U.manual.spine = -1), () => (U.manual.spine = 0), 'small', 'senken (F)'),
          U.btn('Unten', () => S().setSpine(0), 'small'),
          U.btn('Tisch 600', () => S().setSpine(0.6), 'small', 'Höhe für die Tisch-Demo'),
          U.btn('Oben', () => S().setSpine(C.spine.stroke), 'small')
        )
      )
    );

    // Arm-Demo
    el.ad = h('div', { class: 'kv f3-kv f3-kv4' });
    el.pause = U.btn('Pause', () => {
      AD.paused = !AD.paused;
      el.pause.textContent = AD.paused ? 'Weiter' : 'Pause';
    }, 'small');
    pane.appendChild(
      U.card(
        'Kompaktstellung & Demo',
        h(
          'div',
          { class: 'row f3-row' },
          U.btn('Kompakt L', () => AD.request('L', 'home'), 'small', 'RB + A'),
          U.btn('Kompakt R', () => AD.request('R', 'home'), 'small', 'RB + B'),
          U.btn('Demo L', () => AD.request('L', 'demo'), 'small', 'RB + Steuerkreuz ←'),
          U.btn('Demo R', () => AD.request('R', 'demo'), 'small', 'RB + Steuerkreuz →'),
          U.btn('Beide', () => C.arms.forEach((s) => AD.request(s, 'demo')), 'small')
        ),
        h('div', { class: 'row f3-row' }, U.btn('Cart-Demo', cartDemo, 'small', 'aus der Home-Stellung: beide Greifer kartesisch – abwechselnd hoch/runter (2×), synchron links/rechts, vor/zurück (je 10 cm, LIN)'), U.btn('Tisch einrichten', () => AD.setupTable(), 'small', 'nur Simulation: Tisch, Würfel, Spine 600 mm'), el.pause, U.btn('Stopp', () => {
          AD.stop();
          FD.task.stop();
        }, 'small'), U.btn('Quittieren', () => {
          if (!FD.twin || !FD.twin.connected) return FD.toast('Quittieren nur mit verbundenem Roboter', 'warn');
          C.arms.forEach((side) => FD.twin.send({ t: 'arm', side, task: 'recover' }));
          FD.toast('Fehler/Reflex der Arme wird quittiert (keine Bewegung)', 'ok');
        }, 'small', 'realer Roboter: Reflex/Fehler beider Arme quittieren (error_recovery) – vorher prüfen, dass die Arme frei sind'),
        U.btn('Entsperren', () => {
          if (!FD.twin || !FD.twin.connected) return FD.toast('Nur mit verbundenem Roboter', 'warn');
          FD.twin.send({ t: 'desk', action: 'unlock' });
          FD.toast('Gelenke beider Arme werden entsperrt (Desk)', 'ok');
        }, 'small', 'realer Roboter: Gelenke beider Arme entsperren wie in Desk (z. B. nach Safe Standstill) – braucht die Desk-Kontrolle der Zwilling-Anwendung'),
        U.btn('Kontrolle', () => {
          if (!FD.twin || !FD.twin.connected) return FD.toast('Nur mit verbundenem Roboter', 'warn');
          FD.twin.send({ t: 'desk', action: 'reclaim' });
          FD.toast('Desk-Kontrolle wird angefordert – bitte in Desk bestätigen', 'ok');
        }, 'small', 'realer Roboter: Desk-Kontrolle und FCI für die Zwilling-Anwendung zurückholen (z. B. nachdem in Desk die Kontrolle übernommen wurde) – in Desk bestätigen; die Arm-Anwendung startet danach selbst neu')),
        el.ad
      )
    );
  }

  // ---------------- rechte Spalte ----------------
  function buildRight(root) {
    // Arm, Greifer, Grundposen
    el.arm = U.seg(
      [
        ['L', 'Linker Arm'],
        ['R', 'Rechter Arm'],
      ],
      U.activeArm,
      (v) => U.setActiveArm(v)
    );
    FD.on('activeArm', (s) => el.arm.set(s));
    // Posen: im Zwilling plant der Roboter den Weg (direkt oder über die Kompaktstellung), die Simulation fährt ihn mit
    const pose = (name, label, title) => U.btn(label, () => FD.twin.gotoPose(U.activeArm, FD.poses.get(name, U.activeArm), 0.3), 'small', title);
    el.grip = h('span', { class: 'mono f3-grip' });
    root.appendChild(
      U.card(
        'Arm & Greifer',
        el.arm,
        h(
          'div',
          { class: 'row f3-row' },
          U.btn('Öffnen', () => S().setGrip(U.activeArm, C.gripper.stroke), 'small'),
          U.btn('Schließen', () => S().setGrip(U.activeArm, 0), 'small'),
          el.grip,
          h('span', { class: 'grow' }),
          pose('home', 'Home', 'Arbeitspose vor dem Roboter, Greifer senkrecht'),
          pose('ready', 'Ready', 'FR3-Grundstellung'),
          U.btn('Kompakt', () => (FD.twin.active() ? FD.twin.gotoPose(U.activeArm, FD.armdemo.home(U.activeArm)) : FD.armdemo.request(U.activeArm, 'home')), 'small', 'Kompaktstellung (Weg wird geplant)')
        )
      )
    );

    // Gelenke: Direkt (Schieber fährt sofort) oder Vorschau (graue Zielkonfiguration, Übernahme per Knopf)
    el.joints = [];
    const jl = h('div', { class: 'f3-joints' });
    for (let i = 0; i < 7; i++) {
      const rng = h('input', { type: 'range', min: C.qMin[i] * R2D, max: C.qMax[i] * R2D, step: 0.5 });
      rng.addEventListener('input', () => {
        const side = U.activeArm;
        if (P.on) {
          markEdit(side);
          P.q[side] = (P.q[side] || S().arm[side].qc.slice()).slice();
          P.q[side][i] = +rng.value / R2D;
          return;
        }
        const q = S().arm[side].qc.slice();
        q[i] = +rng.value / R2D;
        if (!S().setArmCmd(side, q, 'ui')) FD.toast('Gelenk gesperrt: ' + ((S().lastBlock && S().lastBlock.a) || 'Kollision'), 'warn');
      });
      const val = h('span', { class: 'mono f3-jv' });
      el.joints.push({ rng, val });
      jl.appendChild(h('div', { class: 'f3-jrow' }, h('span', { class: 'jname', style: { '--c': C.jointColors[i] } }, 'q' + (i + 1)), rng, val));
    }
    root.appendChild(U.card('Gelenke', modeSeg(), jl, applyRow()));

    // Kartesisch (Tippen, halten)
    const jog = (label, ax, sg, rotAx) =>
      U.holdBtn(
        label,
        () => {
          const c = [0, 0, 0],
            r = [0, 0, 0];
          if (rotAx) r[ax] = sg;
          else c[ax] = sg;
          if (P.on) P.jog = { c, r };
          else U._jog = { c, r };
        },
        () => {
          U._jog = null;
          P.jog = null;
        },
        'small'
      );
    el.tcp = h('div', { class: 'mono f3-tcp' });
    root.appendChild(
      U.card(
        'Kartesisch (TCP)',
        h('div', { class: 'row f3-row' }, modeSeg(), frameSeg()),
        h('div', { class: 'f3-jog' }, ...['x', 'y', 'z'].map((n, i) => h('div', { class: 'f3-jogcol' }, jog('+' + n, i, 1), jog('−' + n, i, -1))), ...['Rx', 'Ry', 'Rz'].map((n, i) => h('div', { class: 'f3-jogcol' }, jog('+' + n, i, 1, true), jog('−' + n, i, -1, true)))),
        el.tcp,
        applyRow()
      )
    );

    // Teach-In
    const T = FD.teach;
    el.tlist = h('div', { class: 'f3-tlist' });
    const run = (label, pts) => FD.task.run(label, pts.flatMap((p) => T.stepsFor(p, T.cfg.speed, false)));
    root.appendChild(
      U.card(
        'Teach-In',
        h(
          'div',
          { class: 'row f3-row' },
          U.btn('+ Punkt', () => {
            T.pts.push(T.snap('P' + (T.pts.length + 1)));
            T.changed();
          }, 'small primary', 'aktuelle Pose (Spine, beide Arme, Greifer) speichern'),
          U.btn('▶ Alle', () => T.pts.length && run('Replay ' + T.pts.length + ' Punkte', T.pts), 'small', 'alle Punkte nacheinander anfahren (ohne Basis)'),
          U.btn('■', () => FD.task.stop(), 'small', 'Replay stoppen'),
          h('span', { class: 'grow' }),
          teachSel()
        ),
        el.tlist
      )
    );
    function teachSel() {
      const TW = FD.twin;
      const sel = U.sel(
        [
          ['off', 'Hand-Teach aus'],
          ['release', 'Punkt: Loslassen'],
          ['pilot', 'Punkt: Pilot ✓'],
          ['both', 'Loslassen + ✓'],
        ],
        TW ? TW.teachMode : 'off',
        (v) => TW && TW.setTeachMode(v)
      );
      sel.title =
        'Realer Roboter: Hand-Teach an schaltet beide Arme in Desk auf PROG, aus wieder auf EXEC (Desk-Zugangsdaten und einmalig twinctl.sh desk-setup nötig). Arm mit den Führungstasten von Hand in die Pose bringen. Der Punkt (beide Arme, Spine) wird gespeichert, sobald die Führungstasten losgelassen werden bzw. mit der Pilot-Taste ✓ am Arm (benötigt die Desk-Zugangsdaten auf dem Companion). Details zu den Punkten: Reiter Teach-In';
      FD.on('teachMode', () => TW && (sel.value = TW.teachMode));
      return sel;
    }
    const renderTeach = () => {
      el.tlist.innerHTML = '';
      if (!T.pts.length) return el.tlist.appendChild(h('div', { class: 'muted f3-small' }, 'Noch keine Punkte – Pose einstellen und „+ Punkt“.'));
      T.pts.forEach((p, i) =>
        el.tlist.appendChild(
          h(
            'div',
            { class: 'f3-trow' },
            h('span', { class: 'mono' }, String(i + 1)),
            h('span', { class: 'f3-tname', title: p.src === 'robot' ? 'von Hand am Roboter geführt' : '' }, (p.src === 'robot' ? '✋ ' : '') + p.name),
            h('span', { class: 'mono muted' }, (p.s * 1000).toFixed(0) + ' mm'),
            U.btn('▶', () => run('Punkt ' + p.name, [p]), 'small icon', 'anfahren'),
            U.btn('⟳', () => {
              Object.assign(p, T.snap(p.name));
              T.changed();
            }, 'small icon', 'mit aktueller Pose überschreiben'),
            U.btn('✕', () => {
              T.pts.splice(i, 1);
              T.changed();
            }, 'small icon', 'löschen')
          )
        )
      );
    };
    FD.on('teach', renderTeach);
    renderTeach();
  }

  U.register('fr3', {
    title: 'FR3 Control',
    build(pane) {
      pane.classList.add('f3');
      buildLeft(pane);
      const right = document.getElementById('fr3Panel');
      right.classList.add('f3');
      buildRight(right);
      FD.on('twin', () => {
        const TW = FD.twin;
        el.conBtn.textContent = TW.connected ? 'Trennen' : TW.ws ? 'Abbrechen' : 'Verbinden';
        el.mode.set(TW.mode);
      });
    },
    leave() {
      // Vorschau-Silhouetten nur in diesem Reiter zeigen (Abgleich beim Zurückkehren in update)
      P.jog = null;
      for (const s of C.arms) FD.view.setGhost(s, null, 'prev');
      hideBaseGhost();
    },
    update() {
      const Sm = S(),
        TW = FD.twin,
        AD = FD.armdemo;
      const st = TW.state;
      // Verbindung & Totmann
      const en = TW.enable();
      const twin = TW.active();
      el.dead.className = 'f3-dead' + (en ? ' on' : '') + (twin ? ' twin' : '');
      el.dead.textContent = en ? (twin ? 'FREIGABE – Simulation und Roboter fahren' : 'Totmann gedrückt') : twin ? 'Totmann: Shift oder RB halten – Simulation und Roboter stehen' : 'Totmann: Shift oder RB halten';
      const f = (x, d) => (x == null ? '–' : x.toFixed(d));
      let k = `<b>Status</b><span class="${TW.connected ? 'ok' : 'muted'}">${TW.status || 'nur Simulation'}${TW.connected ? ` · ${TW.stateAge < 0.5 ? 'Daten aktuell' : f(TW.stateAge, 1) + ' s alt'}${TW.rtt != null ? ' · ' + f(TW.rtt, 0) + ' ms' : ''}` : ''}</span>`;
      if (st) {
        const dg = (x) => (x == null ? '–' : (x * R2D).toFixed(1) + '°');
        const dv = TW.dev ? ` · <span title="Abweichung Simulation ↔ Roboter (größter Gelenkfehler je Arm, Spine)">Δ L ${dg(TW.dev.L)} R ${dg(TW.dev.R)} S ${TW.dev.spine == null ? '–' : f(TW.dev.spine * 1000, 0) + ' mm'}</span>` : '';
        // Ausgefallene Teile (ros2_control abgebrochen, Wächter startet neu) – twin_node verwirft Befehle dorthin
        const al = st.alive || {},
          down = [['base', 'Basis'], ['L', 'Arm L'], ['R', 'Arm R']].filter(([key]) => al[key] === false).map(([, n]) => n);
        const dn = down.length ? ` · <span class="err" title="Keine Daten – ros2_control abgebrochen? Der Wächter (twinctl.sh) startet neu; Ursache in /tmp/twin_*.log auf dem Companion">${down.join(', ')} aus</span>` : '';
        k += `<b>Roboter</b><span>${st.en ? '<span class="ok">frei</span>' : 'gesperrt'}${dn} · Spine ${st.spine == null ? '–' : f(st.spine * 1000, 0) + ' mm'}${dv}</span>`;
      }
      if (TW.msgs.length) k += `<b>Meldung</b><span class="f3-ell ${TW.msgs[0].level === 'info' ? 'muted' : TW.msgs[0].level === 'warn' ? 'warn' : 'err'}" title="${TW.msgs[0].msg.replace(/"/g, '&quot;')}">${TW.msgs[0].t} ${TW.msgs[0].msg}</span>`;
      el.con.innerHTML = k;
      // Basis
      el.base.innerHTML = `<b>Pose</b><span>${f(Sm.base.x, 2)} | ${f(Sm.base.y, 2)} m · ${f(Sm.base.th * R2D, 0)}°</span><b>v</b><span>${f(Sm.vel.vx, 2)} | ${f(Sm.vel.vy, 2)} m/s · ${f(Sm.vel.w * R2D, 0)}°/s</span>`;
      // Vorschau der Fahrt: graue Basis-Silhouette mit Armen in der Zielpose (rot bei Kollision mit der Umgebung)
      if (B.on) {
        if (!B.dirty || !B.pose) B.pose = poseOf(Sm.base);
        const bp = B.pose;
        const changed = poseDiff(bp, Sm.base) > 0.005;
        let coll = null;
        if (changed) {
          coll = Sm.baseCollision(bp);
          if (!coll) {
            const ec = Sm.envCollisions({ qL: Sm.arm.L.qc, qR: Sm.arm.R.qc, s: Sm.spine.cmd, base: bp });
            if (ec.length) coll = ec[0].b + ' (Arm)';
          }
        }
        const col = coll ? PREV_RED : PREV_GREY;
        FD.view.setBaseGhost(changed ? bp : null, col);
        for (const s of C.arms) {
          FD.view.setGhost(s, changed ? Sm.arm[s].qc : null, 'bprev', PREV_GREY, 0.35);
          FD.view.ghostBase(s, 'bprev', bp);
          FD.view.ghostColor(s, 'bprev', col);
        }
        el.base.innerHTML += coll
          ? `<b>Ziel</b><span class="err" title="Zielpose kollidiert mit „${coll}“">kollidiert: ${coll}</span>`
          : `<b>Ziel</b><span class="${changed ? 'f3-chg' : 'muted'}" title="${changed ? 'graue Silhouette, Pfeil = vorn' : 'W/A/S/D, Q/E, Pfeilknöpfe oder Controller verschieben die Zielpose'}">${changed ? `${f(bp.x, 2)} | ${f(bp.y, 2)} m · ${f(bp.th * R2D, 0)}°` : 'Fahrtasten bewegen das Ziel'}</span>`;
        el.bapply._apply.disabled = !changed || !!coll;
      }
      // Route
      const N = FD.nav;
      const RT = N.route;
      const fr3Run = N.opts && N.opts.fr3;
      el.rinfo.className = 'f3-small f3-rinfo ' + (N.state === 'fail' && fr3Run ? 'err' : 'muted');
      const rtxt = N.active()
        ? `${fr3Run ? '' : 'anderer Reiter: '}${RT.running ? `P${RT.cur + 1}/${RT.pts.length}` : N.goal ? N.goal.name || 'Ziel' : ''} · ${N.state === 'rotate' ? 'richtet aus' : 'fährt'}${FD.twin.active() && !FD.twin.enable() ? ' · Totmann!' : ''}`
        : N.msg || (RT.pts.length ? `${RT.pts.length} Punkt${RT.pts.length > 1 ? 'e' : ''}` : '');
      if (el.rinfo.textContent !== rtxt) {
        el.rinfo.textContent = rtxt;
        el.rinfo.title = rtxt + ' – dieselbe Route wie im Reiter Navigation (je Szenario gespeichert); Ausrichtung in 3D: Mausrad über dem Punkt';
      }
      el.spineSl.set(Sm.spine.cmd);
      // Arm-Demo
      const real = (s) => (st && st.arm && st.arm[s] ? ` <span class="muted">(real: ${st.arm[s].msg || '–'})</span>` : '');
      el.ad.innerHTML = `<b>Links</b><span>${AD.st.L.msg}${real('L')}</span><b>Rechts</b><span>${AD.st.R.msg}${real('R')}</span>`;
      // Arm
      const side = U.activeArm,
        a = Sm.arm[side];
      if (P.on) for (const s of C.arms) syncPrev(s);
      const pq = P.on ? P.q[side] : null;
      for (let i = 0; i < 7; i++) {
        const j = el.joints[i];
        if (document.activeElement !== j.rng) j.rng.value = (pq ? pq[i] : a.qc[i]) * R2D;
        const qr = st && st['q' + side] ? st['q' + side][i] : null;
        if (pq) j.val.textContent = (a.q[i] * R2D).toFixed(1) + ' ▸ ' + (pq[i] * R2D).toFixed(1) + '°';
        else j.val.textContent = (a.q[i] * R2D).toFixed(1) + '°' + (qr != null ? ' | ' + (qr * R2D).toFixed(1) : '');
        const qq = pq ? pq[i] : a.q[i];
        const marg = Math.min(qq - C.qMin[i], C.qMax[i] - qq);
        j.val.classList.toggle('warn', marg < 0.1);
        j.val.classList.toggle('f3-changed', !!pq && Math.abs(pq[i] - a.qc[i]) > 0.002);
      }
      if (P.on) {
        // graue Silhouette der Zielkonfiguration (rot, wenn die Zielpose selbst kollidiert); anderer Arm ohne Vorschau
        const other = side === 'L' ? 'R' : 'L';
        FD.view.setGhost(other, null, 'prev');
        const changed = Math.max(...pq.map((x, i) => Math.abs(x - a.qc[i]))) > 0.002;
        FD.view.setGhost(side, changed ? pq : null, 'prev', PREV_GREY, 0.5);
        const coll = Sm.allCollisions(Object.assign({}, Sm.cmdState(), side === 'L' ? { qL: pq } : { qR: pq })).length;
        FD.view.ghostColor(side, 'prev', coll ? PREV_RED : PREV_GREY);
        for (const r of applyRows) {
          r._apply.disabled = !changed || !!coll;
          r._info.className = 'f3-small ' + (coll || P.ikWarn ? 'err' : 'muted');
          r._info.textContent = coll ? 'Zielpose kollidiert' : P.ikWarn || (changed ? 'Ziel grau angezeigt' : 'Schieber/Tippen bewegen das Ziel');
        }
      }
      el.grip.textContent = (a.grip * 1000).toFixed(0) + ' mm';
      // Anzeige im TMR-KS (bei Werkzeug-KS ebenfalls TMR-KS) bzw. Welt-KS
      const inB = (T) => (cartFrame() === 'world' ? T : FD.M4.mul(FD.M4.rotZ(-Sm.base.th), FD.M4.mul(FD.M4.trans(-Sm.base.x, -Sm.base.y, 0), T)));
      const Ti = inB(Sm.frames[side][9]);
      const p = FD.M4.pos(Ti);
      const rpy = FD.M4.toRPY(Ti);
      el.tcp.textContent = `x ${f(p[0], 3)}  y ${f(p[1], 3)}  z ${f(p[2], 3)} m · RPY ${U.deg(rpy[0], 0)}° ${U.deg(rpy[1], 0)}° ${U.deg(rpy[2], 0)}°`;
      if (pq) {
        // Zielpose der Vorschau zusätzlich anzeigen
        const Tq = inB(FD.kin.chain(side, pq, Sm.spine.cmd, Sm.base)[9]);
        const pt = FD.M4.pos(Tq),
          rt = FD.M4.toRPY(Tq);
        el.tcp.textContent = `Ist  x ${f(p[0], 3)} y ${f(p[1], 3)} z ${f(p[2], 3)} · ${U.deg(rpy[0], 0)}° ${U.deg(rpy[1], 0)}° ${U.deg(rpy[2], 0)}°\nZiel x ${f(pt[0], 3)} y ${f(pt[1], 3)} z ${f(pt[2], 3)} · ${U.deg(rt[0], 0)}° ${U.deg(rt[1], 0)}° ${U.deg(rt[2], 0)}°`;
      }
    },
  });
})();
