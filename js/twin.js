/* MobileFR3DuoSim – Digitaler Zwilling: Verbindung zum realen TMR (ROS-2-Node twin_node auf dem Companion-PC)
 *
 * Verbindung: WebSocket (JSON, Textrahmen) zu twin_node (ros2/tmr_twin, Port 9090) bzw. zum Test-Roboter
 * tools/twin-mock.js. Protokoll (Version 1):
 *   Browser → Roboter  {t:'hello', v:1, client}            einmal nach dem Verbinden
 *                      {t:'hb', en, tw, seq}                Lebenszeichen 20 Hz, en = Totmann gedrückt (Shift oder RB),
 *                                                           tw = Modus Zwilling (Gamepad-Aktionen gehen dann an den Browser)
 *                      {t:'base', v:[vx, vy, ω]}            Basis-Sollgeschwindigkeit (TMR-KS) 20 Hz, nur bei en
 *                                                           (Handfahrt oder Zielpose/Wegpunkte aus „FR3 Control“)
 *                      {t:'spine', target}                  Spine-Sollhöhe [m]
 *                      {t:'arm', side:'L'|'R', task:'home'|'demo'|'stop'}   wie RB + A/B/Steuerkreuz
 *                      {t:'arm', side, task:'recover'}                      Fehler/Reflex quittieren (keine Bewegung)
 *                      {t:'arm', side, task:'pose', q, v}                   Zielpose anfahren, Weg plant der Roboter
 *                                                                           (direkt oder über die Kompaktstellung)
 *                      {t:'arm', side, task:'ptp', q:[7], v}                Gelenkziel (Gelenke, Koordinaten, Teach-In)
 *                      {t:'arm', side, task:'path', qs:[[7], …], v, dur, sync?, syncN?, segs?:[{n, dur}]}  Bahn aus Gelenk-Stützstellen (kartesische
 *                                                                           Gerade, Stützstellen ≤ 1 cm, vorab geprüft)
 *                      {t:'desk', side?, action:'unlock'|'reclaim'}   Gelenke entsperren / Desk-Kontrolle zurückholen
 *                      {t:'teach', mode:'off'|'release'|'pilot'|'both'}   Hand-Teach am Roboter: Punkt beim Loslassen
 *                                                           der Führungstasten und/oder mit der Pilot-Taste ✓
 *                      {t:'grip', side, w}                  Greiferöffnung [m] (Robotiq am Roboter noch nicht angebunden)
 *                      {t:'ping', id}
 *                      {t:'safety', on}                     Schutz-/Warnfeld am Roboter ab-/einschalten (für Browser und
 *                                                           Gamepad; twin_node schaltet es wieder ein, sobald kein
 *                                                           Browser mehr verbunden ist)
 *   Roboter → Browser  {t:'state', qL, qR, spine, spineState, odom:[x, y, θ], vel:[vx, vy, ω], arm:{L:{task, msg}, R},
 *                       en, gripL, gripR, alive:{base, L, R}}   20 Hz (fehlende Werte = null; alive: false = Teil liefert
 *                                                           keine Daten, z. B. ros2_control nach Reflex abgebrochen – der
 *                                                           Wächter startet ihn neu; Befehle dorthin verwirft twin_node)
 *                       safety:{on, avail, state:'frei'|'warn'|'schutz'|'teil'|'ohne', scale, prot, warn, dmin, rotOk,
 *                               lidars:{front, rear}, foot:[hx, hy], src:'browser'|'pad'}   Schutz-/Warnfeld, das twin_node
 *                                                           aus den echten Scans rechnet (wie die Simulation; teil/ohne =
 *                                                           Lidar fehlt → höchstens 0,1 m/s) – in Schatten/Zwilling
 *                                                           übernimmt die Simulation das als S.safety.ext
 *                      {t:'log', level:'info'|'warn'|'error', msg}   {t:'pong', id}
 *                      {t:'pad', act:'homeL'|'homeR'|'cart'}   Gamepad am Companion: A/B/X (nur im Modus Zwilling)
 *                      {t:'route', side, qs, segs | error}  vom Roboter geplanter Weg zu einer Pose – die Simulation
 *                                                           fährt ihn genauso (S.playPath mit Teilstücken)
 *                      {t:'teach', side, q:[7], src:'release'|'pilot'}   von Hand geführte Pose → Teach-In-Punkt
 * Sicherheit liegt auf dem Roboter: Watchdog (ohne Lebenszeichen mit en = true stoppt die Basis nach 0,3 s, die Arme
 * pausieren am Ende des laufenden PTP-Abschnitts), jede Armbewegung wird dort von arm_demo auf Abstände geprüft.
 *
 * Modi: 'shadow' – die Simulation zeigt den realen Roboter (nur lesen)
 *       'twin'   – Befehle aus der Oberfläche gehen an Simulation und Roboter; beide bewegen sich nur bei gedrücktem
 *                  Totmann (Simulation über S.hold), der reale Zustand erscheint als Geister-Arme.
 */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const S = FD.sim;

  const T = (FD.twin = {
    url: FD.store.get('twinUrl', 'ws://192.0.2.50:9090'),
    mode: FD.store.get('twinMode', 'shadow'),
    ws: null,
    connected: false,
    state: null,
    stateAge: Infinity,
    rtt: null,
    msgs: [],
    dev: null,
    resync: {}, // Arm nach Abbruch am Roboter an die reale Stellung angleichen
    scope: [], // reale Werte für das Scope (je Zustandsmeldung, Zeit = Simulationszeit S.t), siehe scopeSample()
  });
  /** Scope-Sample aus einer Zustandsmeldung: Basis (Odometrie bzw. SLAM-Pose im Kartenrahmen), Geschwindigkeit im
   *  TMR-KS, Gelenke, Spine, TCP und Manipulierbarkeit aus den realen Gelenkwinkeln. Akku: der TMR meldet keinen
   *  Ladezustand (weder ROS noch Desk-API) – soc bleibt null. */
  function scopeSample(m) {
    const K = FD.kin,
      SL = FD.slam;
    const b = m.odom ? (SL && SL.mapPose(m.odom)) || { x: m.odom[0], y: m.odom[1], th: m.odom[2] } : null;
    const r = { t: S.t, v: m.vel || null, b: b ? [b.x, b.y, b.th] : null, s: m.spine != null ? m.spine : null, soc: null };
    for (const side of C.arms) {
      const q = m['q' + side];
      if (!Array.isArray(q) || q.length !== 7) continue;
      r['q' + side] = q;
      const F = K.chain(side, q, r.s != null ? r.s : S.spine.s, b || S.base);
      r['p' + side] = FD.M4.pos(F[9]);
      r['w' + side] = K.manipulability(K.jacobian(F));
    }
    const sc = T.scope;
    if (sc.length && sc[sc.length - 1].t > r.t) sc.length = 0; // Simulation zurückgesetzt
    sc.push(r);
    if (sc.length > 1500) sc.splice(0, sc.length - 1300); // 20 Hz → > 60 s
  }
  const FAIL = /verworfen|fehlgeschlagen|abgebrochen/i;

  // ---------------- Totmann: Shift (Tastatur) oder RB (Controller) ----------------
  let shift = false;
  window.addEventListener('keydown', (e) => {
    if (e.key === 'Shift') shift = true;
  });
  window.addEventListener('keyup', (e) => {
    if (e.key === 'Shift') shift = false;
  });
  window.addEventListener('blur', () => (shift = false));
  // zusaetzlich RB am Gamepad des Companion (state.rb), damit Simulation und Roboter mit demselben Totmann laufen
  T.enable = () => shift || !!(FD.pad && FD.pad.connected && FD.pad.out.active) || !!(T.state && T.state.rb && T.stateAge < 0.3);
  // Zwilling steuert erst nach dem Angleichen der Simulation an den Roboter (needSync)
  T.active = () => T.connected && T.mode === 'twin' && !T.needSync;

  /** Zielpose anfahren. Im Zwilling plant der Roboter den Weg (direkt, sonst über die Kompaktstellung) und meldet ihn
   *  zurück ({t:'route'}); die Simulation fährt dann genau diesen Weg. Ohne Zwilling: direkt (PTP) in der Simulation. */
  T.poseWait = {};
  T.gotoPose = function (side, q, speed) {
    if (!T.active()) return S.playPTP(side, q, speed || 0.3);
    S.stopPlayer(side);
    T.poseWait[side] = performance.now();
    send({ t: 'arm', side, task: 'pose', q: Array.from(q), v: 0.3 });
  };
  function onRoute(m) {
    if (!T.poseWait[m.side]) return;
    delete T.poseWait[m.side];
    if (m.error) {
      T.last.q[m.side] = S.arm[m.side].qc.slice(); // nichts nachsenden
      return note('error', `${m.side === 'L' ? 'links' : 'rechts'}: ${m.error}`);
    }
    if (!Array.isArray(m.qs) || m.qs.length < 2 || !Array.isArray(m.segs) || !m.segs.length) return;
    T._internal = true; // nicht erneut an den Roboter senden – er fährt den Weg schon
    try {
      S.playPath(m.side, m.qs, m.segs.reduce((a, s) => a + s.dur, 0), undefined, m.segs);
    } finally {
      T._internal = false;
    }
    T.last.q[m.side] = Array.from(m.qs[m.qs.length - 1]); // Ziel gilt als gesendet (keine Nachführung)
    if (m.segs.length > 1) note('info', `${m.side === 'L' ? 'Linker' : 'Rechter'} Arm: Weg über ${m.segs.length - 1} Zwischenpose(n)`);
  }
  /** Gamepad-Aktion (Companion oder Laptop): Home-Pose links/rechts, Cart-Demo */
  function padAction(act) {
    if (act === 'homeL' || act === 'homeR') {
      const side = act === 'homeL' ? 'L' : 'R';
      FD.task && FD.task.stop && FD.task.stop();
      T.gotoPose(side, FD.poses.get('home', side), 0.3);
      FD.toast(`Gamepad: Home-Pose ${side === 'L' ? 'links' : 'rechts'}`, 'ok');
    } else if (act === 'cart' && FD.ui.cartDemo) FD.ui.cartDemo();
  }
  T.padAction = padAction;

  // ---------------- Hand-Teach am Roboter ----------------
  // Arm von Hand führen (Führungstasten am Arm), Punkt entsteht beim Loslassen und/oder mit der Pilot-Taste ✓ –
  // erkannt auf dem Companion (twin_arms), hier als Teach-In-Punkt mit den realen Gelenkwinkeln beider Arme gespeichert
  // beginnt immer mit „aus“: Hand-Teach schaltet die Arme am Roboter auf PROG – nicht schon beim Neuladen/Verbinden
  T.teachMode = 'off';
  T.setTeachMode = function (mode) {
    T.teachMode = mode;
    send({ t: 'teach', mode });
    FD.emit('teachMode');
  };
  function teachPoint(m) {
    if (T.teachMode === 'off') return;
    const TE = FD.teach,
      st = T.state;
    const p = TE.snap('P' + (TE.pts.length + 1));
    if (st) {
      for (const side of C.arms) if (st['q' + side]) p['q' + side] = st['q' + side].slice();
      if (typeof st.spine === 'number') p.s = st.spine;
    }
    p['q' + m.side] = m.q.slice();
    p.src = 'robot';
    TE.pts.push(p);
    TE.changed();
    // Simulation übernimmt die von Hand eingestellte Stellung (sonst fährt der nächste Befehl erst zurück)
    for (const side of C.arms) T.resync[side] = 'quiet';
    FD.toast(`Teach-In: ${p.name} vom ${m.side === 'L' ? 'linken' : 'rechten'} Arm (${m.src === 'pilot' ? 'Pilot ✓' : 'Führen beendet'})`, 'ok');
  }

  // ---------------- Verbindung ----------------
  function send(m) {
    if (T.ws && T.ws.readyState === 1) T.ws.send(JSON.stringify(m));
  }
  T.send = send;
  /** Zwilling aktiv und realer Arm noch unterwegs (Auftrag läuft oder Stellung weicht > 0,02 rad von der Simulation ab) */
  T.armBusy = function (side) {
    if (!T.active()) return false;
    const st = T.state,
      q = st && st['q' + side];
    if (!q) return true;
    const a = st.arm && st.arm[side];
    T._free = T._free || {};
    if (a && a.task) {
      T._free[side] = 0;
      return true;
    }
    if (Math.max(...q.map((x, i) => Math.abs(x - S.arm[side].q[i]))) <= 0.02) return false;
    // Roboter meldet „fertig“, steht aber knapp neben dem Ziel: nach 0,6 s Simulation an die reale Stellung
    // angleichen statt endlos zu warten (sonst bleibt ein Ablauf wie die Cart-Demo hängen)
    const now = performance.now();
    if (!T._free[side]) T._free[side] = now;
    if (now - T._free[side] < 600) return true;
    T.resync[side] = 'quiet'; // wirkt im nächsten Frame; danach ist die Abweichung 0 und der Schritt fertig
    T._free[side] = 0;
    return true;
  };
  function note(level, msg) {
    T.msgs.unshift({ level, msg, t: new Date().toLocaleTimeString('de-DE') });
    T.msgs.length = Math.min(T.msgs.length, 30);
    if (level !== 'info') FD.toast('Roboter: ' + msg, level === 'error' ? 'err' : 'warn');
  }
  T.connect = function (url) {
    if (T.ws) {
      // bestehende Verbindung ersetzen: alte schließen und ihren Zustand sofort verwerfen (ihr onclose wird ignoriert)
      T.disconnect();
      T.ws = null;
      T.connected = false;
      T.state = null;
      leaveTwin();
    }
    T.url = url || T.url;
    FD.store.set('twinUrl', T.url);
    let ws;
    try {
      ws = new WebSocket(T.url);
    } catch (e) {
      FD.toast('Adresse ungültig: ' + T.url, 'err');
      return;
    }
    T.ws = ws;
    T.status = 'verbinde …';
    // Ereignisse einer ersetzten Verbindung ignorieren (erneutes „Verbinden“): sonst setzt das verspätete onclose der alten
    // Verbindung T.ws der neuen auf null – Anzeige „verbunden“, aber Befehle und Lebenszeichen gingen stumm verloren
    ws.onopen = () => {
      if (T.ws !== ws) return;
      T.connected = true;
      T.status = 'verbunden';
      T.odom0 = null;
      T.scope = [];
      T.last = { q: {}, qT: {}, spine: null, grip: {} };
      T.needSync = true; // vor dem ersten Befehl Simulation an den Roboter angleichen
      send({ t: 'hello', v: 1, client: 'MobileFR3DuoSim ' + FD.VERSION });
      send({ t: 'teach', mode: T.teachMode });
      FD.toast('Zwilling verbunden: ' + T.url, 'ok');
      FD.emit('twin');
    };
    ws.onmessage = (ev) => {
      if (T.ws !== ws) return;
      let m;
      try {
        m = JSON.parse(ev.data);
      } catch (e) {
        return;
      }
      if (m.t === 'state') {
        // Abbruch am Roboter (Abschnitt/Bahn verworfen, PTP fehlgeschlagen): Simulation stellt den Arm auf die reale
        // Stellung zurück – sonst zeigt sie weiter das nicht erreichte Ziel
        for (const side of C.arms) {
          const a = m.arm && m.arm[side],
            p = T.state && T.state.arm && T.state.arm[side];
          if (a && !a.task && FAIL.test(a.msg || '') && (!p || p.task || p.msg !== a.msg)) T.resync[side] = true;
        }
        T.state = m;
        T.stateT = performance.now();
        scopeSample(m);
      } else if (m.t === 'log') {
        note(m.level || 'info', m.msg);
        const mm = m.level === 'error' && /^(left|right):/.exec(m.msg || '');
        if (mm) T.resync[mm[1] === 'left' ? 'L' : 'R'] = true;
      }
      else if (m.t === 'pong' && m.id === T.pingId) T.rtt = performance.now() - T.pingT;
      else if (m.t === 'teach' && C.arms.includes(m.side) && Array.isArray(m.q) && m.q.length === 7) teachPoint(m);
      else if (m.t === 'pad' && T.mode === 'twin') T.padAct = m.act; // Gamepad am Companion: nach dem Angleichen ausführen
      else if (m.t === 'route' && C.arms.includes(m.side)) onRoute(m);
    };
    ws.onclose = () => {
      if (T.ws !== ws) return;
      const was = T.connected;
      T.ws = null;
      T.connected = false;
      T.state = null;
      T.status = 'getrennt';
      leaveTwin();
      if (was) FD.toast('Zwilling getrennt', 'warn');
      else FD.toast('Keine Verbindung zu ' + T.url + ' (twin_node bzw. tools/twin-mock.js gestartet?)', 'err');
      FD.emit('twin');
    };
  };
  /** Schutz-/Warnfeld am Roboter ab-/einschalten (nur Schatten/Zwilling) */
  T.setSafety = function (on) {
    if (!T.connected) return;
    send({ t: 'safety', on: !!on });
  };
  T.disconnect = function () {
    if (T.ws) {
      send({ t: 'base', v: [0, 0, 0] });
      T.ws.close();
    }
  };
  T.setMode = function (m) {
    if (T.mode === 'twin' && m !== 'twin') leaveTwin();
    if (m === 'twin' && T.mode !== 'twin') T.needSync = true; // erst angleichen, dann steuern
    T.mode = m;
    FD.store.set('twinMode', m);
    FD.emit('twin');
  };
  function leaveTwin() {
    if (T._holdOwned) {
      S.hold = false;
      T._holdOwned = false;
    }
    for (const side of C.arms) FD.view && FD.view.setGhost && FD.view.setGhost(side, null);
  }

  // ---------------- Befehle aus der Oberfläche an den Roboter weiterreichen ----------------
  const dist = (a, b) => Math.max(...a.map((x, i) => Math.abs(x - b[i])));
  // Gelenk-PTP (Grundposen-Knöpfe, Teach-In-Replay, …) – Bewegungen der Arm-Demo laufen auf dem Roboter selbst
  const playPTP = S.playPTP;
  S.playPTP = function (side, qGoal, speedFactor, cb) {
    if (T.active() && !(FD.armdemo && FD.armdemo.internal)) {
      send({ t: 'arm', side, task: 'ptp', q: Array.from(qGoal), v: (speedFactor || 0.5) * C.mg.dq[0] * 0.5 });
      T.last.q[side] = Array.from(qGoal);
    }
    return playPTP.apply(this, arguments);
  };
  // Bahn aus Gelenk-Stützstellen (kartesische Gerade aus „FR3 Control“): dieselbe Folge geht an den Roboter
  const playPath = S.playPath;
  S.playPath = function (side, qs, dur, cb, segs) {
    if (T.active() && !T._internal) {
      const L = Math.max(1e-6, ...qs.slice(1).map((q, i) => Math.max(...q.map((x, k) => Math.abs(x - qs[i][k])))));
      const total = qs.slice(1).reduce((s, q, i) => s + Math.max(...q.map((x, k) => Math.abs(x - qs[i][k]))), 0);
      const m = { t: 'arm', side, task: 'path', qs: qs.map((q) => Array.from(q)), v: Math.min(0.5, (1.875 * total) / Math.max(dur, 0.3)), dur, maxStep: L };
      if (T.syncGroup) Object.assign(m, { sync: T.syncGroup.id, syncN: T.syncGroup.n }); // gemeinsamer Start mehrerer Arme
      if (Array.isArray(segs) && segs.length) Object.assign(m, { segs: segs.map((s) => ({ n: s.n, dur: s.dur })), dur: segs.reduce((a, s) => a + s.dur, 0) });
      send(m);
      T.last.q[side] = Array.from(qs[qs.length - 1]);
    }
    return playPath.apply(this, arguments);
  };
  function hookArmDemo() {
    const AD = FD.armdemo;
    if (!AD || AD._twinHooked) return;
    AD._twinHooked = true;
    const req = AD.request,
      stop = AD.stop;
    AD.request = function (side, task) {
      if (T.active()) send({ t: 'arm', side, task });
      return req.apply(this, arguments);
    };
    AD.stop = function () {
      if (T.active()) for (const side of C.arms) send({ t: 'arm', side, task: 'stop' });
      return stop.apply(this, arguments);
    };
    // Arm-Demo der Simulation: Freigabe wie am Roboter (Shift oder RB)
    const en = AD.enabled;
    AD.enabled = () => (T.active() ? !AD.paused && T.enable() : en());
  }

  let acc = 0;
  FD.on('frame', (dt) => {
    hookArmDemo();
    // Schutz-/Warnfeld: in Schatten/Zwilling gilt, was twin_node aus den echten Scans rechnet (sonst würde die Simulation
    // die Felder gegen ihre virtuelle Welt prüfen); ohne frische Meldung wieder die Simulation
    const robotMode = T.connected && (T.mode === 'twin' || T.mode === 'shadow');
    const stAge = T.stateT ? (performance.now() - T.stateT) / 1000 : Infinity;
    S.safety.ext = robotMode && T.state && T.state.safety && stAge < 1 ? T.state.safety : null;
    if (!T.connected) return;
    T.stateAge = stAge;
    const st = T.state;
    const en = T.enable();
    if (T.mode === 'twin') {
      // Totmann losgelassen: laufende Bewegungswünsche verwerfen (nicht nach erneutem Drücken zu Ende führen);
      // beim nächsten Drücken übernimmt die Simulation zuerst den realen Stand (Roboter verwirft ebenfalls)
      if (T._en && !en) {
        discard();
        T._discarded = true;
        T._discardT = performance.now();
      } else if (T._discarded && (en || performance.now() - T._discardT > 400)) {
        // 0,4 s nach dem Loslassen (Roboter hat gebremst) bzw. spätestens beim nächsten Drücken an den realen Stand
        // angleichen – danach ausgelöste Befehle (Knöpfe, Gamepad A/B/X) starten so vom realen Stand
        T._discarded = false;
        T.needSync = T._quietSync = true;
      }
      T._en = en;
      // Sicherheit: vor dem ersten Befehl die Simulation an den Roboter angleichen – sonst würden Arm- und
      // Spine-Sollwerte der Simulation beim ersten Totmann-Druck als Ziel an den Roboter gehen
      if (T.needSync) {
        if (!st || !st.qL || !st.qR) return;
        applyShadow(st);
        T.last.q = { L: st.qL.slice(), R: st.qR.slice() };
        T.last.qT = {};
        T.last.spine = st.spine != null ? st.spine : S.spine.cmd;
        T.last.grip = { L: S.arm.L.gripCmd, R: S.arm.R.gripCmd };
        T.needSync = false;
        if (!T._quietSync) note('info', 'Simulation an den Roboter angeglichen – Zwilling aktiv');
        T._quietSync = false;
      }
      for (const side of C.arms) {
        if (!T.resync[side] || !st || !st['q' + side]) continue;
        const quiet = T.resync[side] === 'quiet';
        T.resync[side] = false;
        syncArm(side, st);
        T.last.q[side] = st['q' + side].slice();
        delete T.last.qT[side];
        if (!quiet) note('info', (side === 'L' ? 'Linker' : 'Rechter') + ' Arm: Abbruch am Roboter – Simulation auf reale Stellung zurückgesetzt');
      }
      // Gamepad am Companion (RB + A/B/X): wie die Knöpfe Home links/rechts bzw. Cart-Demo
      if (T.padAct && T.active()) {
        const act = T.padAct;
        T.padAct = null;
        padAction(act);
      }
      // Simulation läuft nur mit Totmann – wie der Roboter
      S.hold = !en;
      T._holdOwned = true;
      if (st) for (const side of C.arms) FD.view.setGhost(side, st['q' + side] || null);
      // Basis: Lage aus der Odometrie des Roboters (sonst laufen beide Fahrten auseinander); Fahrbefehle gehen an den Roboter
      if (st && st.odom) {
        const keep = S.cmd.vx || S.cmd.vy || S.cmd.w ? [S.cmd.vx, S.cmd.vy, S.cmd.w, S.baseOwner] : null;
        applyBase(st);
        if (keep) S.setBaseCmd(keep[0], keep[1], keep[2], keep[3]);
        S.vel.vx = S.vel.vy = S.vel.w = 0; // Simulation integriert nicht selbst
        if (st.vel) [S.vel.vx, S.vel.vy, S.vel.w] = st.vel;
      }
    } else if (T.mode === 'shadow' && st) applyShadow(st);
    // Abweichung Simulation ↔ Roboter
    if (st) {
      T.dev = {};
      for (const side of C.arms) if (st['q' + side]) T.dev[side] = dist(S.arm[side].q, st['q' + side]);
      if (st.spine != null) T.dev.spine = Math.abs(S.spine.s - st.spine);
    }
    acc += dt;
    if (acc < 0.05) return; // 20 Hz
    acc = 0;
    send({ t: 'hb', en, tw: T.mode === 'twin', seq: (T.seq = (T.seq || 0) + 1) });
    if (T.seq % 20 === 0) {
      T.pingId = T.seq;
      T.pingT = performance.now();
      send({ t: 'ping', id: T.pingId });
    }
    if (T.mode !== 'twin' || !en) return;
    const L = T.last;
    // Basis: manuelle Fahrbefehle (Tastatur, Steuerkreuz, Controller) und Fahrten aus „FR3 Control“ (Zielpose/Wegpunkte,
    // N.opts.fr3; Regelung auf der Odometrie des Roboters); Navigation/Missionen anderer Reiter nur in der Simulation
    if (S.baseOwner === 'manual' || (S.baseOwner === 'nav' && FD.nav.opts && FD.nav.opts.fr3)) send({ t: 'base', v: [S.cmd.vx, S.cmd.vy, S.cmd.w] });
    // Spine
    if (L.spine == null || Math.abs(S.spine.cmd - L.spine) > 0.002) {
      L.spine = S.spine.cmd;
      send({ t: 'spine', target: S.spine.cmd });
    }
    const AD = FD.armdemo;
    for (const side of C.arms) {
      const a = S.arm[side];
      // Greifer
      if (L.grip[side] == null || Math.abs(a.gripCmd - L.grip[side]) > 0.002) {
        L.grip[side] = a.gripCmd;
        send({ t: 'grip', side, w: a.gripCmd });
      }
      // Gelenke/Koordinaten: Ziel senden, sobald der Sollwert 0,3 s ruht (Schieber, Tippen, IK) – der Roboter fährt
      // dorthin per PTP (eine kartesische Gerade der Simulation wird am Roboter zur Gelenkraum-Geraden)
      // nicht nachführen, solange eine Pose-Fahrt geplant wird (Simulation wartet auf die Route des Roboters)
      if (T.poseWait[side] && performance.now() - T.poseWait[side] > 15000) {
        delete T.poseWait[side];
        note('warn', `${side === 'L' ? 'Linker' : 'Rechter'} Arm: keine Route vom Roboter erhalten`);
        L.q[side] = a.qc.slice();
      }
      if ((AD && AD.st[side].task) || S.armBusy(side) || T.poseWait[side]) continue;
      const q = a.qc;
      const prev = L.qT[side];
      if (!prev || dist(prev.q, q) > 1e-4) {
        L.qT[side] = { q: q.slice(), t: performance.now() };
        continue;
      }
      if (performance.now() - prev.t > 300 && (!L.q[side] || dist(L.q[side], q) > 0.01)) {
        L.q[side] = q.slice();
        send({ t: 'arm', side, task: 'ptp', q: q.slice(), v: 0.3 });
      }
    }
  });

  /** Totmann losgelassen: alle laufenden Aufträge der Simulation abbrechen (Schrittketten, Fahrt/Route, Arm-Demo,
   *  Arm-Bewegungen, Spine-Ziel) – der Roboter verwirft seine Aufträge selbst (twin_arms, twin_spine, Watchdog) */
  function discard() {
    const was = (FD.task && FD.task.running) || (FD.nav && FD.nav.active && FD.nav.active()) || C.arms.some((s) => S.armBusy(s)) ||
      (FD.armdemo && C.arms.some((s) => FD.armdemo.st[s].task)) || Math.abs(S.spine.cmd - S.spine.s) > 0.002;
    T.poseWait = {}; // geplante Posen-Fahrten verwerfen (Roboter verwirft ebenfalls)
    if (FD.task && FD.task.running) FD.task.stop();
    if (FD.nav && (FD.nav.active() || FD.nav.route.running)) FD.nav.cancel();
    if (FD.armdemo) for (const s of C.arms) {
      FD.armdemo.st[s].task = null;
      if (FD.armdemo.st[s].queue) FD.armdemo.st[s].queue = [];
    }
    for (const s of C.arms) {
      S.stopPlayer(s);
      S.arm[s].qc = S.arm[s].q.slice();
    }
    S.spine.cmd = S.spine.s;
    if (was) note('info', 'Totmann losgelassen – Bewegung verworfen');
  }
  /** Schatten: Simulation übernimmt den Zustand des Roboters */
  function syncArm(side, st) {
    const q = st['q' + side];
    if (!q) return;
    S.stopPlayer(side);
    if (FD.armdemo) FD.armdemo.st[side].task = null;
    S.arm[side].q = q.slice();
    S.arm[side].qc = q.slice();
    const w = st['grip' + side];
    if (w != null) S.arm[side].grip = S.arm[side].gripCmd = w;
  }
  function applyShadow(st) {
    for (const side of C.arms) syncArm(side, st);
    if (st.spine != null) S.spine.s = S.spine.cmd = st.spine;
    if (st.odom) {
      applyBase(st);
      S.setBaseCmd(0, 0, 0, 'twin');
    }
  }
  /** Basislage der Simulation aus der Odometrie des Roboters (relativ zur Lage beim Verbinden) – mit SLAM auf dem
   *  Roboter (js/slam.js, twin_slam) direkt im Kartenrahmen: Pose = (Karte → Odometrie aus SLAM) ∘ Odometrie */
  function applyBase(st) {
    const mp = FD.slam && FD.slam.mapPose && FD.slam.mapPose(st.odom);
    if (mp) {
      S.base.x = mp.x;
      S.base.y = mp.y;
      S.base.th = mp.th;
      T.odom0 = null; // ohne SLAM-Pose wieder relativ zur dann aktuellen Lage weiterführen
      return;
    }
    {
      if (!T.odom0) T.odom0 = { o: st.odom.slice(), b: { x: S.base.x, y: S.base.y, th: S.base.th } };
      const o0 = T.odom0.o,
        b0 = T.odom0.b;
      const c0 = Math.cos(-o0[2]),
        s0 = Math.sin(-o0[2]);
      const dx = st.odom[0] - o0[0],
        dy = st.odom[1] - o0[1];
      const lx = c0 * dx - s0 * dy,
        ly = s0 * dx + c0 * dy; // Verschiebung im Start-KS des Roboters
      const cb = Math.cos(b0.th),
        sb = Math.sin(b0.th);
      S.base.x = b0.x + cb * lx - sb * ly;
      S.base.y = b0.y + sb * lx + cb * ly;
      S.base.th = b0.th + (st.odom[2] - o0[2]);
    }
  }
})();
