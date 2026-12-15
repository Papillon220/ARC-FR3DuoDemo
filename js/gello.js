/* MobileFR3DuoSim – Franka GELLO Duo: Telegramme des Simulink-Modells GelloRB150, Datenquellen
 * (Demo im Browser, Simulink-Co-Simulation über WebSocket, OpenRB-150 über USB/Web Serial),
 * Kopplung an den Mobile FR3 Duo, Aufzeichnung und Kalibrierhilfe.
 *
 * Telegramm (40 Byte, little endian):
 *   0–1 Kopf A5 5A · 2 Typ 0x10 + Arm (0 links, 1 rechts) · 3 Laufnummer · 4–17 q1…q7 int16 [mrad]
 *   18–19 Griff uint16 [‰ Öffnung] · 20–35 Rohwerte ID 1–8 uint16 [Ticks mod 4096]
 *   36 Status (Bit 0 alle Servos ok, Bit 1 kalibriert, Bit 2 Simulation) · 37 Anzahl Servos · 38 Baud-Index
 *   39 Prüfsumme = Summe Byte 2…38 mod 256
 */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;

  const LEN = 40;
  const BAUDS = ['57600', '1 M', '115200'];
  // Parameter wie simulink/gello_params.m. Rechts = franka_gello_duo.yaml; links: Schulter dieses Exemplars
  // um 180° versetzt (J1/J3 + π, J2 umgekehrter Drehsinn), gemessen in der Ruhepose am 11.11.2026.
  // Umrechnung wie gello_software: q = mod((φ − Offset)·Vorzeichen − Mitte, 2π) − π + Mitte
  const P = {
    signs: { L: [1, 1, 1, -1, 1, 1, 1], R: [1, -1, 1, -1, 1, 1, 1] },
    offs: { L: [3.142, 0, 0, 3.142, 3.142, 4.712, 0], R: [0, 0, 3.142, 3.142, 3.142, 4.712, 0] },
    gripRange: [2.0, 3.22],
    qcal: { L: [-1.57, -0.8, 1.8, -3.0, 1.4, 1.5, -2.1], R: [1.57, -0.8, -1.8, -3.0, -1.4, 1.5, 2.1] },
    mirror: [-1, 1, -1, 1, -1, 1, -1],
  };
  const mkArm = () => ({ q: null, qRaw: null, grip: 1, raw: [0, 0, 0, 0, 0, 0, 0, 0], st: 0, nOk: 0, baud: 0, seq: -1, lost: 0, frames: 0, t: -1e9, rate: 0, valid: false, sim: false, origin: '', cmd: '' });

  const G = (FD.gello = {
    LEN,
    BAUDS,
    P,
    arms: { L: mkArm(), R: mkArm() },
    source: 'off',
    status: 'keine Quelle',
    serial: [], // offene USB-Verbindungen {port, reader, parser, name}
    ws: null,
    stats: { bad: 0, frames: 0 },
    rec: null,
    opt: Object.assign(
      { follow: true, showGello: true, showRobot: true, ghost: false, swap: false, wsUrl: 'ws://localhost:8767', maxAge: 0.3, trim: { L: [0, 0, 0, 0, 0, 0, 0], R: [0, 0, 0, 0, 0, 0, 0] } },
      FD.store ? FD.store.get('gello', {}) : {}
    ),
  });
  G.save = () => FD.store && FD.store.set('gello', G.opt);
  const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now()) / 1000;

  // ------------------------------------------------------------------
  // Telegramme
  // ------------------------------------------------------------------
  /** Prüfsumme über Byte 2 … 38 */
  G.checksum = (b, o) => {
    let s = 0;
    for (let i = 2; i <= 38; i++) s += b[o + i];
    return s & 255;
  };
  /** Telegramm (Uint8Array ab Offset o) → Objekt */
  G.decode = function (b, o) {
    o = o || 0;
    const dv = new DataView(b.buffer, b.byteOffset + o, LEN);
    const q = [];
    for (let i = 0; i < 7; i++) q.push(dv.getInt16(4 + 2 * i, true) / 1000);
    const raw = [];
    for (let i = 0; i < 8; i++) raw.push(dv.getUint16(20 + 2 * i, true));
    const st = b[o + 36];
    return { arm: b[o + 2] & 1, seq: b[o + 3], q, grip: dv.getUint16(18, true) / 1000, raw, st, allOk: !!(st & 1), valid: !!(st & 2), sim: !!(st & 4), nOk: b[o + 37], baud: b[o + 38] };
  };
  /** Objekt → Telegramm (für die Demo-Quelle; gleiche Kodierung wie im Simulink-Modell) */
  G.encode = function (f) {
    const b = new Uint8Array(LEN);
    const dv = new DataView(b.buffer);
    b[0] = 0xa5;
    b[1] = 0x5a;
    b[2] = 0x10 + (f.arm ? 1 : 0);
    b[3] = f.seq & 255;
    for (let i = 0; i < 7; i++) dv.setInt16(4 + 2 * i, FD.clamp(Math.round(f.q[i] * 1000), -32768, 32767), true);
    dv.setUint16(18, Math.round(FD.clamp(f.grip, 0, 1) * 1000), true);
    for (let i = 0; i < 8; i++) dv.setUint16(20 + 2 * i, ((f.raw ? f.raw[i] : 2048) % 4096 + 4096) % 4096, true);
    b[36] = (f.allOk !== false ? 1 : 0) | (f.valid !== false ? 2 : 0) | (f.sim ? 4 : 0);
    b[37] = f.nOk == null ? 8 : f.nOk;
    b[38] = f.baud || 0;
    b[39] = G.checksum(b, 0);
    return b;
  };
  /** Byte-Strom → Telegramme (synchronisiert auf A5 5A, prüft Typ und Prüfsumme) */
  G.Parser = function (onFrame) {
    let buf = new Uint8Array(0);
    this.bad = 0;
    this.feed = (chunk) => {
      const c = chunk instanceof Uint8Array ? chunk : new Uint8Array(chunk);
      const nb = new Uint8Array(buf.length + c.length);
      nb.set(buf);
      nb.set(c, buf.length);
      buf = nb;
      let i = 0;
      while (buf.length - i >= LEN) {
        if (buf[i] !== 0xa5 || buf[i + 1] !== 0x5a || (buf[i + 2] & 0xfe) !== 0x10 || G.checksum(buf, i) !== buf[i + 39]) {
          if (buf[i] === 0xa5 && buf[i + 1] === 0x5a) this.bad++;
          i++;
          continue;
        }
        onFrame(G.decode(buf, i));
        i += LEN;
      }
      buf = buf.slice(i);
    };
  };

  /** Empfangenes Telegramm übernehmen */
  G.onFrame = function (f, origin) {
    let side = f.arm ? 'R' : 'L';
    if (G.opt.swap) side = side === 'L' ? 'R' : 'L';
    const A = G.arms[side];
    const t = now();
    if (A.seq >= 0) A.lost += (f.seq - A.seq - 1 + 256) % 256;
    A.seq = f.seq;
    A.frames++;
    G.stats.frames++;
    A._n = (A._n || 0) + 1;
    if (!A._t0) A._t0 = t;
    if (t - A._t0 >= 1) {
      A.rate = A._n / (t - A._t0);
      A._n = 0;
      A._t0 = t;
    }
    A.t = t;
    A.st = f.st;
    A.nOk = f.nOk;
    A.baud = f.baud;
    A.sim = f.sim;
    A.raw = f.raw;
    A.origin = origin || '';
    A.valid = f.valid;
    if (f.valid) {
      const tr = G.opt.trim[side];
      A.qRaw = f.q;
      A.q = f.q.map((v, i) => v + (tr[i] || 0) * FD.D2R);
      A.grip = f.grip;
    }
    FD.emit && FD.emit('gello', side);
  };
  const feedParser = () => new G.Parser((f) => G.onFrame(f, G.source));

  // ------------------------------------------------------------------
  // Quellen
  // ------------------------------------------------------------------
  G.fresh = (side) => now() - G.arms[side].t < G.opt.maxAge;
  G.resetArms = () => {
    G.arms.L = mkArm();
    G.arms.R = mkArm();
  };
  G.setSource = async function (src) {
    await G.disconnect();
    G.source = src;
    G.resetArms();
    if (src === 'demo') {
      demo.t = 0;
      demo.acc = 0;
      demo.parser = feedParser();
      G.status = 'Demo: simulierter GELLO Duo im Browser (wie Variante „Simulation“ des Simulink-Modells)';
    } else if (src === 'ws') G.connectWs();
    else if (src === 'serial') G.status = navigator.serial ? 'USB: „Controller verbinden“ wählen und den Port des OpenRB-150 auswählen (einmal je Arm)' : 'Web Serial wird von diesem Browser nicht unterstützt – Chrome oder Edge verwenden';
    else G.status = 'keine Quelle';
    FD.emit && FD.emit('gelloSource', src);
  };
  G.disconnect = async function () {
    if (G.ws) {
      const w = G.ws;
      G.ws = null;
      try {
        w.onclose = null;
        w.close();
      } catch (e) {}
    }
    const list = G.serial.splice(0);
    for (const c of list) {
      c.closing = true;
      try {
        if (c.reader) await c.reader.cancel();
      } catch (e) {}
      try {
        await c.port.close();
      } catch (e) {}
    }
  };

  // --- Simulink-Co-Simulation: WebSocket der Bridge (tools/gello-bridge.js) ---
  G.connectWs = function () {
    if (typeof WebSocket === 'undefined') return;
    const url = G.opt.wsUrl;
    G.status = 'verbinde mit ' + url + ' …';
    let ws;
    try {
      ws = new WebSocket(url);
    } catch (e) {
      G.status = 'Ungültige Adresse: ' + url;
      return;
    }
    ws.binaryType = 'arraybuffer';
    const parser = feedParser();
    ws.onopen = () => (G.status = 'verbunden mit der Bridge ' + url + ' – in MATLAB gello_cosim starten');
    ws.onmessage = (ev) => {
      if (ev.data instanceof ArrayBuffer) parser.feed(new Uint8Array(ev.data));
      G.stats.bad = parser.bad;
    };
    ws.onerror = () => (G.status = 'Bridge nicht erreichbar – im Ordner der Web-App „node tools/gello-bridge.js“ starten');
    ws.onclose = () => {
      if (G.ws !== ws) return;
      G.status = 'Verbindung zur Bridge getrennt – neuer Versuch in 2 s';
      setTimeout(() => G.source === 'ws' && G.ws === ws && G.connectWs(), 2000);
    };
    G.ws = ws;
  };

  // --- OpenRB-150 über USB (Web Serial, Chrome/Edge) ---
  G.addSerial = async function (known) {
    if (!navigator.serial) {
      G.status = 'Web Serial wird nicht unterstützt (Chrome oder Edge verwenden)';
      return;
    }
    let ports = [];
    try {
      if (known) ports = (await navigator.serial.getPorts()).filter((p) => !G.serial.some((c) => c.port === p));
      else ports = [await navigator.serial.requestPort()];
    } catch (e) {
      G.status = 'Kein Port gewählt';
      return;
    }
    if (!ports.length) G.status = 'Keine freigegebenen Ports – „Controller verbinden“ verwenden';
    for (const port of ports) openSerial(port);
  };
  async function openSerial(port) {
    const info = port.getInfo ? port.getInfo() : {};
    const name = 'USB ' + (info.usbVendorId ? info.usbVendorId.toString(16).padStart(4, '0') + ':' + (info.usbProductId || 0).toString(16).padStart(4, '0') : '?');
    const c = { port, name, parser: feedParser(), reader: null, closing: false, bytes: 0 };
    try {
      await port.open({ baudRate: 115200, bufferSize: 4096 });
      try {
        await port.setSignals({ dataTerminalReady: true, requestToSend: true });
      } catch (e) {}
    } catch (e) {
      G.status = 'Port lässt sich nicht öffnen (belegt von Simulink, DYNAMIXEL Wizard oder einem anderen Tab?): ' + e.message;
      return;
    }
    G.serial.push(c);
    G.status = G.serial.length + ' Controller verbunden';
    while (port.readable && !c.closing) {
      c.reader = port.readable.getReader();
      try {
        for (;;) {
          const { value, done } = await c.reader.read();
          if (done) break;
          c.bytes += value.length;
          c.parser.feed(value);
          G.stats.bad = c.parser.bad;
        }
      } catch (e) {
        if (!c.closing) G.status = 'USB-Lesefehler: ' + e.message;
      } finally {
        try {
          c.reader.releaseLock();
        } catch (e) {}
      }
    }
    const i = G.serial.indexOf(c);
    if (i >= 0) G.serial.splice(i, 1);
    if (!c.closing) G.status = 'Controller getrennt (' + G.serial.length + ' verbunden)';
  }
  if (typeof navigator !== 'undefined' && navigator.serial)
    navigator.serial.addEventListener('disconnect', (e) => {
      const c = G.serial.find((x) => x.port === e.target);
      if (c) c.closing = true;
      G.status = 'Controller wurde abgesteckt';
    });

  // --- Demo: dieselbe Bewegungsfolge wie die Variante „Simulation“ in Simulink ---
  const sm = (x) => {
    x = Math.min(Math.max(x, 0), 1);
    return x * x * (3 - 2 * x);
  };
  const bump = (t, a, b) => sm((t - a) / 0.4) * (1 - sm((t - b) / 0.4));
  /** Bewegung eines GELLO-Arms zum Zeitpunkt t (Periode 24 s) */
  G.simMotion = function (t, arm) {
    const qwL = [0, -Math.PI / 4, 0, (-3 * Math.PI) / 4, 0, Math.PI / 2, Math.PI / 4];
    const A = [0.45, 0.25, 0.3, 0.35, 0.4, 0.3, 0.7];
    const F = [1, 2, 1, 1, 1.5, 1, 0.5].map((v) => (v * 2 * Math.PI) / 6);
    const Ph = [0, 0, 1, 0.5, 0, 2, 0];
    const tau = t % 24;
    const s = sm((tau - 3) / 3) - sm((tau - 18) / 3);
    const e = sm((tau - 6) / 1.5) * (1 - sm((tau - 16.5) / 1.5));
    const qr = arm ? P.qcal.R : P.qcal.L;
    const qw = arm ? qwL.map((v, i) => v * P.mirror[i]) : qwL;
    const q = qr.map((v, i) => v + s * (qw[i] - v) + e * A[i] * Math.sin(F[i] * t + Ph[i] + arm * 1.3 * F[i]) * (arm ? P.mirror[i] : 1));
    const g = 1 - 0.9 * (bump(tau, 9, 11) + bump(tau, 13, 15));
    return { q, g };
  };
  /** Gelenkwinkel zu Rohwerten (inverse Kalibrierung mit Verschiebung π, nur für Anzeige/Demo) */
  G.rawFromQ = (q, g, side) => {
    const sg = P.signs[side], of = P.offs[side];
    const r = q.map((v, i) => {
      const t = Math.round(((v * sg[i] + of[i] + Math.PI) * 4096) / (2 * Math.PI));
      return ((t % 4096) + 4096) % 4096;
    });
    r.push(Math.round(((P.gripRange[0] + g * (P.gripRange[1] - P.gripRange[0])) * 4096) / (2 * Math.PI)));
    return r;
  };
  const demo = { t: 0, acc: 0, seq: 0, parser: null };
  G.tickDemo = function (dt) {
    if (G.source !== 'demo') return;
    demo.acc += dt;
    while (demo.acc >= 0.04) {
      demo.acc -= 0.04;
      demo.t += 0.04;
      demo.seq = (demo.seq + 1) & 255;
      for (const arm of [0, 1]) {
        const m = G.simMotion(demo.t, arm);
        demo.parser.feed(G.encode({ arm, seq: demo.seq, q: m.q, grip: m.g, raw: G.rawFromQ(m.q, m.g, arm ? 'R' : 'L'), sim: true }));
      }
    }
  };

  // ------------------------------------------------------------------
  // Kopplung an den Mobile FR3 Duo (Gelenkwinkel 1:1, Griff → Öffnungsweite des Robotiq 2F-85)
  // ------------------------------------------------------------------
  G.tickFollow = function () {
    const S = FD.sim;
    if (!S || !G.opt.follow || G.source === 'off') return;
    // Mission oder Demo steuert die Arme – Kopplung pausiert (sonst kämpfen GELLO und Schrittkette um die Sollwerte)
    if ((FD.task && FD.task.running) || (FD.ui && FD.ui.demoState)) {
      for (const side of C.arms) G.arms[side].cmd = 'pausiert (Mission/Demo aktiv)';
      return;
    }
    for (const side of C.arms) {
      const A = G.arms[side];
      if (!A.q || !G.fresh(side)) {
        A.cmd = A.q ? 'keine aktuellen Daten – Arm hält' : '';
        continue;
      }
      const ok = S.setArmCmd(side, A.q, 'gello');
      A.cmd = ok ? 'folgt' : S.estop ? 'NOT-HALT' : S.reflex ? 'Reflex – quittieren' : 'gesperrt (Kollision)';
      const w = A.grip * C.gripper.stroke;
      if (Math.abs(S.arm[side].gripCmd - w) > 0.002) S.setGrip(side, w);
    }
  };
  /** größte Abweichung GELLO-Soll ↔ FR3-Ist [rad] */
  G.followError = (side) => {
    const A = G.arms[side];
    if (!A.q || !FD.sim) return null;
    return A.q.reduce((m, v, i) => Math.max(m, Math.abs(v - FD.sim.arm[side].q[i])), 0);
  };

  // ------------------------------------------------------------------
  // Aufzeichnung (CSV, 25 Hz)
  // ------------------------------------------------------------------
  G.startRec = () => (G.rec = { t0: now(), rows: [], acc: 0 });
  G.stopRec = function () {
    const r = G.rec;
    G.rec = null;
    if (!r || !r.rows.length) return 0;
    const j = [1, 2, 3, 4, 5, 6, 7];
    const head = ['t', ...j.map((i) => 'gelloL_q' + i), 'gelloL_grip', ...j.map((i) => 'gelloR_q' + i), 'gelloR_grip', ...j.map((i) => 'fr3L_q' + i), 'fr3L_grip_m', ...j.map((i) => 'fr3R_q' + i), 'fr3R_grip_m'];
    const f = (v) => (v == null || !Number.isFinite(v) ? '' : v.toFixed(5).replace('.', ','));
    FD.download('gello_duo_' + new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-') + '.csv', head.join(';') + '\n' + r.rows.map((x) => x.map(f).join(';')).join('\n'), 'text/csv;charset=utf-8');
    return r.rows.length;
  };
  G.tickRec = function (dt) {
    if (!G.rec) return;
    G.rec.acc += dt;
    if (G.rec.acc < 0.04) return;
    G.rec.acc = 0;
    const S = FD.sim;
    const L = G.arms.L,
      R = G.arms.R;
    const nul = [null, null, null, null, null, null, null];
    G.rec.rows.push([now() - G.rec.t0, ...(L.q || nul), L.q ? L.grip : null, ...(R.q || nul), R.q ? R.grip : null, ...S.arm.L.q, S.arm.L.grip, ...S.arm.R.q, S.arm.R.grip]);
  };

  // ------------------------------------------------------------------
  // Kalibrierhilfe: GELLO in der Ruhepose (Griffe auf den Stiften) → Montage-Offsets
  // Offset_i = Vielfaches von π/2, das am besten zu φ_i − (q_cal,i + π) · Vorzeichen_i passt
  // (wie get_offsets.py, ROS-Konvention mit Verschiebung π; Vorzeichen bleiben die eingestellten)
  // ------------------------------------------------------------------
  G.calcOffsets = function (side) {
    const A = G.arms[side];
    if (!A.frames) return null;
    const qc = P.qcal[side];
    const res = [];
    for (let i = 0; i < 7; i++) {
      const phi = (A.raw[i] * 2 * Math.PI) / 4096;
      const want = phi - (qc[i] + Math.PI) * P.signs[side][i];
      const k = Math.round(want / (Math.PI / 2));
      let off = k * (Math.PI / 2);
      off = ((off % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
      let err = (want - off) % (2 * Math.PI);
      if (err > Math.PI) err -= 2 * Math.PI;
      if (err < -Math.PI) err += 2 * Math.PI;
      res.push({ off, err });
    }
    return res;
  };

  // ------------------------------------------------------------------
  // Takt (je Bild)
  // ------------------------------------------------------------------
  G.tick = function (dt) {
    G.tickDemo(dt);
    G.tickFollow();
    G.tickRec(dt);
  };
  if (FD.on) FD.on('frame', (dt) => G.tick(dt));
})();
