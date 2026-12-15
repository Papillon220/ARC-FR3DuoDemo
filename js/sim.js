/* MobileFR3DuoSim – Simulationskern: Zeit, holonome Basis, Odometrie, Lidar, Spine, Arme, Greifer, Objekte, Kollision, Akku */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const K = FD.kin,
    M4 = FD.M4,
    V = FD.V3,
    W = FD.world;

  const DT = 0.005; // Integrationsschritt [s]
  const S = (FD.sim = {
    t: 0,
    speed: 1,
    paused: false,
    hold: false,
    estop: false,
    estopReason: '',
    reflex: null, // Kollisionsreaktion der Arme (wie FR3-Reflex), Quittieren über automatic_error_recovery
    base: { x: 0, y: 0, th: 0 },
    vel: { vx: 0, vy: 0, w: 0 }, // Ist-Geschwindigkeit im TMR-KS
    cmd: { vx: 0, vy: 0, w: 0 }, // Soll-Geschwindigkeit im TMR-KS
    baseOwner: 'manual',
    vScale: 0.5, // Geschwindigkeitsbegrenzung relativ zu vmax (Labor: 0,75 m/s)
    odom: { x: 0, y: 0, th: 0 },
    odomCfg: { slip: 0.02, yawNoise: 0.02, sysScale: 1.0, sysYaw: 0.0, imu: true },
    spine: { s: C.spine.nominal, cmd: C.spine.nominal, v: 0 },
    arm: {},
    velScale: 1, // Gelenkgeschwindigkeit relativ zu dq_max
    battery: { soc: 0.82, charging: false, power: 0 },
    scan: { t: -1, beams: [], hz: 15, res: 1, noise: 0.01 },
    safety: { enabled: true, state: 'frei', scale: 1, minDist: Infinity },
    person: { on: false, x: 0, y: 0, k: 0, speed: 0.8, r: 0.25 },
    collisions: [],
    bump: null,
    scope: [],
    trace: [],
    traceTcp: { L: [], R: [] },
    traceMax: 4000,
    players: {}, // laufende Armbewegungen je Seite
  });
  for (const side of C.arms) S.arm[side] = { q: C.qHome.slice(), qc: C.qHome.slice(), grip: C.gripper.stroke, gripCmd: C.gripper.stroke, held: null };

  // ------------------------------------------------------------------
  // Hilfen
  // ------------------------------------------------------------------
  S.frames = { L: null, R: null };
  S.updateKinematics = function () {
    for (const side of C.arms) S.frames[side] = K.chain(side, S.arm[side].q, S.spine.s, S.base);
  };
  S.tcp = (side) => S.frames[side][9];
  S.state = () => ({ qL: S.arm.L.q, qR: S.arm.R.q, s: S.spine.s, base: S.base });
  S.cmdState = () => ({ qL: S.arm.L.qc, qR: S.arm.R.qc, s: S.spine.cmd, base: S.base });

  /** Basis-Footprint (gedrehtes Rechteck) als Box-Objekt */
  const footprint = (b, grow) => ({ x: b.x, y: b.y, w: C.tmr.L + (grow || 0), d: C.tmr.W + (grow || 0), rot: b.th });
  function spinePrint(b) {
    const c = C.spine.col;
    const cx = b.x + Math.cos(b.th) * c.x,
      cy = b.y + Math.sin(b.th) * c.x;
    return { x: cx, y: cy, w: c.w, d: c.d, rot: b.th };
  }
  /** Trennende-Achsen-Test zweier gedrehter Rechtecke */
  function rectsOverlap(a, b) {
    const ca = W.corners(a),
      cb = W.corners(b);
    for (const r of [a, b]) {
      for (const ang of [r.rot, r.rot + Math.PI / 2]) {
        const ax = Math.cos(ang),
          ay = Math.sin(ang);
        let a0 = Infinity,
          a1 = -Infinity,
          b0 = Infinity,
          b1 = -Infinity;
        for (const p of ca) {
          const d = p[0] * ax + p[1] * ay;
          a0 = Math.min(a0, d);
          a1 = Math.max(a1, d);
        }
        for (const p of cb) {
          const d = p[0] * ax + p[1] * ay;
          b0 = Math.min(b0, d);
          b1 = Math.max(b1, d);
        }
        if (a1 < b0 || b1 < a0) return false;
      }
    }
    return true;
  }
  function circleRect(cx, cy, r, b) {
    const c = Math.cos(b.rot),
      s = Math.sin(b.rot);
    const dx = cx - b.x,
      dy = cy - b.y;
    const u = c * dx + s * dy,
      v = -s * dx + c * dy;
    const qx = FD.clamp(u, -b.w / 2, b.w / 2),
      qy = FD.clamp(v, -b.d / 2, b.d / 2);
    return Math.hypot(u - qx, v - qy) < r;
  }
  /** Kollidiert die Basis in Pose b mit der Umgebung? → Name des Hindernisses oder null */
  S.baseCollision = function (b) {
    const fp = footprint(b),
      sp = spinePrint(b);
    for (const o of W.obstacles) {
      if (o.z0 < C.tmr.H && rectsOverlap(fp, o)) return o.label || o.group || 'Hindernis';
      if (o.z0 >= C.tmr.H && o.z0 < C.spine.col.top && rectsOverlap(sp, o)) return (o.label || o.group || 'Hindernis') + ' (Spine)';
    }
    if (S.person.on && circleRect(S.person.x, S.person.y, S.person.r, fp)) return 'Person';
    return null;
  };

  /** Kollision der Arme mit Hindernissen der Umgebung (Kapselpunkte gegen 3D-Quader) */
  /** margin: zusätzlicher Abstand zu Kisten und Würfeln (Planung), 0 = Berührung (Überwachung) */
  S.envCollisions = function (st, margin) {
    const out = [];
    for (const side of C.arms) {
      const F = K.chain(side, side === 'L' ? st.qL : st.qR, st.s, st.base);
      for (const c of K.capsules(F)) {
        for (let k = 0; k <= 4; k++) {
          const p = V.add(c[0], V.scale(V.sub(c[1], c[0]), k / 4));
          for (const o of W.obstacles) {
            if (p[2] < o.z0 - c[2] || p[2] > o.z1 + c[2]) continue;
            if (W.inBox(o, p[0], p[1], c[2] * 0.8)) {
              out.push({ a: side + ' ' + c[3], b: o.label || o.group || 'Hindernis', d: -0.01 });
              break;
            }
          }
        }
      }
    }
    boxCollisions(st, out, margin || 0);
    const seen = {};
    return out.filter((c) => (seen[c.a + c.b] ? false : (seen[c.a + c.b] = true)));
  };
  /**
   * Offene Kisten (W.objects, kind 'box') als Kollisionsobjekte: Boden und vier Wände (12 mm). Geprüft werden die
   * Armkapseln, die beiden Greiferfinger (Robotiq 2F-85: Backen reichen 2,5 cm unter den TCP, geöffnet bis ca. 79 mm
   * seitlich der Achse) und ein gehaltener Würfel. Ausgenommen: eine gehaltene Kiste sowie Greifer/Finger, die an
   * einem Kistengriff greifen.
   */
  const BOX_T = 0.012;
  /**
   * Öffnungsweite der Finger für die Prüfung; S.planFingerW (nur während einer Planung gesetzt) erzwingt z. B. die volle
   * Öffnung, wenn die Bewegung ein Loslassen enthält
   */
  S.planFingerW = null;
  const fingerW = (a) => (S.planFingerW != null ? S.planFingerW : Math.max(a.grip, a.gripCmd));
  function boxParts(b) {
    const [sx, sy, sz] = b.size,
      t = BOX_T;
    return [
      [0, 0, -sz / 2 + t / 2, sx / 2, sy / 2, t / 2],
      [(sx - t) / 2, 0, 0, t / 2, sy / 2, sz / 2],
      [-(sx - t) / 2, 0, 0, t / 2, sy / 2, sz / 2],
      [0, (sy - t) / 2, 0, sx / 2, t / 2, sz / 2],
      [0, -(sy - t) / 2, 0, sx / 2, t / 2, sz / 2],
    ];
  }
  /** Prüfpunkte der Finger (Welt) für Öffnungsweite w */
  S.fingerPoints = function (F, w) {
    const G8 = M4.mul(F[8], M4.rotZ(C.gripper.rotZ));
    const pts = [];
    for (const sgn of [-1, 1]) for (const x of [-0.021, 0.021]) for (const z of [0.11, 0.15, 0.19]) pts.push(M4.apply(G8, [x, sgn * (w / 2 + 0.024), z]));
    return pts;
  };
  function boxCollisions(st, out, m) {
    cubeCollisions(st, out, m);
    const boxes = W.objects.filter((b) => b.kind === 'box' && !b.held);
    if (!boxes.length) return;
    const inv = boxes.map((b) => M4.inv(b.T));
    const parts = boxes.map(boxParts);
    for (const side of C.arms) {
      const a = S.arm[side];
      const F = K.chain(side, side === 'L' ? st.qL : st.qR, st.s, st.base);
      const tcp = M4.pos(F[9]);
      const pts = []; // [Punkt, Radius, Name, gehört zum Greifer]
      for (const c of K.capsules(F)) for (let k = 0; k <= 4; k++) pts.push([V.add(c[0], V.scale(V.sub(c[1], c[0]), k / 4)), c[2], c[3], c[3] === 'Greifer']);
      for (const p of S.fingerPoints(F, fingerW(a))) pts.push([p, 0.012, 'Finger', true]);
      if (a.held && a.held.kind !== 'box' && !S.twoArm(a.held)) pts.push([tcp, 0.033, a.held.name, true]);
      boxes.forEach((b, bi) => {
        // greift dieser Arm gerade an einem Griff der Kiste? → Greifer und Finger dürfen die Kiste berühren
        const atHandle = a.held === b || S.graspPoints(b).some((g) => V.dist(M4.apply(b.T, g), tcp) < 0.08);
        for (const [p, r0, name, isGrip] of pts) {
          if (isGrip && atHandle) continue;
          const r = r0 + m;
          const L = M4.apply(inv[bi], p);
          if (Math.abs(L[0]) > b.size[0] / 2 + r || Math.abs(L[1]) > b.size[1] / 2 + r || Math.abs(L[2]) > b.size[2] / 2 + r) continue;
          for (const q of parts[bi]) {
            const dx = Math.max(Math.abs(L[0] - q[0]) - q[3], 0),
              dy = Math.max(Math.abs(L[1] - q[1]) - q[4], 0),
              dz = Math.max(Math.abs(L[2] - q[2]) - q[5], 0);
            if (dx * dx + dy * dy + dz * dz < r * r) {
              out.push({ a: side + ' ' + name, b: b.name, d: -0.01 });
              break;
            }
          }
        }
      });
    }
  }
  /**
   * Liegende Würfel gegen Finger und gehaltenen Würfel (Arme selbst reichen nicht so tief). Ausgenommen: der Würfel,
   * über bzw. zwischen dessen Backen der Greifer gerade steht (TCP waagerecht < 3 cm von der Würfelmitte)
   */
  function cubeCollisions(st, out, m) {
    const cubes = W.objects.filter((o) => o.kind === 'cube' && !o.held);
    if (!cubes.length) return;
    for (const side of C.arms) {
      const a = S.arm[side];
      const F = K.chain(side, side === 'L' ? st.qL : st.qR, st.s, st.base);
      const tcp = M4.pos(F[9]);
      const pts = S.fingerPoints(F, fingerW(a)).map((p) => [p, 0.012, 'Finger']);
      if (a.held && a.held.kind === 'cube') pts.push([tcp, 0.033, a.held.name]);
      for (const c of cubes) {
        const dx0 = c.T[3] - tcp[0],
          dy0 = c.T[7] - tcp[1];
        if (Math.hypot(dx0, dy0) < 0.03) continue; // Zielwürfel (Greifer steht über bzw. an ihm)
        if (Math.hypot(dx0, dy0) > 0.25 || Math.abs(c.T[11] - tcp[2]) > 0.3) continue;
        const inv = M4.inv(c.T),
          h = c.size[0] / 2;
        for (const [p, r0, name] of pts) {
          const r = r0 + m;
          const L = M4.apply(inv, p);
          const dx = Math.max(Math.abs(L[0]) - h, 0),
            dy = Math.max(Math.abs(L[1]) - h, 0),
            dz = Math.max(Math.abs(L[2]) - c.size[2] / 2, 0);
          if (dx * dx + dy * dy + dz * dz < r * r) {
            out.push({ a: side + ' ' + name, b: c.name, d: -0.01 });
            break;
          }
        }
      }
    }
  }
  /** Alle Kollisionen einer Konfiguration (Selbstkollision, Boden, Umgebung) */
  S.allCollisions = (st, margin) => K.checkCollisions(st, margin || 0).filter((c) => c.d < 0).concat(S.envCollisions(st));

  // ------------------------------------------------------------------
  // Befehle
  // ------------------------------------------------------------------
  S.monitorArms = true; // Kollisionsprüfung der Armbefehle
  /** Manuelle Gelenksollwerte setzen (prüft Grenzen und Kollision); gibt false zurück, wenn gesperrt */
  S.setArmCmd = function (side, q, src) {
    if (S.estop || S.reflex) return false;
    q = K.clampQ(q);
    if (S.monitorArms) {
      const st = S.cmdState();
      const test = Object.assign({}, st, side === 'L' ? { qL: q } : { qR: q });
      const col = S.allCollisions(test);
      if (col.length) {
        const cur = S.allCollisions(st);
        // nur sperren, wenn die Bewegung eine neue Kollision erzeugt bzw. verschlimmert
        if (col.length > cur.length || !cur.length) {
          S.lastBlock = col[0];
          return false;
        }
      }
    }
    if (src !== 'player') S.stopPlayer(side);
    S.arm[side].qc = q;
    return true;
  };
  S.setSpine = function (s) {
    if (S.estop) return false;
    S.spine.cmd = FD.clamp(s, 0, C.spine.stroke);
    return true;
  };
  S.setGrip = function (side, w) {
    if (S.estop) return false;
    S.arm[side].gripCmd = FD.clamp(w, 0, C.gripper.stroke);
    return true;
  };
  S.toggleGrip = function (side) {
    const a = S.arm[side];
    S.setGrip(side, a.gripCmd > C.gripper.stroke / 2 ? 0 : C.gripper.stroke);
  };
  /** Basis: Soll-Geschwindigkeit im TMR-KS, owner = manual | nav | task */
  S.setBaseCmd = function (vx, vy, w, owner) {
    S.cmd.vx = vx;
    S.cmd.vy = vy;
    S.cmd.w = w;
    S.baseOwner = owner || 'manual';
  };

  /** Gelenkraum-PTP mit dem libfranka-MotionGenerator; cb nach Ende */
  S.playPTP = function (side, qGoal, speedFactor, cb) {
    const gen = FD.traj.motionGenerator(S.arm[side].qc.slice(), K.clampQ(qGoal), speedFactor);
    S.players[side] = { kind: 'ptp', t: 0, dur: gen.duration, at: gen.at, cb, goal: qGoal };
  };
  /** Kartesische Gerade (LIN) zum Ziel (4×4 Welt), Dauer aus v [m/s] */
  S.playLIN = function (side, Tgoal, v, cb) {
    const T0 = new Float64Array(S.frames[side][9]);
    const dist = V.dist(M4.pos(T0), M4.pos(Tgoal));
    const dur = Math.max(0.4, (1.875 * dist) / Math.max(0.01, v || 0.1));
    // rest: Startkonfiguration als Ruhelage des Nullraums – sonst zieht die IK den redundanten Arm bei jedem Schritt zur
    // Franka-Grundstellung, er wandert während der Geraden und springt ggf. an einer Gelenkgrenze
    S.players[side] = { kind: 'lin', t: 0, dur, T0, T1: Tgoal, cb, q: S.arm[side].qc.slice(), rest: S.arm[side].qc.slice() };
  };
  /**
   * Bahn aus Gelenk-Stützstellen abfahren (z. B. kartesische Gerade, vorab per IK berechnet): Bahnparameter mit
   * Polynom 5. Ordnung über die Gesamtdauer dur [s], zwischen den Stützstellen linear im Gelenkraum.
   */
  S.playPath = function (side, qs, dur, cb, segs) {
    const n = qs.length;
    if (n < 2) return S.playPTP(side, qs[n - 1], 0.3, cb);
    // segs (optional): Teilstücke [{n: Stützstellen inkl. beider Enden, dur}], aneinandergehängt (gemeinsame
    // Grenzstützstelle) – jedes mit eigenem Polynom 5. Ordnung: Halt nur an den Grenzen (Umkehrpunkte), keine Pause
    const sg = S.pathSegs(n, dur, segs);
    S.players[side] = {
      kind: 'path',
      t: 0,
      dur: sg.T,
      cb,
      goal: qs[n - 1],
      segs: sg.list,
      at(t) {
        const u = S.pathIndex(sg, t);
        const i = Math.min(n - 2, Math.floor(u)),
          f = u - i;
        return qs[i].map((x, k) => x + (qs[i + 1][k] - x) * f);
      },
    };
  };
  /** Zeitgesetz einer Bahn aus Teilstücken: Liste {k0 (erster Index), m (Abschnitte), t0, d} und Gesamtdauer T */
  S.pathSegs = function (n, dur, segs) {
    if (!Array.isArray(segs) || !segs.length) return { list: [{ k0: 0, m: n - 1, t0: 0, d: Math.max(0.3, dur) }], T: Math.max(0.3, dur) };
    const list = [];
    let k0 = 0,
      t0 = 0;
    for (const s of segs) {
      const d = Math.max(0.05, +s.dur || 0);
      list.push({ k0, m: Math.max(1, s.n - 1), t0, d });
      k0 += Math.max(1, s.n - 1);
      t0 += d;
    }
    return { list, T: t0 };
  };
  /** Gebrochener Stützstellen-Index zur Zeit t */
  S.pathIndex = function (sg, t) {
    let s = sg.list[sg.list.length - 1];
    for (const x of sg.list)
      if (t < x.t0 + x.d) {
        s = x;
        break;
      }
    return s.k0 + FD.traj.quintic(Math.min(1, Math.max(0, (t - s.t0) / s.d))) * s.m;
  };
  S.stopPlayer = function (side) {
    if (S.players[side]) delete S.players[side];
  };
  S.armBusy = (side) => !!S.players[side];

  S.triggerEstop = function (reason) {
    S.estop = true;
    S.estopReason = reason || 'NOT-HALT betätigt';
    S.setBaseCmd(0, 0, 0, 'manual');
    for (const side of C.arms) S.stopPlayer(side);
    FD.emit('estop');
  };
  S.ackEstop = function () {
    S.estop = false;
    S.estopReason = '';
    FD.emit('estop');
  };
  S.triggerReflex = function (c) {
    S.reflex = c;
    for (const side of C.arms) {
      S.stopPlayer(side);
      S.arm[side].qc = S.arm[side].q.slice();
    }
    FD.emit('reflex');
  };
  /** entspricht FrankaRobot.automatic_error_recovery() */
  S.errorRecovery = function () {
    S.reflex = null;
    S.bump = null;
    FD.emit('reflex');
  };

  // ------------------------------------------------------------------
  // Objekte: Greifen, Halten, Ablegen
  // ------------------------------------------------------------------
  /** Greifpunkte eines Objekts im Objekt-KS (Tablett, Kiste: zwei Griffe an den Stirnseiten) */
  S.graspPoints = function (o) {
    if (o.kind === 'tray') return [[o.size[0] / 2 - 0.02, 0, 0], [-o.size[0] / 2 + 0.02, 0, 0]];
    if (o.kind === 'box') return [[o.size[0] / 2 - 0.02, 0, o.size[2] / 2 - 0.012], [-o.size[0] / 2 + 0.02, 0, o.size[2] / 2 - 0.012]];
    return [[0, 0, 0]];
  };
  /** Nutzlast eines Arms für Objekte: FR3-Nutzlast abzüglich Greifer */
  S.objPayload = C.payload - C.gripper.mass;
  /** Objekt mit zwei Griffen – wird zweiarmig gehandhabt */
  S.twoArm = (o) => S.graspPoints(o).length > 1;
  S.graspWidth = (o) => (S.twoArm(o) ? 0.02 : Math.min(o.size[0], o.size[1]));
  function tryGrasp(side) {
    const a = S.arm[side];
    const Tt = S.frames[side][9];
    const pt = M4.pos(Tt);
    const zt = M4.col(Tt, 2);
    for (const o of W.objects) {
      if (o.held && o.held[side]) continue;
      for (const gp of S.graspPoints(o)) {
        const pw = M4.apply(o.T, gp);
        const d = V.sub(pw, pt);
        const along = V.dot(d, zt);
        const lat = V.norm(V.sub(d, V.scale(zt, along)));
        if (Math.abs(along) < 0.03 && lat < 0.025 && a.grip <= S.graspWidth(o) + 0.004) {
          if (!o.held) o.restZ = o.T[11];
          o.inBox = null; // aus einer Kiste genommen
          o.held = o.held || {};
          o.held[side] = M4.mul(M4.inv(Tt), o.T);
          a.held = o;
          FD.emit('objects');
          return o;
        }
      }
    }
    return null;
  }
  function release(side) {
    const a = S.arm[side];
    const o = a.held;
    if (!o) return;
    delete o.held[side];
    a.held = null;
    if (!Object.keys(o.held).length) {
      o.held = null;
      dropObject(o);
    }
    FD.emit('objects');
  }
  /** Objekt aufrichten und auf die nächste Fläche darunter fallen lassen (bzw. in eine offene Kiste darunter) */
  function dropObject(o) {
    const p = M4.pos(o.T);
    const yaw = Math.atan2(o.T[4], o.T[0]);
    const bottom = p[2] - o.size[2] / 2;
    const bx = o.kind === 'box' ? null : boxBelow(p, bottom);
    if (bx) {
      // in die Kiste: auf den Boden, innerhalb der Wände
      const L = M4.apply(M4.inv(bx.T), p);
      const m = Math.max(o.size[0], o.size[1]) / 2 + 0.014;
      const lx = FD.clamp(L[0], -bx.size[0] / 2 + m, bx.size[0] / 2 - m),
        ly = FD.clamp(L[1], -bx.size[1] / 2 + m, bx.size[1] / 2 - m);
      const yb = Math.atan2(bx.T[4], bx.T[0]);
      o.T = M4.mul(bx.T, M4.mul(M4.trans(lx, ly, -bx.size[2] / 2 + 0.012 + o.size[2] / 2), M4.rotZ(yaw - yb)));
      o.inBox = { box: bx, rel: M4.mul(M4.inv(bx.T), o.T) };
      return;
    }
    const z = W.supportZ(p[0], p[1], bottom + 0.02);
    o.T = M4.mul(M4.trans(p[0], p[1], z + o.size[2] / 2), M4.rotZ(yaw));
    carryContents(o);
  }
  /** offene Kiste, über deren Öffnung ein losgelassenes Objekt liegt (Unterkante oberhalb des Kistenbodens) */
  function boxBelow(p, bottom) {
    for (const b of W.objects) {
      if (b.kind !== 'box' || !b.empty) continue;
      const L = M4.apply(M4.inv(b.T), p);
      if (Math.abs(L[0]) < b.size[0] / 2 - 0.012 && Math.abs(L[1]) < b.size[1] / 2 - 0.012 && bottom > b.T[11] - b.size[2] / 2 - 0.01 && bottom < b.T[11] + b.size[2] / 2 + 0.25) return b;
    }
    return null;
  }
  /** Inhalt einer Kiste mitführen */
  function carryContents(b) {
    if (b.kind !== 'box') return;
    for (const o of W.objects) if (o.inBox && o.inBox.box === b && !o.held) o.T = M4.mul(b.T, o.inBox.rel);
  }
  /** Masse eines Objekts samt Inhalt */
  S.totalMass = (b) => W.objects.reduce((m, o) => m + (o.inBox && o.inBox.box === b && !o.held ? o.mass : 0), b.mass);
  S.resetObjects = function () {
    for (const side of C.arms) S.arm[side].held = null;
    for (const o of W.objects) {
      o.held = null;
      o.inBox = null;
      o.T = new Float64Array(o.home);
    }
    FD.emit('objects');
  };
  function updateHeld() {
    for (const o of W.objects) {
      if (!o.held) continue;
      const sides = Object.keys(o.held);
      const master = sides[0];
      const Tn = M4.mul(S.frames[master][9], o.held[master]);
      const mass = S.totalMass(o);
      if (sides.length === 1 && mass > S.objPayload && Tn[11] > o.restZ + 0.01) {
        // ein Arm allein: Nutzlast überschritten – Objekt lässt sich nicht anheben und rutscht aus dem Greifer
        FD.toast(o.name + ': ' + mass.toFixed(1) + ' kg > Nutzlast ' + S.objPayload.toFixed(1) + ' kg (FR3 abzügl. Greifer) – ' + C.armName[master] + ' kann das Objekt nicht allein heben', 'warn');
        S.arm[master].held = null;
        S.arm[master].grip = Math.min(S.arm[master].grip, S.arm[master].gripCmd); // Backen schließen ins Leere
        o.held = null;
        o.strain = 0;
        dropObject(o);
        FD.emit('objects');
        continue;
      }
      o.T = Tn;
      carryContents(o);
      if (sides.length === 2) {
        // zweihändig: Zwangsbedingung prüfen – weichen die Greiferposen voneinander ab, rutscht das Objekt aus Greifer 2
        const T2 = M4.mul(S.frames[sides[1]][9], o.held[sides[1]]);
        o.strain = V.dist(M4.pos(o.T), M4.pos(T2));
        if (o.strain > 0.03) {
          FD.toast(o.name + ': Zwangskraft zu groß – rutscht aus ' + C.armName[sides[1]], 'warn');
          delete o.held[sides[1]];
          S.arm[sides[1]].held = null;
        }
      } else o.strain = 0;
    }
  }
  function gripStep(side, dt) {
    const a = S.arm[side];
    const before = a.grip;
    const v = C.gripper.vmax * dt;
    let target = a.gripCmd;
    if (a.held) target = Math.max(target, S.graspWidth(a.held)); // hält Objekt: Backen liegen am Objekt an
    a.grip += FD.clamp(target - a.grip, -v, v);
    if (!a.held && a.gripCmd < before && a.grip < before) tryGrasp(side);
    if (a.held && a.gripCmd > S.graspWidth(a.held) + 0.006) release(side);
  }

  // ------------------------------------------------------------------
  // Lidar
  // ------------------------------------------------------------------
  S.scanNow = function () {
    const sc = S.scan;
    const beams = [];
    const circles = S.person.on ? [{ x: S.person.x, y: S.person.y, r: S.person.r }] : null;
    const c = Math.cos(S.base.th),
      s = Math.sin(S.base.th);
    const step = sc.res * FD.D2R;
    C.lidar.forEach((L, li) => {
      const ox = S.base.x + c * L.x - s * L.y,
        oy = S.base.y + s * L.x + c * L.y;
      for (let a = -C.lidarFov / 2; a <= C.lidarFov / 2 + 1e-9; a += step) {
        const ab = L.yaw + a; // Winkel im TMR-KS
        const aw = S.base.th + ab;
        let r = W.raycast(ox, oy, Math.cos(aw), Math.sin(aw), C.lidarRange, circles);
        const hit = r < C.lidarRange;
        if (hit) r = Math.max(0.05, r + sc.noise * FD.randn());
        beams.push({ lx: L.x, ly: L.y, a: ab, r, hit, li }); // li = Lidar (0 vorn links, 1 hinten rechts)
      }
    });
    sc.beams = beams;
    sc.t = S.t;
    FD.emit('scan');
  };
  /** Scanpunkte in Weltkoordinaten bezogen auf eine (geschätzte) Pose */
  S.scanPoints = function (pose) {
    const b = pose || S.base;
    const c = Math.cos(b.th),
      s = Math.sin(b.th);
    const out = [];
    for (const bm of S.scan.beams) {
      if (!bm.hit) continue;
      const px = bm.lx + Math.cos(bm.a) * bm.r,
        py = bm.ly + Math.sin(bm.a) * bm.r;
      out.push([b.x + c * px - s * py, b.y + s * px + c * py]);
    }
    return out;
  };

  // ------------------------------------------------------------------
  // Sicherheitsfelder (nanoScan3): Warnfeld verlangsamt, Schutzfeld hält an – Feldgröße wächst mit dem Bremsweg
  // Am realen TMR rechnet twin_node dasselbe aus den echten Scans (ros2/tmr_twin/tmr_twin/scan_safety.py) und meldet es
  // im Zustand (state.safety); in den Robotermodi setzt js/twin.js das als S.safety.ext – dann wird nur übernommen.
  // ------------------------------------------------------------------
  /** Schutz- und Warnfeld [m] bei Ist-Geschwindigkeit v [m/s] (identisch in scan_safety.py) */
  S.safetyFields = function (v) {
    const prot = 0.06 + (v * v) / (2 * C.tmr.amax);
    return { prot, warn: prot + 0.3 + 0.8 * v };
  };
  // Rampen der erlaubten Geschwindigkeit, Hysterese am Schutzfeld (wie DEFAULTS in scan_safety.py)
  const SF_DEC = 1.0, // m/s² – erlaubte Geschwindigkeit sinkt höchstens so schnell (außer Schutzfeld: sofort 0)
    SF_ACC = 0.5, // m/s² – und steigt nach Warnfeld/Stopp höchstens so schnell wieder
    SF_HYST = 0.02; // m – Schutzfeld gibt erst bei d > p + 2 cm wieder frei
  function safetyCheck(dt) {
    const sf = S.safety;
    if (sf.ext) {
      const e = sf.ext;
      sf.state = e.on ? e.state : 'frei';
      sf.scale = e.on && Number.isFinite(e.scale) ? e.scale : 1;
      sf.prot = e.prot;
      sf.warn = e.warn;
      sf.minDist = e.dmin == null ? Infinity : e.dmin;
      sf.rotOk = e.rotOk !== false;
      return;
    }
    const v = Math.hypot(S.cmd.vx, S.cmd.vy);
    // Feldgröße nach der Soll-Geschwindigkeit (Fahrbefehl) – mit der gemessenen Geschwindigkeit entstünde am realen TMR
    // ein Regelkreis (verrauschte, verzögerte Odometrie → Felder zittern, Stopp und Anfahren im Wechsel)
    const { prot, warn } = S.safetyFields(v);
    sf.prot = prot;
    sf.warn = warn;
    if (!sf.enabled || sf.muted || !S.scan.beams.length || (v < 0.01 && Math.abs(S.cmd.w) < 0.01)) {
      sf.state = 'frei';
      sf.scale = 1;
      sf.vlim = Infinity;
      sf.stopped = false;
      return;
    }
    // Abstand der Scanpunkte zum Footprint in Bewegungsrichtung (TMR-KS)
    const dir = v > 0.01 ? [S.cmd.vx / v, S.cmd.vy / v] : null;
    let dmin = Infinity;
    const hx = C.tmr.L / 2,
      hy = C.tmr.W / 2;
    for (const bm of S.scan.beams) {
      if (!bm.hit) continue;
      const px = bm.lx + Math.cos(bm.a) * bm.r,
        py = bm.ly + Math.sin(bm.a) * bm.r;
      const dx = Math.max(Math.abs(px) - hx, 0),
        dy = Math.max(Math.abs(py) - hy, 0);
      const d = Math.hypot(dx, dy);
      // Feldumschaltung nach Fahrtrichtung: Punkte hinter dem Roboter (bezogen auf die Bewegungsrichtung) zählen nicht –
      // auch nicht dicht am Footprint, sonst kommt der TMR z. B. von der Ladestation (3 cm Abstand) nicht mehr weg
      if (dir && px * dir[0] + py * dir[1] < 0) continue;
      if (d < dmin) dmin = d;
    }
    sf.minDist = dmin;
    sf.stopped = dmin < prot + (sf.stopped ? SF_HYST : 0);
    let state = 'frei',
      scale = 1;
    if (sf.stopped) {
      state = 'schutz';
      scale = 0;
    } else if (dmin < warn) {
      state = 'warn';
      scale = FD.clamp((dmin - prot) / (warn - prot), 0.2, 1);
      if (v > 1e-6) scale = Math.min(scale, Math.sqrt(2 * SF_DEC * (dmin - prot)) / v); // sanfter Halt am Schutzfeldrand
    }
    // erlaubte Geschwindigkeit mit Rampen führen
    const target = state === 'frei' ? Infinity : scale * v;
    if (sf.vlim == null) sf.vlim = Infinity;
    if (state === 'schutz') sf.vlim = 0;
    else if (target < sf.vlim) {
      if (!Number.isFinite(sf.vlim)) sf.vlim = Math.hypot(S.vel.vx, S.vel.vy);
      sf.vlim = Math.max(target, sf.vlim - SF_DEC * dt);
    } else if (target > sf.vlim) {
      sf.vlim = Math.min(target, sf.vlim + SF_ACC * dt);
      if (!Number.isFinite(target) && sf.vlim >= v) sf.vlim = Infinity;
    }
    sf.state = state;
    sf.scale = v < 1e-6 ? 1 : Math.min(1, sf.vlim / v);
    // Drehen auf der Stelle bleibt im Schutzfall erlaubt, wenn nichts direkt am Footprint ist
    sf.rotOk = dmin > 0.08;
  }

  // ------------------------------------------------------------------
  // Integrationsschritt
  // ------------------------------------------------------------------
  function stepBase(dt) {
    const t = C.tmr;
    const vlim = t.vmax * S.vScale,
      wlim = t.wmax * Math.max(0.3, S.vScale);
    let vx = S.cmd.vx,
      vy = S.cmd.vy,
      w = S.cmd.w;
    const vn = Math.hypot(vx, vy);
    if (vn > vlim) (vx *= vlim / vn), (vy *= vlim / vn);
    w = FD.clamp(w, -wlim, wlim);
    if (S.estop || S.hold) vx = vy = w = 0;
    const sf = S.safety;
    if (sf.enabled && !sf.muted && (sf.state !== 'frei' || sf.scale < 1)) {
      vx *= sf.scale;
      vy *= sf.scale;
      if (sf.state === 'schutz' && !sf.rotOk) w = 0;
    }
    // Beschleunigungsgrenzen (Not-Halt: Kategorie 0, Bremsen mit 3·a_max)
    const am = (S.estop ? 3 : 1) * t.amax * dt,
      al = (S.estop ? 3 : 1) * t.alphamax * dt;
    const dvx = vx - S.vel.vx,
      dvy = vy - S.vel.vy,
      dn = Math.hypot(dvx, dvy);
    if (dn > am) {
      S.vel.vx += (dvx / dn) * am;
      S.vel.vy += (dvy / dn) * am;
    } else {
      S.vel.vx = vx;
      S.vel.vy = vy;
    }
    S.vel.w += FD.clamp(w - S.vel.w, -al, al);
    const v = S.vel;
    if (Math.abs(v.vx) + Math.abs(v.vy) + Math.abs(v.w) < 1e-9) return;
    const b = S.base;
    const thm = b.th + (v.w * dt) / 2;
    const nb = { x: b.x + (Math.cos(thm) * v.vx - Math.sin(thm) * v.vy) * dt, y: b.y + (Math.sin(thm) * v.vx + Math.cos(thm) * v.vy) * dt, th: FD.wrapPi(b.th + v.w * dt) };
    const hit = S.baseCollision(nb);
    if (hit) {
      if (!S.bump) {
        S.bump = hit;
        FD.toast('Kollision der Basis mit „' + hit + '“ – Bewegung gestoppt', 'err');
        FD.emit('bump', hit);
      }
      S.vel.vx = S.vel.vy = S.vel.w = 0;
      return;
    }
    if (S.bump && Math.hypot(v.vx, v.vy) > 0.02) S.bump = null;
    // Odometrie: Radweg mit systematischem (Skalierung, Gierdrift) und zufälligem Fehler (Schlupf)
    const oc = S.odomCfg;
    const dx = v.vx * dt,
      dy = v.vy * dt,
      dth = v.w * dt;
    const dl = Math.hypot(dx, dy);
    const ox = dx * oc.sysScale + FD.randn() * oc.slip * Math.abs(dx) * 3,
      oy = dy * oc.sysScale + FD.randn() * oc.slip * Math.abs(dy) * 3;
    let oth = dth * (oc.imu ? 1 : oc.sysScale) + oc.sysYaw * dl + FD.randn() * oc.yawNoise * (Math.abs(dth) + dl) * (oc.imu ? 0.2 : 1) * 3;
    const o = S.odom;
    const om = o.th + oth / 2;
    o.x += Math.cos(om) * ox - Math.sin(om) * oy;
    o.y += Math.sin(om) * ox + Math.cos(om) * oy;
    o.th = FD.wrapPi(o.th + oth);
    S.base = nb;
    S.odoDist = (S.odoDist || 0) + dl;
  }

  function stepSpine(dt) {
    const sp = S.spine;
    const err = sp.cmd - sp.s;
    const vStop = Math.sqrt(2 * C.spine.amax * Math.abs(err));
    let vt = S.estop || S.hold ? 0 : Math.sign(err) * Math.min(C.spine.vmax, vStop, Math.abs(err) / dt);
    sp.v += FD.clamp(vt - sp.v, -C.spine.amax * dt * 2, C.spine.amax * dt * 2);
    if (Math.abs(err) < 1e-5 && Math.abs(sp.v) < 1e-3) {
      sp.v = 0;
      sp.s = sp.cmd;
      return;
    }
    sp.s = FD.clamp(sp.s + sp.v * dt, 0, C.spine.stroke);
  }

  function stepPlayers(dt) {
    for (const side of C.arms) {
      const p = S.players[side];
      if (!p || S.hold || S.estop || S.reflex) continue;
      p.t += dt;
      const done = p.t >= p.dur;
      if (p.kind === 'ptp' || p.kind === 'path') S.arm[side].qc = K.clampQ(p.at(Math.min(p.t, p.dur)));
      else if (p.kind === 'lin') {
        const s = FD.traj.quintic(p.t / p.dur);
        const Tg = FD.traj.interpPose(p.T0, p.T1, s);
        const r = K.ik({ side, target: Tg, q: p.q, s: S.spine.s, base: S.base, iters: 20, rest: p.rest });
        p.q = r.q;
        S.arm[side].qc = r.q;
        if (!r.ok && r.ep > 0.01) p.err = 'Ziel nicht erreichbar';
      }
      if (done) {
        delete S.players[side];
        if (p.cb) p.cb(p);
      }
    }
  }

  function stepArms(dt) {
    for (const side of C.arms) {
      const a = S.arm[side];
      if (S.estop) a.qc = a.q.slice(); // Kategorie 1: kontrolliert anhalten
      for (let i = 0; i < 7; i++) {
        const lim = C.dqMax[i] * S.velScale * dt;
        a.q[i] += FD.clamp(a.qc[i] - a.q[i], -lim, lim);
      }
      gripStep(side, dt);
    }
  }

  function stepPerson(dt) {
    const P = S.person;
    if (!P.on || !W.personPath) return;
    const path = W.personPath;
    const tgt = path[(P.k + 1) % path.length];
    const dx = tgt[0] - P.x,
      dy = tgt[1] - P.y,
      d = Math.hypot(dx, dy);
    // bleibt stehen, wenn der Roboter direkt im Weg ist
    const db = Math.hypot(S.base.x - P.x, S.base.y - P.y);
    const ahead = db < 1.0 && ((S.base.x - P.x) * dx + (S.base.y - P.y) * dy) / Math.max(d, 1e-6) > 0;
    if (ahead) return;
    if (d < 0.05) P.k = (P.k + 1) % path.length;
    else {
      P.x += (dx / d) * P.speed * dt;
      P.y += (dy / d) * P.speed * dt;
    }
  }
  S.setPerson = function (on) {
    S.person.on = on && !!W.personPath;
    if (S.person.on) {
      S.person.k = 0;
      S.person.x = W.personPath[0][0];
      S.person.y = W.personPath[0][1];
    }
  };

  function stepBattery(dt) {
    const bt = S.battery;
    const v = Math.hypot(S.vel.vx, S.vel.vy);
    const armP = C.arms.reduce((s, side) => s + (S.players[side] ? 120 : 40), 0);
    bt.power = 180 + 260 * v + 60 * Math.abs(S.vel.w) + Math.abs(S.spine.v) * 300 + armP;
    const cap = C.tmr.battery.V * C.tmr.battery.Ah * 3600; // J
    bt.charging = S.isDocked();
    const pin = bt.charging ? 1000 : 0; // Wiferion CW1000
    bt.soc = FD.clamp(bt.soc + ((pin - bt.power) * dt * (S.batteryTimeScale || 1)) / cap, 0, 1);
  }
  /** Spannung aus Ladezustand (Tabelle im Handbuch, Kap. 5.3.5) */
  S.batteryVoltage = function () {
    const tab = C.tmr.battery.socV;
    const p = S.battery.soc * 100;
    for (let i = 0; i < tab.length - 1; i++) {
      const [v0, s0] = tab[i],
        [v1, s1] = tab[i + 1];
      if (p <= s0 && p >= s1) return v1 + ((p - s1) / (s0 - s1)) * (v0 - v1);
    }
    return tab[0][0];
  };
  /** Steht der TMR so über dem Ladepad, dass induktiv geladen wird (Toleranz ±8 cm, ±8°)? */
  S.isDocked = function () {
    const ch = W.charger;
    if (!ch) return false;
    const d = ch.dock;
    return Math.hypot(S.base.x - d.x, S.base.y - d.y) < 0.08 && Math.abs(FD.wrapPi(S.base.th - d.th)) < 8 * FD.D2R && Math.hypot(S.vel.vx, S.vel.vy) < 0.01;
  };

  /** Ideale IMU im TMR-KS aus der Basisbewegung seit dem letzten Scope-Sample: [ωx, ωy, ωz, ax, ay, az, ωz Odometrie]
   *  (a = spezifische Kraft wie am Sensor: dv/dt + ω × v, im Stand a_z = +g; ebener Boden → ωx = ωy = 0) */
  function imuVirtual(prev) {
    const v = S.vel,
      dt = prev ? S.t - prev.t : 0;
    if (!prev || !(dt > 1e-4) || dt > 0.1) return [0, 0, v.w, 0, 0, 9.81, v.w];
    const ax = (v.vx - prev.v[0]) / dt - v.w * v.vy,
      ay = (v.vy - prev.v[1]) / dt + v.w * v.vx;
    return [0, 0, v.w, ax, ay, 9.81, FD.wrapPi(S.odom.th - prev.o[2]) / dt];
  }

  function sampleScope() {
    const est = FD.loc && FD.loc.est;
    const tl = M4.pos(S.frames.L[9]),
      tr = M4.pos(S.frames.R[9]);
    const imu = imuVirtual(S.scope[S.scope.length - 1]);
    S.scope.push({
      imu,
      t: S.t,
      b: [S.base.x, S.base.y, S.base.th],
      o: [S.odom.x, S.odom.y, S.odom.th],
      e: est ? [est.x, est.y, est.th] : null,
      v: [S.vel.vx, S.vel.vy, S.vel.w],
      vc: [S.cmd.vx, S.cmd.vy, S.cmd.w],
      s: S.spine.s,
      sc: S.spine.cmd,
      qL: S.arm.L.q.slice(),
      qR: S.arm.R.q.slice(),
      qLc: S.arm.L.qc.slice(),
      qRc: S.arm.R.qc.slice(),
      pL: tl,
      pR: tr,
      wL: S.manip ? S.manip.L : null,
      wR: S.manip ? S.manip.R : null,
      soc: S.battery.soc * 100,
    });
    if (S.scope.length > 6200) S.scope.splice(0, S.scope.length - 6000);
  }
  function sampleTrace() {
    const tr = S.trace;
    const last = tr[tr.length - 1];
    if (!last || Math.hypot(last[0] - S.base.x, last[1] - S.base.y) > 0.03) {
      tr.push([S.base.x, S.base.y]);
      if (tr.length > S.traceMax) tr.splice(0, tr.length - S.traceMax);
    }
    for (const side of C.arms) {
      const p = M4.pos(S.frames[side][9]);
      const t2 = S.traceTcp[side];
      const l2 = t2[t2.length - 1];
      if (!l2 || V.dist(l2, p) > 0.005) {
        t2.push(p);
        if (t2.length > S.traceMax) t2.splice(0, t2.length - S.traceMax);
      }
    }
  }

  let scopeAcc = 0,
    colAcc = 0,
    traceAcc = 0;
  S.frame = function (dtReal) {
    if (S.paused) return;
    let rem = dtReal * S.speed;
    while (rem > 1e-9) {
      const dt = Math.min(DT, rem);
      rem -= dt;
      S.t += dt;
      if (FD.nav) FD.nav.tick(dt);
      if (FD.task) FD.task.tick(dt);
      if (FD.teach) FD.teach.tick(dt);
      safetyCheck(dt);
      stepBase(dt);
      stepSpine(dt);
      stepPlayers(dt);
      stepArms(dt);
      stepPerson(dt);
      stepBattery(dt);
      S.updateKinematics();
      updateHeld();
      if (S.t - S.scan.t >= 1 / S.scan.hz) {
        S.scanNow();
        if (FD.loc) FD.loc.onScan();
      }
      scopeAcc += dt;
      if (scopeAcc >= 0.02) {
        scopeAcc = 0;
        sampleScope();
      }
      traceAcc += dt;
      if (traceAcc >= 0.05) {
        traceAcc = 0;
        sampleTrace();
      }
    }
    // Kollisionsüberwachung der Arme (Ist-Stellung) – Reflex wie beim FR3
    colAcc += dtReal;
    if (colAcc > 0.1) {
      colAcc = 0;
      S.collisions = S.allCollisions(S.state(), 0);
      if (S.collisions.length && S.monitorArms && !S.reflex && C.arms.some((s) => S.players[s])) S.triggerReflex(S.collisions[0]);
      S.manip = {};
      for (const side of C.arms) S.manip[side] = K.manipulability(K.jacobian(S.frames[side]));
    }
  };

  S.reset = function (keepScenario) {
    S.t = 0;
    S.paused = false;
    S.hold = false;
    S.estop = false;
    S.reflex = null;
    S.bump = null;
    const st = W.places.Start || { x: 0, y: 0, th: 0 };
    S.base = { x: st.x, y: st.y, th: st.th };
    S.odom = { x: st.x, y: st.y, th: st.th };
    S.vel = { vx: 0, vy: 0, w: 0 };
    S.cmd = { vx: 0, vy: 0, w: 0 };
    S.spine = { s: C.spine.nominal, cmd: C.spine.nominal, v: 0 };
    for (const side of C.arms) {
      const q = (FD.poses && FD.poses[W.armPose || 'home'] && FD.poses[W.armPose || 'home'][side]) || C.qHome;
      S.arm[side] = { q: q.slice(), qc: q.slice(), grip: C.gripper.stroke, gripCmd: C.gripper.stroke, held: null };
    }
    S.players = {};
    S.scope = [];
    S.trace = [];
    S.traceTcp = { L: [], R: [] };
    S.odoDist = 0;
    if (!keepScenario) S.resetObjects();
    S.setPerson(S.person.on);
    S.updateKinematics();
    S.scan.t = -1;
    S.scanNow();
    if (FD.nav) FD.nav.cancel();
    if (FD.task) FD.task.stop();
    if (FD.loc) FD.loc.reset();
    FD.emit('reset');
  };
  S.loadScenario = function (key) {
    W.load(key);
    FD.store.set('scenario', W.scenario);
    S.reset(true);
    S.resetObjects();
  };
  /** Basis direkt versetzen (Teleport, z. B. „Roboter entführen“) */
  S.teleport = function (b) {
    S.base = { x: b.x, y: b.y, th: b.th };
    S.vel = { vx: 0, vy: 0, w: 0 };
    S.updateKinematics();
  };
})();
