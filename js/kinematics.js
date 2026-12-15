/* MobileFR3DuoSim – Kinematik: Transformationen, FR3 (modifizierte DH), Ganzkörperkette, Jacobi, inverse Kinematik, Kollision */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;

  // ------------------------------------------------------------------
  // 4×4-Matrizen (zeilenweise, Float64Array(16))
  // ------------------------------------------------------------------
  const M4 = (FD.M4 = {
    I() {
      const m = new Float64Array(16);
      m[0] = m[5] = m[10] = m[15] = 1;
      return m;
    },
    mul(A, B) {
      const m = new Float64Array(16);
      for (let i = 0; i < 4; i++)
        for (let j = 0; j < 4; j++) m[i * 4 + j] = A[i * 4] * B[j] + A[i * 4 + 1] * B[4 + j] + A[i * 4 + 2] * B[8 + j] + A[i * 4 + 3] * B[12 + j];
      return m;
    },
    trans(x, y, z) {
      const m = M4.I();
      m[3] = x;
      m[7] = y;
      m[11] = z;
      return m;
    },
    rotX(a) {
      const m = M4.I(),
        c = Math.cos(a),
        s = Math.sin(a);
      m[5] = c;
      m[6] = -s;
      m[9] = s;
      m[10] = c;
      return m;
    },
    rotY(a) {
      const m = M4.I(),
        c = Math.cos(a),
        s = Math.sin(a);
      m[0] = c;
      m[2] = s;
      m[8] = -s;
      m[10] = c;
      return m;
    },
    rotZ(a) {
      const m = M4.I(),
        c = Math.cos(a),
        s = Math.sin(a);
      m[0] = c;
      m[1] = -s;
      m[4] = s;
      m[5] = c;
      return m;
    },
    /** Roll-Pitch-Yaw (feste Achsen x, y, z): R = Rz(yaw)·Ry(pitch)·Rx(roll) */
    rpy(r, p, y) {
      return M4.mul(M4.rotZ(y), M4.mul(M4.rotY(p), M4.rotX(r)));
    },
    /** Inverse einer homogenen Starrkörper-Transformation */
    inv(A) {
      const m = M4.I();
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) m[i * 4 + j] = A[j * 4 + i];
      for (let i = 0; i < 3; i++) m[i * 4 + 3] = -(m[i * 4] * A[3] + m[i * 4 + 1] * A[7] + m[i * 4 + 2] * A[11]);
      return m;
    },
    pos: (A) => [A[3], A[7], A[11]],
    col: (A, j) => [A[j], A[4 + j], A[8 + j]],
    apply: (A, p) => [A[0] * p[0] + A[1] * p[1] + A[2] * p[2] + A[3], A[4] * p[0] + A[5] * p[1] + A[6] * p[2] + A[7], A[8] * p[0] + A[9] * p[1] + A[10] * p[2] + A[11]],
    rotVec: (A, v) => [A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[4] * v[0] + A[5] * v[1] + A[6] * v[2], A[8] * v[0] + A[9] * v[1] + A[10] * v[2]],
    /** Euler-Winkel Z-Y-X (Yaw, Pitch, Roll) aus der Rotationsmatrix */
    toRPY(A) {
      const pitch = Math.atan2(-A[8], Math.hypot(A[0], A[4]));
      return [Math.atan2(A[9], A[10]), pitch, Math.atan2(A[4], A[0])];
    },
    fromPosRPY(p, rpy) {
      const m = M4.rpy(rpy[0], rpy[1], rpy[2]);
      m[3] = p[0];
      m[7] = p[1];
      m[11] = p[2];
      return m;
    },
    rows(A, n) {
      const out = [];
      for (let i = 0; i < (n || 4); i++) out.push([A[i * 4], A[i * 4 + 1], A[i * 4 + 2], A[i * 4 + 3]]);
      return out;
    },
  });
  const V = (FD.V3 = {
    sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
    add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
    scale: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
    dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
    cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
    norm: (a) => Math.hypot(a[0], a[1], a[2]),
    dist: (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]),
  });

  const K = (FD.kin = {});

  /** Modifizierte DH-Transformation (Craig): Rx(α)·Tx(a)·Rz(θ)·Tz(d) */
  K.mdh = function (a, alpha, d, theta) {
    const ca = Math.cos(alpha),
      sa = Math.sin(alpha),
      ct = Math.cos(theta),
      st = Math.sin(theta);
    const m = new Float64Array(16);
    m[0] = ct;
    m[1] = -st;
    m[2] = 0;
    m[3] = a;
    m[4] = st * ca;
    m[5] = ct * ca;
    m[6] = -sa;
    m[7] = -sa * d;
    m[8] = st * sa;
    m[9] = ct * sa;
    m[10] = ca;
    m[11] = ca * d;
    m[15] = 1;
    return m;
  };

  /** Flansch → TCP (Greifer gedreht um z, TCP in Greifmitte) */
  K.T_F_TCP = () => M4.mul(M4.rotZ(C.gripper.rotZ), M4.trans(0, 0, C.gripper.tcp));

  /** Vorwärtskinematik eines Arms im Arm-Basis-KS: Frames 1…7, Flansch, TCP */
  K.armFK = function (q) {
    const F = [];
    let T = M4.I();
    for (let i = 0; i < 7; i++) {
      const p = C.dh[i];
      T = M4.mul(T, K.mdh(p.a, p.alpha, p.d, q[i]));
      F.push(T);
    }
    const Tf = M4.mul(T, M4.trans(0, 0, C.dFlange));
    F.push(Tf);
    F.push(M4.mul(Tf, K.T_F_TCP()));
    return F;
  };

  /** Lage des Montagekits (mount_link) im TMR-KS; s = Spine-Hub [m] – Kette base_link → franka_spine → Schlitten → mount_link */
  K.mountT = (s) => M4.trans(C.spine.x0 + C.spine.slideX, 0, C.spine.z0 + C.spine.slideZ + s);
  /** Lage der Arm-Basis (KS0 des FR3, link0) im TMR-KS; s = Spine-Hub [m] (fr3_duo_mount/kinematics.yaml, rechts gespiegelt) */
  K.armBase = function (side, s) {
    const m = C.mount,
      sg = side === 'L' ? 1 : -1;
    return M4.mul(K.mountT(s), M4.fromPosRPY([m.xyz[0], sg * m.xyz[1], m.xyz[2]], [sg * m.rpy[0], m.rpy[1], sg * m.rpy[2]]));
  };
  // abgeleitete Größen: Schulter J2 (Hub 0) – für Anzeigen, Basisplatzierung und Spine-Vorgaben
  {
    const T = K.armBase('L', 0);
    const j2 = M4.apply(T, [0, 0, C.dh[0].d]);
    C.mount.j2x = j2[0];
    C.mount.j2y = j2[1];
    C.spine.j2Min = j2[2];
  }
  /** TMR-Pose (x, y, θ) → Welt */
  K.baseT = (b) => M4.mul(M4.trans(b.x, b.y, 0), M4.rotZ(b.th));

  /** Alle Frames eines Arms in Weltkoordinaten */
  K.chain = function (side, q, s, base) {
    const T0 = M4.mul(K.baseT(base), K.armBase(side, s));
    const F = K.armFK(q).map((T) => M4.mul(T0, T));
    F.unshift(T0);
    return F; // [Basis, F1…F7, Flansch, TCP]
  };

  /** Geometrische Jacobi-Matrix 6×7 (Welt) zum TCP; Zeilen vx, vy, vz, ωx, ωy, ωz */
  K.jacobian = function (F) {
    const pe = M4.pos(F[9]);
    const J = [[], [], [], [], [], []];
    for (let i = 0; i < 7; i++) {
      const Ti = F[i + 1];
      const z = M4.col(Ti, 2),
        p = M4.pos(Ti);
      const v = V.cross(z, V.sub(pe, p));
      J[0][i] = v[0];
      J[1][i] = v[1];
      J[2][i] = v[2];
      J[3][i] = z[0];
      J[4][i] = z[1];
      J[5][i] = z[2];
    }
    return J;
  };
  /** Manipulierbarkeit nach Yoshikawa: w = sqrt(det(J·Jᵀ)) */
  K.manipulability = function (J, posOnly) {
    const Jr = posOnly ? J.slice(0, 3) : J;
    const JJ = FD.la.mul(Jr, FD.la.T(Jr));
    return Math.sqrt(Math.max(0, FD.la.det(JJ)));
  };

  /** Orientierungsfehler als Drehvektor (Rd·Rᵀ → Achse·Winkel) */
  K.rotErr = function (T, Td) {
    // R_err = Rd · Rᵀ
    const R = [];
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++) R[i * 3 + j] = Td[i * 4] * T[j * 4] + Td[i * 4 + 1] * T[j * 4 + 1] + Td[i * 4 + 2] * T[j * 4 + 2];
    const tr = R[0] + R[4] + R[8];
    const c = FD.clamp((tr - 1) / 2, -1, 1);
    const ang = Math.acos(c);
    const v = [R[7] - R[5], R[2] - R[6], R[3] - R[1]];
    if (ang < 1e-6) return [v[0] / 2, v[1] / 2, v[2] / 2];
    const s = Math.sin(ang);
    if (s < 1e-4) {
      // nahe 180°: Achse aus der Diagonale
      const ax = [Math.sqrt(Math.max(0, (R[0] + 1) / 2)), Math.sqrt(Math.max(0, (R[4] + 1) / 2)), Math.sqrt(Math.max(0, (R[8] + 1) / 2))];
      if (R[1] < 0) ax[1] = -ax[1];
      if (R[2] < 0) ax[2] = -ax[2];
      return V.scale(ax, ang);
    }
    return V.scale(v, ang / (2 * s));
  };

  K.qMid = C.qMin.map((v, i) => (v + C.qMax[i]) / 2);
  K.clampQ = (q) => q.map((v, i) => FD.clamp(v, C.qMin[i], C.qMax[i]));

  /**
   * Inverse Kinematik (gedämpfte Pseudoinverse mit Nullraum-Bewegung)
   * o = { side, target (4×4 Welt), q, s, base, mode: 'arm' | 'spine' | 'whole', posOnly, iters, rest, w }
   * Ergebnis: { q, s, base, ok, ep, eo, iters }
   */
  K.ik = function (o) {
    const side = o.side;
    let q = o.q.slice();
    let s = o.s;
    let b = { x: o.base.x, y: o.base.y, th: o.base.th };
    const mode = o.mode || 'arm';
    const nx = mode === 'whole' ? 11 : mode === 'spine' ? 8 : 7;
    const rest = o.rest || C.qHome;
    // Gewichte: große Werte = Variable bewegt sich bevorzugt
    const W = new Array(nx).fill(1);
    if (nx >= 8) W[7] = (o.w && o.w.spine) || 1.0;
    if (nx === 11) W[8] = W[9] = (o.w && o.w.base) || 1.0;
    if (nx === 11) W[10] = (o.w && o.w.rot) || 0.2;
    const iters = o.iters || 80;
    const rows = o.posOnly ? 3 : 6;
    let ep = Infinity,
      eo = Infinity,
      it;
    let lambda = 0.02;
    const lo = C.qMin.concat([0, -Infinity, -Infinity, -Infinity]),
      hi = C.qMax.concat([C.spine.stroke, Infinity, Infinity, Infinity]);
    const blocked = new Array(nx).fill(false); // Variablen am Anschlag, die weiter hinaus wollen
    for (it = 0; it < iters; it++) {
      const F = K.chain(side, q, s, b);
      const T = F[9];
      const pe = M4.pos(T);
      const e = V.sub(M4.pos(o.target), pe);
      const er = o.posOnly ? [0, 0, 0] : K.rotErr(T, o.target);
      ep = V.norm(e);
      eo = V.norm(er);
      if (ep < (o.tolP || 1e-4) && (o.posOnly || eo < (o.tolO || 1e-3))) break;
      const J6 = K.jacobian(F);
      const J = J6.slice(0, rows).map((r) => r.slice());
      if (nx >= 8) {
        const sp = [0, 0, 1, 0, 0, 0];
        for (let r = 0; r < rows; r++) J[r].push(sp[r]);
      }
      if (nx === 11) {
        const d = [pe[0] - b.x, pe[1] - b.y];
        const cols = [
          [1, 0, 0, 0, 0, 0],
          [0, 1, 0, 0, 0, 0],
          [-d[1], d[0], 0, 0, 0, 1],
        ];
        for (let r = 0; r < rows; r++) for (const c of cols) J[r].push(c[r]);
      }
      // Schrittweite begrenzen
      const err = e.concat(er).slice(0, rows);
      const sc = Math.min(1, 0.25 / Math.max(1e-9, ep)) * 1;
      for (let r = 0; r < rows; r++) err[r] *= r < 3 ? sc : Math.min(1, 0.6 / Math.max(1e-9, eo));
      // J# = W Jᵀ (J W Jᵀ + λ² I)⁻¹
      const JW = J.map((r) => r.map((v, k) => v * (blocked[k] ? 1e-4 : W[k])));
      const A = FD.la.mul(JW, FD.la.T(J));
      for (let r = 0; r < rows; r++) A[r][r] += lambda * lambda;
      const y = FD.la.solve(A, err);
      if (!y) break;
      const dx = new Array(nx).fill(0);
      for (let k = 0; k < nx; k++) for (let r = 0; r < rows; r++) dx[k] += JW[r][k] * y[r];
      // Nullraum: Arm zur Ruhelage ziehen (I − J#J)·dq0
      if (o.nullGain !== 0) {
        const kN = o.nullGain || 0.02;
        const dq0 = new Array(nx).fill(0);
        for (let k = 0; k < 7; k++) dq0[k] = kN * (rest[k] - q[k]);
        const Jdq0 = J.map((r) => r.reduce((acc, v, k) => acc + v * dq0[k], 0));
        const z = FD.la.solve(A, Jdq0);
        if (z) for (let k = 0; k < nx; k++) {
          let corr = 0;
          for (let r = 0; r < rows; r++) corr += JW[r][k] * z[r];
          dx[k] += dq0[k] - corr;
        }
      }
      const cur = q.concat([s, b.x, b.y, b.th]);
      for (let k = 0; k < nx; k++) blocked[k] = (cur[k] <= lo[k] + 1e-6 && dx[k] < 0) || (cur[k] >= hi[k] - 1e-6 && dx[k] > 0);
      for (let k = 0; k < 7; k++) q[k] = FD.clamp(q[k] + dx[k], C.qMin[k], C.qMax[k]);
      if (nx >= 8) s = FD.clamp(s + dx[7], 0, C.spine.stroke);
      if (nx === 11) {
        b.x += dx[8];
        b.y += dx[9];
        b.th = FD.wrapPi(b.th + dx[10]);
      }
    }
    const ok = ep < (o.okP || 2e-3) && (o.posOnly || eo < (o.okO || 2e-2));
    return { q, s, base: b, ok, ep, eo, iters: it };
  };

  // ------------------------------------------------------------------
  // Kollision (vereinfachte Hüllkörper): Kapseln je Armsegment, Quader für TMR, Spine und Montagekit
  // ------------------------------------------------------------------
  /** Kürzester Abstand zweier Strecken p1-q1 und p2-q2 */
  K.segDist = function (p1, q1, p2, q2) {
    const d1 = V.sub(q1, p1),
      d2 = V.sub(q2, p2),
      r = V.sub(p1, p2);
    const a = V.dot(d1, d1),
      e = V.dot(d2, d2),
      f = V.dot(d2, r);
    let s, t;
    if (a < 1e-12 && e < 1e-12) return V.norm(r);
    if (a < 1e-12) {
      s = 0;
      t = FD.clamp(f / e, 0, 1);
    } else {
      const c = V.dot(d1, r);
      if (e < 1e-12) {
        t = 0;
        s = FD.clamp(-c / a, 0, 1);
      } else {
        const b = V.dot(d1, d2),
          den = a * e - b * b;
        s = den > 1e-12 ? FD.clamp((b * f - c * e) / den, 0, 1) : 0;
        t = (b * s + f) / e;
        if (t < 0) {
          t = 0;
          s = FD.clamp(-c / a, 0, 1);
        } else if (t > 1) {
          t = 1;
          s = FD.clamp((b - c) / a, 0, 1);
        }
      }
    }
    return V.dist(V.add(p1, V.scale(d1, s)), V.add(p2, V.scale(d2, t)));
  };
  /** Kapseln eines Arms (Welt): [p, q, Radius, Name] */
  K.capsules = function (F) {
    const P = (i) => M4.pos(F[i]);
    const off = (i, z) => M4.apply(F[i], [0, 0, z]);
    return [
      [off(1, -0.15), P(2), 0.075, 'Glied 1'],
      [P(2), P(4), 0.07, 'Oberarm'],
      [P(4), P(5), 0.065, 'Unterarm'],
      [off(5, -0.18), P(7), 0.06, 'Handgelenk'],
      [P(7), P(8), 0.055, 'Flansch'],
      [P(8), M4.apply(F[8], [0, 0, C.gripper.tcp - 0.075]), 0.045, 'Greifer'],
    ];
  };
  /** Abstand Punkt – achsparalleler Quader (im TMR-KS) */
  function boxDist(p, b) {
    const dx = Math.max(b[0] - p[0], 0, p[0] - b[3]);
    const dy = Math.max(b[1] - p[1], 0, p[1] - b[4]);
    const dz = Math.max(b[2] - p[2], 0, p[2] - b[5]);
    return Math.hypot(dx, dy, dz);
  }
  /** Hüllquader des Roboters im TMR-KS [xmin, ymin, zmin, xmax, ymax, zmax] */
  K.bodyBoxes = function (s) {
    const t = C.tmr,
      c = C.spine.col;
    const mx = C.spine.x0 + C.spine.slideX,
      mz = C.spine.z0 + C.spine.slideZ + s; // mount_link
    return [
      [-t.L / 2, -t.W / 2, 0, t.L / 2, t.W / 2, t.H, 'TMR'],
      [c.x - c.w / 2, -c.d / 2, t.H, c.x + c.w / 2, c.d / 2, c.top, 'Spine'],
      [mx - 0.115, -0.11, mz - 0.04, mx + 0.095, 0.11, mz + 0.12, 'Montagekit'],
      [mx - 0.025, -0.063, mz + 0.167, mx + 0.052, 0.032, mz + 0.415, 'Kopf'],
    ];
  };

  /**
   * Kollisionsprüfung für beide Arme
   * st = { qL, qR, s, base }; Ergebnis: Liste { a, b, d } mit Abstand < 0 (Kollision) bzw. < margin (Warnung)
   */
  K.checkCollisions = function (st, margin) {
    margin = margin || 0;
    const out = [];
    const Tb = K.baseT(st.base),
      Tbi = M4.inv(Tb);
    const caps = {};
    for (const side of C.arms) caps[side] = K.capsules(K.chain(side, side === 'L' ? st.qL : st.qR, st.s, st.base));
    // Arm – Arm
    for (const a of caps.L)
      for (const b of caps.R) {
        const d = K.segDist(a[0], a[1], b[0], b[1]) - a[2] - b[2];
        if (d < margin) out.push({ a: 'L ' + a[3], b: 'R ' + b[3], d });
      }
    // Arm – Boden / Körper (ab Oberarm; Glied 1 sitzt auf dem Montagekit)
    const boxes = K.bodyBoxes(st.s);
    for (const side of C.arms)
      caps[side].forEach((c, ci) => {
        if (ci < 1) return;
        for (let k = 0; k <= 4; k++) {
          const p = V.add(c[0], V.scale(V.sub(c[1], c[0]), k / 4));
          if (p[2] - c[2] < margin) out.push({ a: side + ' ' + c[3], b: 'Boden', d: p[2] - c[2] });
          const pl = M4.apply(Tbi, p);
          for (const bx of boxes) {
            if (ci < 2 && (bx[6] === 'Montagekit' || bx[6] === 'Kopf')) continue;
            const d = boxDist(pl, bx) - c[2];
            if (d < margin) out.push({ a: side + ' ' + c[3], b: bx[6], d });
          }
        }
      });
    // je Paar nur den kleinsten Abstand
    const best = {};
    for (const c of out) {
      const k = c.a + '|' + c.b;
      if (!best[k] || c.d < best[k].d) best[k] = c;
    }
    return Object.values(best).sort((x, y) => x.d - y.d);
  };

  // ------------------------------------------------------------------
  // Holonome Basis – zwei lenkbare Antriebe (ARGO Drive) nach tmrv0_2.xacro: (vx, vy, ω) → Lenkwinkel und Raddrehzahl je Antrieb
  // Geschwindigkeit am Antriebspunkt r_i: v_i = v + ω × r_i;  δ_i = atan2(v_iy, v_ix),  ω_Rad,i = |v_i| / r
  // ------------------------------------------------------------------
  K.driveInv = function (vx, vy, w, prev) {
    const t = C.tmr;
    return t.drives.map((d, i) => {
      const ux = vx - w * d.y,
        uy = vy + w * d.x;
      const v = Math.hypot(ux, uy);
      let delta = v > 1e-6 ? Math.atan2(uy, ux) : prev ? prev[i].delta : 0;
      let sgn = 1;
      // Lenkwinkel auf ±90° begrenzen, Raddrehrichtung umkehren (kürzester Lenkweg)
      if (delta > Math.PI / 2) (delta -= Math.PI), (sgn = -1);
      else if (delta < -Math.PI / 2) (delta += Math.PI), (sgn = -1);
      return { delta, omega: (sgn * v) / t.driveR, v };
    });
  };
  /** Vorwärtsrechnung aus zwei Antriebsvektoren (Lenkwinkel δ, Radgeschwindigkeit ω·r) → (vx, vy, ω) */
  K.driveFwd = function (u) {
    const t = C.tmr,
      [a, b] = t.drives;
    const v = u.map((x) => [Math.cos(x.delta) * x.omega * t.driveR, Math.sin(x.delta) * x.omega * t.driveR]);
    const dx = b.x - a.x,
      dy = b.y - a.y,
      l2 = dx * dx + dy * dy;
    const w = ((v[1][1] - v[0][1]) * dx - (v[1][0] - v[0][0]) * dy) / l2;
    return { vx: v[0][0] + w * a.y, vy: v[0][1] - w * a.x, w };
  };
})();
