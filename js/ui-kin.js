/* MobileFR3DuoSim – Reiter „Kinematik“: DH-Parameter, Transformationskette, Jacobi-Matrix, inverse Kinematik, Arbeitsraum */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const C = FD.config;
  const M4 = FD.M4,
    K = FD.kin;

  const armSel = () =>
    U.seg(
      [
        ['L', 'Links'],
        ['R', 'Rechts'],
      ],
      U.activeArm,
      (v) => U.setActiveArm(v)
    );

  // ------------------------------------------------------------------
  // DH und Vorwärtskinematik
  // ------------------------------------------------------------------
  let fkEls = {};
  U.register('kin-fk', {
    group: 'kin',
    title: 'DH & Vorwärtskinematik',
    build(pane) {
      const seg = armSel();
      FD.on('activeArm', (s) => seg.set(s));
      const rows = C.dh.map((p, i) => [String(i + 1), p.a.toFixed(4), p.d.toFixed(4), (p.alpha * FD.R2D).toFixed(0) + '°', 'q' + (i + 1)]);
      rows.push(['F', '0', C.dFlange.toFixed(3), '0°', '0']);
      const tbl = h('table', { class: 'tbl' }, h('tr', null, ['i', 'a_{i−1} [m]', 'd_i [m]', 'α_{i−1}', 'θ_i'].map((x) => h('th', { class: 'num' }, x))), rows.map((r) => h('tr', null, r.map((v) => h('td', { class: 'num' }, v)))));
      const rpy = C.mount.rpyL;
      fkEls.q = h('div');
      fkEls.T = h('div');
      fkEls.base = h('div');
      fkEls.chain = h('div');
      pane.append(
        U.card(
          'FR3 – modifizierte DH-Parameter (Craig)',
          tbl,
          U.hint('T<sub>i−1,i</sub> = R<sub>x</sub>(α<sub>i−1</sub>) · T<sub>x</sub>(a<sub>i−1</sub>) · R<sub>z</sub>(θ<sub>i</sub>) · T<sub>z</sub>(d<sub>i</sub>). Flansch: d = 107 mm; Greifer Robotiq 2F-85: Drehung −45° um z, TCP 170 mm vor dem Flansch (Annahme).'),
          h('div', { class: 'kv' }, h('b', null, 'Grenzen q_min'), h('span', { class: 'mono' }, C.qMin.map((v) => (v * FD.R2D).toFixed(1)).join(' ') + ' °'), h('b', null, 'Grenzen q_max'), h('span', { class: 'mono' }, C.qMax.map((v) => (v * FD.R2D).toFixed(1)).join(' ') + ' °'), h('b', null, 'dq_max'), h('span', { class: 'mono' }, C.dqMax.map((v) => (v * FD.R2D).toFixed(0)).join(' ') + ' °/s'))
        ),
        U.card(
          'Montage am Spine (FR3 Duo Mounting Kit v0.3)',
          U.hint(`Kette nach franka_description: TMR → Spine (x = 138,3 mm, z = 350 mm) → Schlitten (+266,7 mm, +100 mm + Hub) → Montagekit (mount_link) → Arm-Basis mit xyz = (36,9 | ±50,2 | 50,9) mm und Armadapter links [Roll, Pitch, Yaw] = [${rpy.map((v) => v.toFixed(3)).join(', ')}]°, rechts gespiegelt (fr3_duo_mount/kinematics.yaml, vgl. Handbuch Kap. 9.1). Daraus: Schulter J2 je ±${(C.mount.j2y * 1000).toFixed(1)} mm seitlich und ${(C.mount.j2x * 1000).toFixed(1)} mm vor dem TMR-Ursprung, J2-Höhe = ${(C.spine.j2Min * 1000).toFixed(1)} mm + Hub (Handbuch Abb. 7: ±299 / 525 mm).`),
          fkEls.base
        ),
        U.card('Aktuelle Lage', seg, fkEls.q, fkEls.T, fkEls.chain)
      );
    },
    update() {
      const S = FD.sim;
      const side = U.activeArm;
      const q = S.arm[side].q;
      fkEls.q.innerHTML = '<div class="subhead">Gelenkwinkel [°]</div><div class="mono">' + q.map((v) => (v * FD.R2D).toFixed(2)).join('  ') + '</div>';
      const F = S.frames[side];
      const Tarm = M4.mul(M4.inv(F[0]), F[9]);
      fkEls.T.innerHTML = '';
      fkEls.T.append(h('div', { class: 'subhead' }, '⁰T_TCP (Arm-Basis → TCP)'), U.matrix(M4.rows(Tarm, 3), 4));
      const Tb = K.armBase(side, S.spine.s);
      fkEls.base.innerHTML = '';
      fkEls.base.append(h('div', { class: 'subhead' }, 'ᵀᴹᴿT₀ (TMR → Arm-Basis ' + side + ', Hub ' + (S.spine.s * 1000).toFixed(0) + ' mm)'), U.matrix(M4.rows(Tb, 3), 4));
      fkEls.chain.innerHTML = '';
      fkEls.chain.append(h('div', { class: 'subhead' }, 'ᵂT_TCP = ᵂT_TMR(x, y, θ) · ᵀᴹᴿT₀(Hub) · ⁰T₇(q) · ⁷T_TCP'), U.matrix(M4.rows(F[9], 3), 4));
    },
  });

  // ------------------------------------------------------------------
  // Jacobi und inverse Kinematik
  // ------------------------------------------------------------------
  let ikEls = {};
  const ikCfg = { frame: 'world', mode: 'arm', posOnly: false, speed: 0.4 };
  U.register('kin-ik', {
    group: 'kin',
    title: 'Jacobi & IK',
    build(pane) {
      const seg = armSel();
      FD.on('activeArm', (s) => seg.set(s));
      const inputs = ['x', 'y', 'z', 'Roll', 'Pitch', 'Yaw'].map((n, i) => U.num(0, () => {}, { step: i < 3 ? 0.01 : 1, cls: 'w64' }));
      const fromTcp = () => {
        const S = FD.sim;
        let T = S.frames[U.activeArm][9];
        if (ikCfg.frame === 'base') T = M4.mul(M4.inv(K.baseT(S.base)), T);
        const p = M4.pos(T),
          r = M4.toRPY(T);
        inputs.forEach((el, i) => (el.value = i < 3 ? p[i].toFixed(3) : (r[i - 3] * FD.R2D).toFixed(1)));
      };
      ikEls.res = h('div', { class: 'status' }, 'Ziel eingeben und lösen');
      const solve = (go) => {
        const S = FD.sim;
        const v = inputs.map((el) => +el.value);
        let T = M4.fromPosRPY(v.slice(0, 3), v.slice(3).map((x) => x * FD.D2R));
        if (ikCfg.frame === 'base') T = M4.mul(K.baseT(S.base), T);
        const t0 = performance.now();
        const r = K.ik({ side: U.activeArm, target: T, q: S.arm[U.activeArm].qc, s: S.spine.cmd, base: S.base, mode: ikCfg.mode, posOnly: ikCfg.posOnly, iters: 300, rest: FD.poses.get('home', U.activeArm) });
        const ms = performance.now() - t0;
        const st = Object.assign(S.cmdState(), U.activeArm === 'L' ? { qL: r.q } : { qR: r.q }, { s: r.s, base: r.base });
        const col = S.allCollisions(st);
        ikEls.res.className = 'status ' + (r.ok && !col.length ? 'running' : 'error');
        ikEls.res.innerHTML = `${r.ok ? '✓ gelöst' : '✗ nicht erreicht'} · ${r.iters} Iterationen · ${ms.toFixed(1)} ms · |e_p| = ${(r.ep * 1000).toFixed(2)} mm · |e_o| = ${(r.eo * FD.R2D).toFixed(2)}°${col.length ? '<br>Kollision: ' + col[0].a + ' ↔ ' + col[0].b : ''}<br><span class="mono">q = [${r.q.map((x) => (x * FD.R2D).toFixed(1)).join(', ')}]°</span>${ikCfg.mode !== 'arm' ? `<br>Hub ${(r.s * 1000).toFixed(0)} mm` : ''}${ikCfg.mode === 'whole' ? ` · Basis (${r.base.x.toFixed(2)}, ${r.base.y.toFixed(2)}, ${(r.base.th * FD.R2D).toFixed(1)}°)` : ''}`;
        if (go && r.ok) {
          S.playPTP(U.activeArm, r.q, ikCfg.speed);
          if (ikCfg.mode !== 'arm') S.setSpine(r.s);
          if (ikCfg.mode === 'whole') FD.nav.go({ x: r.base.x, y: r.base.y, th: r.base.th, name: 'IK-Basispose' });
        }
      };
      ikEls.J = h('div');
      ikEls.w = h('div', { class: 'kv' });
      pane.append(
        U.card(
          'Inverse Kinematik (gedämpfte Pseudoinverse)',
          seg,
          h(
            'div',
            { class: 'row' },
            U.seg(
              [
                ['world', 'Welt'],
                ['base', 'TMR-KS'],
              ],
              ikCfg.frame,
              (v) => {
                ikCfg.frame = v;
                fromTcp();
              }
            ),
            U.seg(
              [
                ['arm', 'Arm'],
                ['spine', '+ Spine'],
                ['whole', 'Ganzkörper'],
              ],
              ikCfg.mode,
              (v) => (ikCfg.mode = v)
            )
          ),
          h('div', { class: 'ikgrid' }, ...['x [m]', 'y [m]', 'z [m]', 'Roll [°]', 'Pitch [°]', 'Yaw [°]'].map((l, i) => U.field(l, inputs[i]))),
          h('div', { class: 'row' }, U.btn('Aktuelle TCP-Pose', fromTcp, 'small'), U.chk('nur Position', ikCfg.posOnly, (v) => (ikCfg.posOnly = v)), h('span', { class: 'grow' }), U.btn('Lösen', () => solve(false), 'small'), U.btn('Lösen & anfahren', () => solve(true), 'small primary')),
          ikEls.res,
          U.hint('Δq = W·Jᵀ(J·W·Jᵀ + λ²I)⁻¹·e + (I − J<sup>#</sup>J)·k<sub>N</sub>(q<sub>Ruhe</sub> − q). Gelenke am Anschlag werden aus der Lösung genommen (Active Set). Im Modus „Ganzkörper“ kommen Spine (z) und Basis (x, y, θ) als Spalten hinzu.')
        ),
        U.card('Jacobi-Matrix (Welt, TCP)', ikEls.J, ikEls.w)
      );
      setTimeout(fromTcp, 50);
      FD.on('activeArm', fromTcp);
    },
    update() {
      const S = FD.sim;
      const J = K.jacobian(S.frames[U.activeArm]);
      ikEls.J.innerHTML = '';
      ikEls.J.append(U.matrix(J, 3, ['vx', 'vy', 'vz', 'ωx', 'ωy', 'ωz'], ['q1', 'q2', 'q3', 'q4', 'q5', 'q6', 'q7']));
      const JJ = FD.la.mul(J, FD.la.T(J));
      const ev = FD.la.eigSym(JJ).map((v) => Math.sqrt(Math.max(0, v)));
      const w = K.manipulability(J);
      ikEls.w.innerHTML = `<b>w = √det(JJᵀ)</b><span class="mono">${w.toFixed(5)}</span><b>Singulärwerte σ</b><span class="mono">${ev.map((v) => v.toFixed(3)).join('  ')}</span><b>Kondition σ₁/σ₆</b><span class="mono">${(ev[0] / Math.max(1e-9, ev[5])).toFixed(1)}${ev[5] < 0.02 ? ' <span class="err">nahe Singularität</span>' : ''}</span>`;
    },
  });

  // ------------------------------------------------------------------
  // Arbeitsraum
  // ------------------------------------------------------------------
  let wsPlot, wsData = null;
  U.register('kin-ws', {
    group: 'kin',
    title: 'Arbeitsraum',
    build(pane) {
      const cvSide = h('canvas', { class: 'plot tall' }),
        cvTop = h('canvas', { class: 'plot tall' });
      const status = h('div', { class: 'hint' });
      const draw = () => {
        if (!wsData) return;
        const css = getComputedStyle(document.documentElement);
        for (const [cv, ix, iy, lx, ly] of [
          [cvSide, 0, 2, 'x [m] (vorne)', 'z [m]'],
          [cvTop, 0, 1, 'x [m]', 'y [m]'],
        ]) {
          const ctx = cv.getContext('2d');
          const W = cv.clientWidth,
            H = cv.clientHeight,
            dpr = window.devicePixelRatio || 1;
          cv.width = W * dpr;
          cv.height = H * dpr;
          ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
          ctx.clearRect(0, 0, W, H);
          const xr = [-0.6, 1.6],
            yr = iy === 2 ? [0, 2.4] : [-1.1, 1.1];
          const sc = Math.min((W - 30) / (xr[1] - xr[0]), (H - 24) / (yr[1] - yr[0]));
          const X = (x) => 24 + (x - xr[0]) * sc,
            Y = (y) => H - 18 - (y - yr[0]) * sc;
          ctx.strokeStyle = css.getPropertyValue('--grid');
          ctx.fillStyle = css.getPropertyValue('--muted');
          ctx.font = '10px ui-monospace, monospace';
          for (let x = Math.ceil(xr[0] * 2) / 2; x <= xr[1]; x += 0.5) {
            ctx.beginPath();
            ctx.moveTo(X(x), Y(yr[0]));
            ctx.lineTo(X(x), Y(yr[1]));
            ctx.stroke();
            ctx.fillText(x.toFixed(1), X(x) - 8, H - 4);
          }
          for (let y = Math.ceil(yr[0] * 2) / 2; y <= yr[1]; y += 0.5) {
            ctx.beginPath();
            ctx.moveTo(X(xr[0]), Y(y));
            ctx.lineTo(X(xr[1]), Y(y));
            ctx.stroke();
            ctx.fillText(y.toFixed(1), 2, Y(y) + 3);
          }
          for (const p of wsData.pts) {
            const f = Math.min(1, p.w / (wsData.wMax * 0.8));
            ctx.fillStyle = p.side === 'L' ? `hsla(${210 - 30 * f},80%,${60 - 20 * f}%,0.35)` : `hsla(${25 + 15 * f},90%,${60 - 20 * f}%,0.35)`;
            ctx.fillRect(X(p.p[ix]) - 1, Y(p.p[iy]) - 1, 2, 2);
          }
          // Roboterumriss
          ctx.strokeStyle = css.getPropertyValue('--text');
          ctx.lineWidth = 1.2;
          if (iy === 2) {
            ctx.strokeRect(X(-C.tmr.L / 2), Y(C.tmr.H), C.tmr.L * sc, C.tmr.H * sc);
            ctx.strokeRect(X(C.spine.col.x - C.spine.col.w / 2), Y(C.spine.col.top), C.spine.col.w * sc, (C.spine.col.top - C.tmr.H) * sc);
          } else ctx.strokeRect(X(-C.tmr.L / 2), Y(C.tmr.W / 2), C.tmr.L * sc, C.tmr.W * sc);
          ctx.fillStyle = css.getPropertyValue('--muted');
          ctx.fillText(lx, W - 80, H - 20);
          ctx.fillText(ly, 28, 12);
        }
      };
      const sample = () => {
        const S = FD.sim;
        const n = 6000;
        const b = { x: 0, y: 0, th: 0 };
        const pts = [];
        let wMax = 0;
        for (const side of C.arms)
          for (let k = 0; k < n / 2; k++) {
            const q = C.qMin.map((lo, i) => lo + Math.random() * (C.qMax[i] - lo));
            const F = K.chain(side, q, S.spine.s, b);
            const p = M4.pos(F[9]);
            if (p[2] < 0.02) continue;
            const w = K.manipulability(K.jacobian(F));
            wMax = Math.max(wMax, w);
            pts.push({ p, w, side });
          }
        wsData = { pts, wMax };
        status.textContent = `${pts.length} Stichproben (Monte Carlo im Gelenkraum, Spine-Hub ${(S.spine.s * 1000).toFixed(0)} mm, ohne Kollisionsprüfung). Farbe: Manipulierbarkeit (dunkler = besser).`;
        draw();
      };
      pane.append(
        U.card(
          'Arbeitsraum beider Arme (Stichprobe)',
          h('div', { class: 'row' }, U.btn('Stichprobe berechnen', sample, 'small primary'), U.btn('3D: Kugeln 855/700 mm', () => {
            FD.view.show.workspace = !FD.view.show.workspace;
            FD.view.applyShow();
            U.syncToggles();
          }, 'small')),
          h('div', { class: 'subhead' }, 'Seitenansicht (x–z, TMR-KS)'),
          cvSide,
          h('div', { class: 'subhead' }, 'Draufsicht (x–y)'),
          cvTop,
          status,
          U.hint('Handbuch Kap. 4.2: vereinfachte Kugel mit 855 mm Radius um die Schulter (Reichweite), 700 mm (gute Manipulierbarkeit). Die Schultern liegen weit auseinander, die Basen nah beieinander – großer gemeinsamer Arbeitsraum vor dem Roboter (ISO-Würfel), kleine Grundfläche.')
        )
      );
    },
    enter() {
      if (!wsData) setTimeout(() => FD.ui.tabs.find((t) => t.id === 'kin-ws').pane.querySelector('.btn.primary').click(), 50);
    },
  });
})();
