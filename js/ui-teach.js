/* MobileFR3DuoSim – Reiter „Teach-In & MATLAB“: Posen speichern, Replay (MotionGenerator), Export (MATLAB/CSV), Teleoperation nach dem GELLO-Prinzip */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const C = FD.config;

  // ------------------------------------------------------------------
  // Teach-In-Punkte
  // ------------------------------------------------------------------
  const T = (FD.teach = { pts: FD.store.get('teach', []), running: false, status: '', tick() {} });
  const save = () => FD.store.set('teach', T.pts);
  const snap = (name) => {
    const S = FD.sim;
    return { name, base: Object.assign({}, S.base), s: S.spine.cmd, qL: S.arm.L.qc.slice(), qR: S.arm.R.qc.slice(), gL: S.arm.L.gripCmd, gR: S.arm.R.gripCmd };
  };
  /** Schritte zum Anfahren eines Punktes (Ablaufsteuerung) */
  function stepsFor(p, speed, withBase) {
    const S = FD.sim;
    const st = [];
    if (withBase)
      st.push({
        t: 'nav',
        label: p.name + ': Basis',
        make: () => (Math.hypot(S.base.x - p.base.x, S.base.y - p.base.y) < 0.03 && Math.abs(FD.wrapPi(S.base.th - p.base.th)) < 0.03 ? { t: 'wait', dur: 0 } : { goal: Object.assign({ name: p.name }, p.base) }),
      });
    st.push({ t: 'spine', s: p.s, label: p.name + ': Spine ' + (p.s * 1000).toFixed(0) + ' mm' });
    st.push({ t: 'ptp', side: 'LR', q: { L: p.qL, R: p.qR }, speed, label: p.name + ': PTP beide Arme (MotionGenerator)' });
    st.push({ t: 'grip', side: 'L', w: p.gL, label: p.name + ': Greifer L ' + (p.gL * 1000).toFixed(0) + ' mm' });
    st.push({ t: 'grip', side: 'R', w: p.gR, label: p.name + ': Greifer R ' + (p.gR * 1000).toFixed(0) + ' mm' });
    return st;
  }

  function matlabScript(speed) {
    const f = (q) => '[' + q.map((v) => v.toFixed(4)).join(', ') + ']';
    let m = `%% Mobile FR3 Duo – Teach-In aus MobileFR3DuoSim (${new Date().toLocaleString('de-DE')})
% Franka Toolbox for MATLAB: FrankaRobot / joint_point_to_point_motion
% Hinweise:
%  - FCI über WLAN wird nicht unterstützt: Rechner per Kabel mit dem TMR-Switch verbinden
%    (oder Server auf dem Companion-PC 192.0.2.50 starten, siehe unten).
%  - Basis (TMR) und Spine werden nicht über die Toolbox gesteuert, sondern über ROS 2
%    (franka_ros2, z. B. mobile_cartesian_velocity_example_controller) bzw. die Desk-/Drive-/Spine-API.
%  - Vor dem Ausführen prüfen, dass die Startpose kollisionsfrei erreichbar ist (Simulation!).

left  = FrankaRobot('RobotIP', '${C.ip.L}', 'ServerPort', '5001');
right = FrankaRobot('RobotIP', '${C.ip.R}', 'ServerPort', '5002');
% Alternativ über den Companion-PC (Jetson):
% left  = FrankaRobot('RobotIP', '${C.ip.L}', 'ServerIP', '${C.ip.companion}', 'Username', 'user', 'ServerPort', '5001');
% right = FrankaRobot('RobotIP', '${C.ip.R}', 'ServerIP', '${C.ip.companion}', 'Username', 'user', 'ServerPort', '5002');

speed = ${speed.toFixed(2)};   % speed_factor 0…1 (MotionGenerator)

P = struct('name', {}, 'qL', {}, 'qR', {}, 'gripL_m', {}, 'gripR_m', {}, 'spine_mm', {}, 'base', {});
`;
    T.pts.forEach((p, i) => {
      m += `P(${i + 1}) = struct('name', '${p.name.replace(/'/g, '')}', 'qL', ${f(p.qL)}, 'qR', ${f(p.qR)}, 'gripL_m', ${p.gL.toFixed(4)}, 'gripR_m', ${p.gR.toFixed(4)}, 'spine_mm', ${(p.s * 1000).toFixed(0)}, 'base', [${p.base.x.toFixed(3)}, ${p.base.y.toFixed(3)}, ${p.base.th.toFixed(4)}]);\n`;
    });
    m += `
for k = 1:numel(P)
    fprintf('Punkt %d: %s  (Spine %d mm, Basis x=%.2f y=%.2f th=%.1f°)\\n', k, P(k).name, P(k).spine_mm, P(k).base(1), P(k).base(2), rad2deg(P(k).base(3)));
    % Arme nacheinander (die Aufrufe blockieren bis zum Ende der Bewegung)
    left.joint_point_to_point_motion(P(k).qL, speed);
    right.joint_point_to_point_motion(P(k).qR, speed);
    % Greifer (Robotiq 2F-85) wird nicht über FrankaGripper gesteuert – eigene Schnittstelle verwenden
end
`;
    return m;
  }
  function csv() {
    const head = ['name', 'x', 'y', 'th', 'spine_m', ...[1, 2, 3, 4, 5, 6, 7].map((i) => 'qL' + i), ...[1, 2, 3, 4, 5, 6, 7].map((i) => 'qR' + i), 'gripL_m', 'gripR_m'];
    const n = (v) => v.toFixed(5).replace('.', ',');
    return head.join(';') + '\n' + T.pts.map((p) => [p.name, n(p.base.x), n(p.base.y), n(p.base.th), n(p.s), ...p.qL.map(n), ...p.qR.map(n), n(p.gL), n(p.gR)].join(';')).join('\n');
  }

  let listEl;
  const cfg = { speed: 0.3, base: true };
  // für den Reiter „FR3 Control“
  T.snap = snap;
  T.stepsFor = stepsFor;
  T.cfg = cfg;
  T.changed = () => {
    save();
    if (listEl) renderList();
    FD.emit('teach');
  };
  function renderList() {
    listEl.innerHTML = '';
    if (!T.pts.length) {
      listEl.appendChild(h('p', { class: 'hint' }, 'Noch keine Punkte. Roboter manuell positionieren (Reiter Manuelle Steuerung) und „+ Punkt“ klicken.'));
      return;
    }
    const tbl = h('table', { class: 'tbl compact' }, h('tr', null, h('th', null, '#'), h('th', null, 'Name'), h('th', { class: 'num' }, 'Basis'), h('th', { class: 'num' }, 'Hub'), h('th')));
    T.pts.forEach((p, i) => {
      const name = h('input', { type: 'text', value: p.name, class: 'w84' });
      name.addEventListener('change', () => {
        p.name = name.value || p.name;
        save();
      });
      tbl.appendChild(
        h(
          'tr',
          null,
          h('td', null, String(i + 1)),
          h('td', null, name),
          h('td', { class: 'num' }, `${p.base.x.toFixed(2)} ${p.base.y.toFixed(2)} ${(p.base.th * FD.R2D).toFixed(0)}°`),
          h('td', { class: 'num' }, (p.s * 1000).toFixed(0)),
          h(
            'td',
            { style: { whiteSpace: 'nowrap' } },
            U.btn('▶', () => FD.task.run('Punkt ' + p.name, stepsFor(p, cfg.speed, cfg.base)), 'small icon', 'Punkt anfahren'),
            U.btn('⟳', () => {
              Object.assign(p, snap(p.name));
              save();
              renderList();
            }, 'small icon', 'Mit aktueller Pose überschreiben'),
            U.btn('↑', () => {
              if (i > 0) [T.pts[i - 1], T.pts[i]] = [T.pts[i], T.pts[i - 1]];
              save();
              renderList();
            }, 'small icon', 'nach oben'),
            U.btn('✕', () => {
              T.pts.splice(i, 1);
              save();
              renderList();
            }, 'small icon', 'löschen')
          )
        )
      );
    });
    listEl.appendChild(tbl);
  }

  U.register('teach-pts', {
    group: 'teach',
    title: 'Teach-In',
    build(pane) {
      listEl = h('div', { class: 'tblwrap' });
      const code = h('pre', { class: 'code', style: { maxHeight: '260px', overflow: 'auto' } });
      const showCode = () => (code.textContent = matlabScript(cfg.speed));
      pane.append(
        U.card(
          'Punkte (Basis, Spine, beide Arme, Greifer)',
          h(
            'div',
            { class: 'row' },
            U.btn('+ Punkt', () => {
              T.pts.push(snap('P' + (T.pts.length + 1)));
              save();
              renderList();
              showCode();
            }, 'small primary'),
            U.btn('▶ Alle abfahren', () => {
              if (!T.pts.length) return;
              FD.task.run('Replay ' + T.pts.length + ' Punkte', T.pts.flatMap((p) => stepsFor(p, cfg.speed, cfg.base)));
            }, 'small'),
            U.btn('■ Stopp', () => FD.task.stop(), 'small'),
            U.btn('Alle löschen', () => {
              if (T.pts.length && confirm('Alle Teach-In-Punkte löschen?')) {
                T.pts = [];
                save();
                renderList();
              }
            }, 'small')
          ),
          listEl,
          U.slider('speed_factor', cfg.speed, 0.05, 1, 0.05, (v) => {
            cfg.speed = v;
            showCode();
          }, { digits: 2, title: 'wie joint_point_to_point_motion(q, speed_factor)' }),
          U.chk('Basis mitfahren (Navigation)', cfg.base, (v) => (cfg.base = v)),
          U.hint('Die Arme fahren mit dem <b>MotionGenerator der Franka Toolbox</b> (Port von franka_matlab_robot_utils.cpp): synchronisiertes Profil, dq<sub>max</sub> = 2,0/2,5 rad/s und ddq<sub>max</sub> = 5 rad/s², beide skaliert mit speed_factor; alle Gelenke erreichen das Ziel gleichzeitig.')
        ),
        U.card(
          'Export',
          h(
            'div',
            { class: 'row' },
            U.btn('⬇ MATLAB-Skript', () => FD.download('fr3duo_teachin.m', matlabScript(cfg.speed), 'text/plain;charset=utf-8'), 'small'),
            U.btn('Kopieren', () => U.copy(matlabScript(cfg.speed)), 'small'),
            U.btn('⬇ CSV', () => FD.download('fr3duo_teachin.csv', csv(), 'text/csv;charset=utf-8'), 'small'),
            U.btn('⬇ JSON', () => FD.download('fr3duo_teachin.json', JSON.stringify(T.pts, null, 1), 'application/json'), 'small'),
            U.btn('⬆ JSON', () => {
              const inp = h('input', { type: 'file', accept: '.json' });
              inp.addEventListener('change', () =>
                inp.files[0] &&
                inp.files[0].text().then((t) => {
                  try {
                    const d = JSON.parse(t);
                    if (Array.isArray(d)) {
                      T.pts = d;
                      save();
                      renderList();
                      showCode();
                    }
                  } catch (e) {
                    FD.toast('Datei nicht lesbar', 'err');
                  }
                })
              );
              inp.click();
            }, 'small')
          ),
          code
        )
      );
      renderList();
      showCode();
    },
  });

  // ------------------------------------------------------------------
  // Teleoperation nach dem GELLO-Prinzip (Führungsarm auf Gelenkebene)
  // ------------------------------------------------------------------
  const tele = { on: false, side: 'L', latency: 0.05, fc: 4, leader: null, buf: [], f: null, rec: null, episodes: 0 };
  let teleEls = {};
  U.register('teach-tele', {
    group: 'teach',
    title: 'Teleoperation',
    build(pane) {
      const sl = [];
      const wrap = h('div');
      const buildSliders = () => {
        wrap.innerHTML = '';
        sl.length = 0;
        for (let i = 0; i < 7; i++) {
          const s = U.slider('q' + (i + 1), 0, C.qMin[i], C.qMax[i], 0.005, (v) => tele.leader && (tele.leader[i] = v), { factor: FD.R2D, unit: '°', digits: 1 });
          sl.push(s);
          wrap.appendChild(s);
        }
      };
      buildSliders();
      const sync = () => tele.leader && sl.forEach((s, i) => s.set(tele.leader[i]));
      const startBtn = U.btn('Teleoperation starten', () => {
        tele.on = !tele.on;
        startBtn.classList.toggle('on', tele.on);
        startBtn.textContent = tele.on ? 'Teleoperation beenden' : 'Teleoperation starten';
        if (tele.on) {
          tele.leader = FD.sim.arm[tele.side].qc.slice();
          tele.f = tele.leader.slice();
          tele.buf = [];
          sync();
        } else {
          FD.view.setGhost('L', null);
          FD.view.setGhost('R', null);
          if (tele.rec) stopRec();
        }
      }, 'small primary');
      const recBtn = U.btn('⏺ Demonstration', () => (tele.rec ? stopRec() : startRec()), 'small rec', 'Episode aufzeichnen (Führungs- und Folgearm, TCP, Basis) – erneut klicken speichert CSV');
      function startRec() {
        if (!tele.on) return FD.toast('Erst Teleoperation starten', 'warn');
        tele.rec = { t0: FD.sim.t, rows: [] };
        recBtn.classList.add('on');
      }
      function stopRec() {
        const r = tele.rec;
        tele.rec = null;
        recBtn.classList.remove('on');
        if (!r || !r.rows.length) return;
        tele.episodes++;
        const head = ['t', ...[1, 2, 3, 4, 5, 6, 7].map((i) => 'leader_q' + i), ...[1, 2, 3, 4, 5, 6, 7].map((i) => 'follower_q' + i), 'tcp_x', 'tcp_y', 'tcp_z', 'grip_m', 'base_x', 'base_y', 'base_th'];
        FD.download(`gello_episode_${String(tele.episodes).padStart(3, '0')}.csv`, head.join(';') + '\n' + r.rows.map((x) => x.map((v) => v.toFixed(5).replace('.', ',')).join(';')).join('\n'), 'text/csv;charset=utf-8');
        FD.toast(`Episode ${tele.episodes} gespeichert (${r.rows.length} Zeilen)`, 'ok');
      }
      tele.recSample = () => {
        if (!tele.rec) return;
        const S = FD.sim;
        const p = FD.M4.pos(S.frames[tele.side][9]);
        tele.rec.rows.push([S.t - tele.rec.t0, ...tele.leader, ...S.arm[tele.side].q, ...p, S.arm[tele.side].grip, S.base.x, S.base.y, S.base.th]);
      };
      teleEls.info = h('div', { class: 'kv' });
      pane.append(
        U.card(
          'Führungsarm (Leader) → Folgearm (Follower)',
          U.seg(
            [
              ['L', 'linker Arm'],
              ['R', 'rechter Arm'],
            ],
            tele.side,
            (v) => {
              FD.view.setGhost(tele.side, null);
              tele.side = v;
              if (tele.on) {
                tele.leader = FD.sim.arm[v].qc.slice();
                tele.f = tele.leader.slice();
                tele.buf = [];
                sync();
              }
            }
          ),
          h('div', { class: 'row' }, startBtn, recBtn, U.btn('Leader = Follower', () => {
            tele.leader = FD.sim.arm[tele.side].q.slice();
            sync();
          }, 'small')),
          wrap,
          U.slider('Totzeit', tele.latency, 0, 0.5, 0.01, (v) => (tele.latency = v), { factor: 1000, unit: 'ms', digits: 0 }),
          U.slider('Grenzfrequenz', tele.fc, 0.5, 20, 0.5, (v) => (tele.fc = v), { unit: 'Hz', digits: 1, title: 'Tiefpass 1. Ordnung im Folgearm' }),
          teleEls.info,
          U.hint('Franka GELLO Duo ist kinematisch gleich aufgebaut wie der FR3, nur verkleinert: Die Gelenkwinkel des Führungsarms werden direkt als Sollwerte gesendet (Teleoperation auf Gelenkebene). Hier stellen die Schieberegler den Führungsarm dar (türkiser Geister-Arm); der Folgearm folgt mit Totzeit und Tiefpass. Aufgezeichnete Episoden eignen sich als Datensatz für Imitation Learning.')
        )
      );
    },
    leave() {},
    update() {
      if (!tele.on) return;
      const S = FD.sim;
      const e = tele.leader.reduce((s, v, i) => Math.max(s, Math.abs(v - S.arm[tele.side].q[i])), 0);
      teleEls.info.innerHTML = `<b>max. Folgefehler</b><span class="mono">${(e * FD.R2D).toFixed(2)}°</span><b>Episoden</b><span class="mono">${tele.episodes}${tele.rec ? ' · Aufnahme ' + (S.t - tele.rec.t0).toFixed(1) + ' s' : ''}</span>`;
    },
  });
  // Folgeregelung je Simulationsschritt (Totzeit-Puffer + Tiefpass)
  let teleAcc = 0;
  T.tick = function (dt) {
    if (!tele.on || !tele.leader) return;
    const S = FD.sim;
    tele.buf.push({ t: S.t, q: tele.leader.slice() });
    while (tele.buf.length > 1 && tele.buf[1].t <= S.t - tele.latency) tele.buf.shift();
    const qd = tele.buf[0].q;
    const a = 1 - Math.exp(-2 * Math.PI * tele.fc * dt);
    tele.f = tele.f.map((v, i) => v + a * (qd[i] - v));
    S.setArmCmd(tele.side, tele.f, 'player');
    teleAcc += dt;
    if (teleAcc >= 0.05) {
      teleAcc = 0;
      tele.recSample && tele.recSample();
    }
  };
  FD.on('frame', () => {
    if (tele.on && tele.leader) FD.view.setGhost(tele.side, tele.leader);
  });
})();
