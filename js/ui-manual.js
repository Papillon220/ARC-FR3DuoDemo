/* MobileFR3DuoSim – Reiter „Manuelle Steuerung“: Fahren, Spine, Gelenke, kartesisches Verfahren, Greifer, Controller */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const C = FD.config;
  const M4 = FD.M4,
    K = FD.kin;

  U.driveFrame = FD.store.get('driveFrame', 'robot');
  const cartCfg = (U.cartCfg = { frame: FD.store.get('cartFrame', 'base'), v: 0.1, w: 0.5, mode: 'arm' });

  /** Kartesisches Verfahren des aktiven Arms (Tastatur, Knöpfe, Controller); cart = [x, y, z] in −1…1, rot optional */
  U.cartJog = function (cart, dt, rot) {
    const S = FD.sim;
    const side = U.activeArm;
    const T = S.frames[side][9];
    let d = [cart[0] * cartCfg.v * dt, cart[1] * cartCfg.v * dt, cart[2] * cartCfg.v * dt];
    let r = rot ? rot.map((x) => x * cartCfg.w * dt) : [0, 0, 0];
    if (cartCfg.frame === 'base') {
      const Tb = K.baseT(S.base);
      d = M4.rotVec(Tb, d);
      r = M4.rotVec(Tb, r);
    } else if (cartCfg.frame === 'tool') {
      d = M4.rotVec(T, d);
      r = M4.rotVec(T, r);
    }
    // Ziel: aktuelle Soll-Pose (aus qc) + Inkrement
    const Fc = K.chain(side, S.arm[side].qc, S.spine.cmd, S.base);
    const Tc = Fc[9];
    let Tg = new Float64Array(Tc);
    const ang = Math.hypot(r[0], r[1], r[2]);
    if (ang > 1e-9) {
      const k = r.map((x) => x / ang);
      const Rk = M4.I();
      const c = Math.cos(ang),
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
    U.moveTcpTo(side, Tg, cartCfg.mode);
  };
  /** TCP-Sollpose per IK anfahren (nur Arm, Arm + Spine oder Ganzkörper) */
  U.moveTcpTo = function (side, Tg, mode) {
    const S = FD.sim;
    const r = K.ik({ side, target: Tg, q: S.arm[side].qc, s: S.spine.cmd, base: S.base, mode: mode || 'arm', iters: 12, rest: FD.poses.get('home', side) });
    if (r.ep > 0.02) {
      U.jogWarn = 'Arbeitsraumgrenze erreicht';
      return false;
    }
    if (!S.setArmCmd(side, r.q)) {
      U.jogWarn = 'Gesperrt: Kollision ' + (S.lastBlock ? S.lastBlock.a + ' ↔ ' + S.lastBlock.b : '');
      return false;
    }
    U.jogWarn = '';
    if (mode !== 'arm') S.setSpine(r.s);
    if (mode === 'whole') {
      // Basisbewegung als Geschwindigkeitsbefehl (Ganzkörper): Differenz in einem Schritt
      const b = S.base,
        dx = r.base.x - b.x,
        dy = r.base.y - b.y,
        dth = FD.wrapPi(r.base.th - b.th);
      const c = Math.cos(b.th),
        s = Math.sin(b.th);
      const g = 6;
      S.setBaseCmd(g * (c * dx + s * dy), g * (-s * dx + c * dy), g * dth, 'manual');
      U._wbT = performance.now();
    }
    return true;
  };

  let jointRows = {},
    keyEls = {},
    wheelBars = [],
    wheelState = null,
    tcpEl,
    warnEl,
    spineSl,
    gripSl,
    padEl,
    adEl,
    twEl,
    twLog,
    twBtn,
    armSeg;
  function jointCard() {
    const wrap = h('div');
    const build = () => {
      wrap.innerHTML = '';
      jointRows = {};
      const side = U.activeArm;
      for (let i = 0; i < 7; i++) {
        const lo = C.qMin[i] * FD.R2D,
          hi = C.qMax[i] * FD.R2D;
        const rng = h('input', { type: 'range', min: lo, max: hi, step: 0.1 });
        const num = h('input', { type: 'number', min: lo.toFixed(1), max: hi.toFixed(1), step: 0.5, class: 'w64' });
        const ist = h('span', { class: 'jist' });
        const setQ = (deg) => {
          const S = FD.sim;
          const q = S.arm[side].qc.slice();
          q[i] = FD.clamp(deg, lo, hi) * FD.D2R;
          if (!S.setArmCmd(side, q)) FD.toast(S.reflex ? 'Reflex aktiv – erst quittieren' : 'Gesperrt: Kollision ' + (S.lastBlock ? S.lastBlock.a + ' ↔ ' + S.lastBlock.b : ''), 'warn');
        };
        rng.addEventListener('input', () => setQ(+rng.value));
        num.addEventListener('change', () => setQ(+num.value));
        const row = h('div', { class: 'jrow' }, h('span', { class: 'jname', style: { '--c': C.jointColors[i] } }, 'q' + (i + 1)), rng, num, ist);
        row.title = `Grenzen ${lo.toFixed(1)}° … ${hi.toFixed(1)}° · v_max ${(C.dqMax[i] * FD.R2D).toFixed(0)} °/s`;
        jointRows[i] = { rng, num, ist };
        wrap.appendChild(row);
      }
    };
    build();
    FD.on('activeArm', build);
    return wrap;
  }

  U.register('manual', {
    title: 'Manuelle Steuerung',
    build(pane) {
      const S = FD.sim;
      // ---------------- Fahren ----------------
      const dirs = [
        ['↖', 1, 1, 0],
        ['↑', 1, 0, 0],
        ['↗', 1, -1, 0],
        ['←', 0, 1, 0],
        ['■', 0, 0, 0],
        ['→', 0, -1, 0],
        ['↙', -1, 1, 0],
        ['↓', -1, 0, 0],
        ['↘', -1, -1, 0],
      ];
      const pad = h('div', { class: 'dpad' });
      for (const [l, vx, vy, w] of dirs) {
        if (l === '■') {
          pad.appendChild(U.btn('■', () => S.setBaseCmd(0, 0, 0, 'manual'), 'stopbtn', 'Stopp'));
          continue;
        }
        pad.appendChild(
          U.holdBtn(
            l,
            () => Object.assign(U.manual, { vx, vy, w }),
            () => Object.assign(U.manual, { vx: 0, vy: 0, w: 0 })
          )
        );
      }
      const rot = h(
        'div',
        { class: 'dpad-rot' },
        U.holdBtn('⟲', () => (U.manual.w = 1), () => (U.manual.w = 0), '', 'Drehen gegen den Uhrzeigersinn (Q)'),
        U.holdBtn('⟳', () => (U.manual.w = -1), () => (U.manual.w = 0), '', 'Drehen im Uhrzeigersinn (E)')
      );
      const vSl = U.slider('v_max', S.vScale, 0.05, 1, 0.05, (v) => (S.vScale = v), { factor: C.tmr.vmax, unit: 'm/s', digits: 2, title: 'Geschwindigkeitsbegrenzung (Datenblatt: 1,5 m/s)' });
      const frameSeg = U.seg(
        [
          ['robot', 'Roboter-KS', 'Vorne = Blickrichtung des TMR'],
          ['world', 'Welt-KS', 'Feldorientiert: vorne = +x der Welt, unabhängig von der Drehung (holonom)'],
        ],
        U.driveFrame,
        (v) => {
          U.driveFrame = v;
          FD.store.set('driveFrame', v);
        }
      );
      wheelBars = C.tmr.drives.map((d) => d.name.replace('Antrieb ', '')).map((n) => {
        const bar = h('i');
        const val = h('span', { class: 'mono' });
        const row = h('div', { class: 'wheel' }, h('span', null, n), h('div', { class: 'wbar' }, bar), val);
        row.bar = bar;
        row.val = val;
        return row;
      });
      const keys = [
        ['W', 'S', 'vor / zurück'],
        ['A', 'D', 'seitwärts links / rechts'],
        ['Q', 'E', 'drehen links / rechts'],
        ['R', 'F', 'Spine hoch / runter'],
        ['↑', '↓', 'TCP ±x'],
        ['←', '→', 'TCP ±y'],
        ['Bild↑', 'Bild↓', 'TCP ±z'],
        ['G', 'Tab', 'Greifer · Arm wechseln'],
      ];
      const keyMap = { W: 'w', S: 's', A: 'a', D: 'd', Q: 'q', E: 'e', R: 'r', F: 'f', '↑': 'arrowup', '↓': 'arrowdown', '←': 'arrowleft', '→': 'arrowright', 'Bild↑': 'pageup', 'Bild↓': 'pagedown' };
      const km = h('div', { class: 'keymap' });
      keyEls = {};
      for (const [a, b, d] of keys) {
        const ka = h('span', { class: 'kbd' + (a.length > 2 ? ' wide' : '') }, a),
          kb = h('span', { class: 'kbd' + (b.length > 2 ? ' wide' : '') }, b);
        if (keyMap[a]) keyEls[keyMap[a]] = ka;
        if (keyMap[b]) keyEls[keyMap[b]] = kb;
        km.append(h('span', { class: 'pair' }, ka, kb), h('span', { class: 'desc' }, d), h('span'));
      }
      FD.on('keys', () => {
        for (const k in keyEls) keyEls[k].classList.toggle('down', U.keysHeld.has(k));
      });
      pane.appendChild(
        U.card(
          'Basis fahren (holonom)',
          h('div', { class: 'drive' }, pad, h('div', { class: 'drive-side' }, rot, frameSeg)),
          vSl,
          h('div', { class: 'subhead' }, 'Lenkantriebe (ARGO Drive): Lenkwinkel δ und Raddrehzahl'),
          ...wheelBars,
          U.hint('Fahrwerk nach franka_description (tmrv0_2): zwei lenkbare Antriebe (r = 50 mm) diagonal bei (+0,3 | −0,2) m und (−0,3 | +0,2) m, zwei Lenkrollen an den anderen Ecken. Je Antrieb: v<sub>i</sub> = v + ω × r<sub>i</sub>, also v<sub>ix</sub> = v<sub>x</sub> − ω·y<sub>i</sub>, v<sub>iy</sub> = v<sub>y</sub> + ω·x<sub>i</sub>; δ<sub>i</sub> = atan2(v<sub>iy</sub>, v<sub>ix</sub>) (auf ±90° begrenzt, dann Drehrichtung umgekehrt), ω<sub>Rad</sub> = |v<sub>i</sub>|/r.'),
          h('details', { class: 'fold' }, h('summary', null, 'Tastatur'), km)
        )
      );
      // ---------------- Spine ----------------
      spineSl = U.slider('Hub', S.spine.cmd, 0, C.spine.stroke, 0.001, (v) => S.setSpine(v), { factor: 1000, unit: 'mm', digits: 0 });
      pane.appendChild(
        U.card(
          'Franka Spine (Hubachse)',
          spineSl,
          h(
            'div',
            { class: 'row' },
            U.btn('Unten', () => S.setSpine(0), 'small'),
            U.btn('Nenn (1306 mm)', () => S.setSpine(C.spine.nominal), 'small'),
            U.btn('Oben', () => S.setSpine(C.spine.stroke), 'small')
          ),
          U.hint(`J2-Höhe (Schulter) = ${(C.spine.j2Min * 1000).toFixed(0)} mm + Hub, Hub 0 … ${(C.spine.stroke * 1000).toFixed(0)} mm nach franka_description (prismatisches Gelenk franka_spine_vertical_joint); Handbuch Abb. 8: J2 713 … 1464 mm. v<sub>max</sub> = 0,3 m/s (Datenblatt).`)
        )
      );
      // ---------------- Arme ----------------
      armSeg = U.seg(
        [
          ['L', 'Linker Arm (192.0.2.12)'],
          ['R', 'Rechter Arm (192.0.2.11)'],
        ],
        U.activeArm,
        (v) => U.setActiveArm(v)
      );
      FD.on('activeArm', (s) => armSeg.set(s));
      const poseBtn = (name, label, title) =>
        U.btn(label, () => {
          const both = poseBoth.input.checked;
          for (const side of both ? C.arms : [U.activeArm]) FD.twin.gotoPose(side, FD.poses.get(name, side), 0.5); // Zwilling: Roboter plant den Weg
        }, 'small', title);
      const poseBoth = U.chk('beide Arme', true, () => {});
      gripSl = U.slider('Greifer', C.gripper.stroke, 0, C.gripper.stroke, 0.001, (v) => S.setGrip(U.activeArm, v), { factor: 1000, unit: 'mm', digits: 0, title: 'Öffnung Robotiq 2F-85 (0 … 85 mm)' });
      const velSl = U.slider('Tempo', S.velScale, 0.05, 1, 0.05, (v) => (S.velScale = v), { factor: 100, unit: '%', digits: 0, title: 'Gelenkgeschwindigkeit relativ zu dq_max (FR3)' });
      pane.appendChild(
        U.card(
          'Arme – Gelenke',
          armSeg,
          jointCard(),
          h('div', { class: 'row' }, poseBtn('home', 'Home (Duo)', 'Arbeitspose vor dem Roboter, Greifer senkrecht'), poseBtn('carry', 'Transport', 'Kompakte Pose zum Fahren'), poseBtn('ready', 'FR3-Ready', 'home_configuration der Toolbox [0, −π/4, 0, −3π/4, 0, π/2, π/4]'), poseBtn('up', 'Kerze', 'Arm gestreckt'), poseBoth),
          gripSl,
          h('div', { class: 'row' }, U.btn('Öffnen', () => S.setGrip(U.activeArm, C.gripper.stroke), 'small'), U.btn('Schließen', () => S.setGrip(U.activeArm, 0), 'small'), U.btn('Beide öffnen', () => C.arms.forEach((s) => S.setGrip(s, C.gripper.stroke)), 'small')),
          velSl,
          U.chk('Kollisionsprüfung (sperrt Befehle, Reflex bei Bewegungen)', S.monitorArms, (v) => (S.monitorArms = v))
        )
      );
      // ---------------- Kartesisch ----------------
      const jogBtn = (label, ax, sg, rotAx) =>
        U.holdBtn(
          label,
          () => {
            const c = [0, 0, 0],
              r = [0, 0, 0];
            if (rotAx) r[ax] = sg;
            else c[ax] = sg;
            U._jog = { c, r };
          },
          () => (U._jog = null),
          'small'
        );
      tcpEl = h('div', { class: 'kv mono' });
      warnEl = h('div', { class: 'warn', style: { minHeight: '18px', fontSize: '12px' } });
      let follow = false;
      const followBtn = U.btn('Zielmarker', () => {
        follow = !follow;
        followBtn.classList.toggle('on', follow);
        if (follow) FD.view.showTarget(S.frames[U.activeArm][9], (T) => U.moveTcpTo(U.activeArm, T, cartCfg.mode));
        else FD.view.showTarget(null);
      }, 'small', 'Verschiebbaren Zielmarker am TCP einblenden (Pfeile ziehen)');
      FD.on('activeArm', () => follow && FD.view.showTarget(S.frames[U.activeArm][9], (T) => U.moveTcpTo(U.activeArm, T, cartCfg.mode)));
      U._leaveManual = () => {
        if (follow) followBtn.click();
      };
      pane.appendChild(
        U.card(
          'Arme – kartesisch (TCP)',
          h(
            'div',
            { class: 'row' },
            U.seg(
              [
                ['base', 'TMR-KS'],
                ['world', 'Welt'],
                ['tool', 'Werkzeug'],
              ],
              cartCfg.frame,
              (v) => {
                cartCfg.frame = v;
                FD.store.set('cartFrame', v);
                FD.emit('cartFrame');
              }
            )
          ),
          h(
            'div',
            { class: 'row' },
            U.seg(
              [
                ['arm', 'nur Arm', '7 Gelenke'],
                ['spine', 'Arm + Spine', '8 Freiheitsgrade'],
                ['whole', 'Ganzkörper', 'Arm + Spine + Basis (11 Freiheitsgrade)'],
              ],
              cartCfg.mode,
              (v) => (cartCfg.mode = v)
            )
          ),
          h('div', { class: 'jog' }, ...['x', 'y', 'z'].map((n, i) => h('div', { class: 'jogcol' }, jogBtn('+' + n, i, 1), jogBtn('−' + n, i, -1))), ...['Rx', 'Ry', 'Rz'].map((n, i) => h('div', { class: 'jogcol' }, jogBtn('+' + n, i, 1, true), jogBtn('−' + n, i, -1, true)))),
          U.slider('v', cartCfg.v, 0.01, 0.3, 0.01, (v) => (cartCfg.v = v), { unit: 'm/s', digits: 2 }),
          h('div', { class: 'row' }, followBtn, U.btn('Drehen', () => FD.view.setTargetMode('rotate'), 'small'), U.btn('Schieben', () => FD.view.setTargetMode('translate'), 'small')),
          warnEl,
          tcpEl
        )
      );
      // ---------------- Controller ----------------
      padEl = h('div', { class: 'kv' });
      pane.appendChild(
        U.card(
          'Controller (Xbox / Gamepad)',
          padEl,
          U.hint('Belegung wie im Gamepad-Demo des TMR (Handbuch Kap. 5.10.8): <b>RB halten</b> = Freigabe, linker Stick = v<sub>x</sub>/v<sub>y</sub>, rechter Stick ←/→ = ω, <b>LB</b> = höhere Geschwindigkeit. Wie am realen TMR: <b>RB + Steuerkreuz ↑/↓</b> Spine, <b>RB + A/B</b> Kompaktstellung linker/rechter Arm, <b>RB + Steuerkreuz ←/→</b> Demo linker/rechter Arm. Zusätzlich: LT/RT Spine, mit <b>Y halten</b> verfahren die Sticks den TCP des aktiven Arms, ohne RB: A Greifer, X/B Arm wählen, Start Not-Halt quittieren.')
        )
      );
      // ---------------- Digitaler Zwilling (Verbindung zum realen TMR) – oben im Reiter ----------------
      const TW = FD.twin;
      twEl = h('div', { class: 'kv' });
      twLog = h('div', { class: 'hint mono', style: { maxHeight: '90px', overflow: 'auto', fontSize: '11px' } });
      const urlIn = h('input', { type: 'text', value: TW.url, class: 'mono', style: { flex: '1', minWidth: '0' }, title: 'twin_node auf dem Companion-PC (ws://192.0.2.50:9090) oder Test-Roboter (ws://localhost:9090, node tools/twin-mock.js)' });
      twBtn = U.btn(TW.connected ? 'Trennen' : 'Verbinden', () => (TW.connected || TW.ws ? TW.disconnect() : TW.connect(urlIn.value.trim())), 'small');
      const modeSeg = U.seg(
        [
          ['shadow', 'Schatten (nur lesen)'],
          ['twin', 'Zwilling (steuern)'],
        ],
        TW.mode,
        (v) => TW.setMode(v)
      );
      const twCard = U.card(
        'Digitaler Zwilling (realer TMR)',
        h('div', { class: 'row' }, urlIn, twBtn, U.btn('Test-Roboter', () => (urlIn.value = 'ws://localhost:9090'), 'small', 'Adresse des Test-Roboters (node tools/twin-mock.js) eintragen')),
        modeSeg,
        twEl,
        twLog,
        U.hint('<b>Schatten</b>: die Simulation zeigt live den realen Roboter (Gelenke, Spine, Odometrie). <b>Zwilling</b>: Fahren, Spine, Gelenke, Koordinaten, Grundposen, Teach-In-Replay, Kompaktstellung und Demo gehen an Simulation <i>und</i> Roboter – beide bewegen sich nur, solange der Totmann gedrückt ist: <b>Shift halten</b> oder <b>RB</b> am Controller. Die graue Silhouette zeigt die reale Armstellung. Am Roboter fährt jede Armbewegung als geprüfter PTP-Abschnitt; Navigation und Missionen laufen nur in der Simulation. Sofort stoppen: Not-Halt am Roboter.')
      );
      pane.insertBefore(twCard, pane.firstChild);
      FD.on('twin', () => {
        twBtn.textContent = TW.connected ? 'Trennen' : TW.ws ? 'Abbrechen' : 'Verbinden';
        modeSeg.set && modeSeg.set(TW.mode);
      });
      // ---------------- Arm-Demo (wie ROS-2-Node arm_demo auf dem realen TMR) ----------------
      const AD = FD.armdemo;
      adEl = h('div', { class: 'kv' });
      const pauseBtn = U.btn('Pause', () => {
        AD.paused = !AD.paused;
        pauseBtn.textContent = AD.paused ? 'Weiter' : 'Pause';
      }, 'small', 'Hält die Arme am Ende des laufenden Abschnitts an (wie Loslassen von RB)');
      pane.appendChild(
        U.card(
          'Arm-Demo (wie Gamepad am realen TMR)',
          h('div', { class: 'row' },
            U.btn('Tisch einrichten', () => AD.setupTable(), 'small', 'Szenario „Teleoperation“, Spine 0,6 m, Arme kompakt, je ein Würfel bei A'),
            U.btn('Kompakt L', () => AD.request('L', 'home'), 'small', 'RB + A: linker Arm in die Kompaktstellung (Weg wird geplant)'),
            U.btn('Kompakt R', () => AD.request('R', 'home'), 'small', 'RB + B: rechter Arm in die Kompaktstellung'),
            U.btn('Demo L', () => AD.request('L', 'demo'), 'small', 'RB + Steuerkreuz ←: Demo linker Arm (nur aus der Kompaktstellung)'),
            U.btn('Demo R', () => AD.request('R', 'demo'), 'small', 'RB + Steuerkreuz →: Demo rechter Arm'),
            U.btn('Beide', () => C.arms.forEach((s) => AD.request(s, 'demo')), 'small', 'Beide Demos gleichzeitig'),
            pauseBtn,
            U.btn('Stopp', () => AD.stop(), 'small', 'Aufträge verwerfen – der laufende Abschnitt fährt zu Ende')
          ),
          adEl,
          U.hint('Demo „Pick &amp; Place am Tisch“: jeder Arm holt seinen Würfel bei A (0,92 m vor der Basis, ±0,30 m), setzt ihn bei B (0,78 m, ±0,48 m) ab und bringt ihn zurück – Greifer senkrecht, Absenken nahezu senkrecht. Passend dazu <b>Tisch einrichten</b> (Tischhöhe 0,75 m bei Spine 0,6 m). Kompaktstellung (seitlich ±0,42 m) und Demo sind identisch zum Node <b>arm_demo</b> auf dem realen TMR und offline geprüft: beide Demos gleichzeitig in beliebiger Phase ≥ 21 cm Armabstand, ≥ 10 cm zu Säule/Kopf/Basis, ≥ 14 cm über dem Tisch außer beim Greifen. Wie am Roboter laufen alle Fahrten als PTP-Abschnitte; ein begonnener Abschnitt fährt immer zu Ende (Abbruch eines laufenden PTP ist in franka_ros2 2.3.0 nicht möglich – sofort nur per Not-Halt). Mit Controller nur bei gehaltenem <b>RB</b>. Der Greifer schließt und öffnet nur in der Simulation.')
        )
      );
    },
    leave() {
      U._leaveManual && U._leaveManual();
    },
    update() {
      const S = FD.sim;
      const side = U.activeArm;
      for (let i = 0; i < 7; i++) {
        const r = jointRows[i];
        if (!r) continue;
        const qc = S.arm[side].qc[i] * FD.R2D;
        if (document.activeElement !== r.rng) r.rng.value = qc;
        if (document.activeElement !== r.num) r.num.value = qc.toFixed(1);
        r.ist.textContent = (S.arm[side].q[i] * FD.R2D).toFixed(1) + '°';
        const marg = Math.min(S.arm[side].q[i] - C.qMin[i], C.qMax[i] - S.arm[side].q[i]);
        r.ist.classList.toggle('warn', marg < 0.1);
      }
      spineSl.set(S.spine.cmd);
      gripSl.set(S.arm[side].gripCmd);
      const T = S.frames[side][9];
      const rpy = M4.toRPY(T);
      const p = M4.pos(T);
      const Tb = M4.mul(M4.inv(K.armBase(side, S.spine.s)), M4.mul(M4.inv(K.baseT(S.base)), T));
      const pb = M4.pos(Tb);
      tcpEl.innerHTML = `<b>Welt</b><span>x ${FD.fmt(p[0], 3)} y ${FD.fmt(p[1], 3)} z ${FD.fmt(p[2], 3)} m</span><b>RPY</b><span>${U.deg(rpy[0])}° ${U.deg(rpy[1])}° ${U.deg(rpy[2])}°</span><b>Arm-KS0</b><span>x ${FD.fmt(pb[0], 3)} y ${FD.fmt(pb[1], 3)} z ${FD.fmt(pb[2], 3)} m</span><b>w</b><span>${FD.fmt(S.manip ? S.manip[side] : 0, 4)}</span>`;
      warnEl.textContent = U.jogWarn || '';
      wheelState = K.driveInv(S.vel.vx, S.vel.vy, S.vel.w, wheelState);
      const u = wheelState.map((x) => x.omega);
      const umax = C.tmr.vmax / C.tmr.driveR;
      wheelBars.forEach((row, i) => {
        const f = FD.clamp(u[i] / umax, -1, 1);
        row.bar.style.width = Math.abs(f) * 50 + '%';
        row.bar.style.left = (f < 0 ? 50 - Math.abs(f) * 50 : 50) + '%';
        row.bar.style.background = f < 0 ? 'var(--warn)' : 'var(--accent)';
        row.val.textContent = 'δ ' + (wheelState[i].delta * FD.R2D).toFixed(0).padStart(3) + '° · ' + ((u[i] * 60) / (2 * Math.PI)).toFixed(0) + ' U/min';
      });
      const P = FD.pad;
      padEl.innerHTML = P && P.connected ? `<b>Verbunden</b><span>${P.id}</span><b>Freigabe</b><span class="${P.out.active ? 'ok' : 'muted'}">${P.out.active ? 'aktiv (RB)' : 'RB halten'}</span><b>Modus</b><span>${P.out.mode}</span>` : '<b>Status</b><span class="muted">Kein Controller – verbinden und eine Taste drücken (Seite über http://localhost öffnen)</span>';
      const TW = FD.twin;
      if (twEl && TW) {
        const st = TW.state;
        const f = (x, d) => (x == null ? '–' : x.toFixed(d));
        const deg = (x) => (x == null ? '–' : (x * FD.R2D).toFixed(1) + '°');
        const en = TW.enable();
        let html = `<b>Verbindung</b><span class="${TW.connected ? 'ok' : 'muted'}">${TW.status || 'getrennt'}${TW.connected ? ` · Daten ${TW.stateAge < 0.5 ? 'aktuell' : f(TW.stateAge, 1) + ' s alt'}${TW.rtt != null ? ' · RTT ' + f(TW.rtt, 0) + ' ms' : ''}` : ''}</span>`;
        html += `<b>Totmann</b><span class="${en ? 'ok' : 'muted'}">${en ? 'gedrückt' : 'Shift oder RB halten'}${st ? ' · Roboter ' + (st.en ? 'freigegeben' : 'gesperrt') : ''}</span>`;
        if (st) {
          html += `<b>Spine real</b><span>${st.spine == null ? '–' : f(st.spine * 1000, 0) + ' mm'}${st.spineState ? ' · ' + st.spineState : ''}</span>`;
          if (TW.dev) html += `<b>Abweichung</b><span>L ${deg(TW.dev.L)} · R ${deg(TW.dev.R)} · Spine ${TW.dev.spine == null ? '–' : f(TW.dev.spine * 1000, 0) + ' mm'}</span>`;
          if (st.arm) html += `<b>Arme real</b><span>L: ${(st.arm.L && st.arm.L.msg) || '–'} · R: ${(st.arm.R && st.arm.R.msg) || '–'}</span>`;
        }
        twEl.innerHTML = html;
        const sig = TW.msgs.length ? TW.msgs[0].t + TW.msgs.length : '';
        if (twLog._sig !== sig) {
          twLog._sig = sig;
          twLog.innerHTML = TW.msgs.slice(0, 8).map((m) => `${m.t} ${m.level === 'info' ? '' : m.level.toUpperCase() + ' '}${m.msg}`).join('<br>') || 'Meldungen des Roboters erscheinen hier.';
        }
      }
      const AD = FD.armdemo;
      if (adEl && AD) adEl.innerHTML = `<b>Linker Arm</b><span>${AD.st.L.msg}</span><b>Rechter Arm</b><span>${AD.st.R.msg}</span><b>Freigabe</b><span class="${AD.enabled() ? 'ok' : 'muted'}">${AD.paused ? 'Pause' : P && P.connected ? (P.out.active ? 'RB gehalten' : 'RB halten') : 'ohne Controller (Knöpfe)'}</span>`;
    },
  });

  // Kartesische Tipp-Knöpfe in jedem Bild auswerten
  FD.on('frame', (dt) => {
    if (U._jog && !FD.sim.paused) U.cartJog(U._jog.c, dt, U._jog.r);
    // Ganzkörper: Basisbefehl nach dem letzten Schritt wieder nullen
    if (U._wbT && performance.now() - U._wbT > 120) {
      U._wbT = 0;
      if (FD.sim.baseOwner === 'manual') FD.sim.setBaseCmd(0, 0, 0, 'manual');
    }
  });
})();
