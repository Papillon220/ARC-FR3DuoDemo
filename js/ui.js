/* MobileFR3DuoSim – UI-Grundgerüst: Reiter, Werkzeugleiste, HUD, Scope, Tastatur, Farbschema, Demo, Vollbild, Aufzeichnung */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const C = FD.config;

  const U = (FD.ui = { tabs: [], active: null, activeTop: null, lastSub: {} });

  /** Reiter in der Kopfzeile; Reiter mit mehreren Bereichen zeigen oben eine Unterauswahl */
  U.TOP = [
    { id: 'overview', title: 'Übersicht' },
    { id: 'arch', title: 'Architektur' },
    { id: 'fr3', title: 'FR3 Control' },
    { id: 'manual', title: 'Manuelle Steuerung' },
    { id: 'kin', title: 'Kinematik' },
    { id: 'nav', title: 'Localization & Navigation' },
    { id: 'mm', title: 'Mobile Manipulation' },
    { id: 'teach', title: 'Teach-In & MATLAB' },
    { id: 'gello', title: 'Gello' },
  ];

  // ------------------------------------------------------------------
  // Bausteine
  // ------------------------------------------------------------------
  U.btn = (label, onclick, cls, title) => h('button', { class: 'btn ' + (cls || ''), onclick, title, type: 'button' }, label);
  U.num = (val, onchange, o) => {
    o = o || {};
    const el = h('input', { type: 'number', value: val, step: o.step != null ? o.step : 1, class: o.cls || '', title: o.title });
    if (o.min != null) el.min = o.min;
    if (o.max != null) el.max = o.max;
    el.addEventListener('change', () => {
      const v = parseFloat(el.value);
      if (Number.isFinite(v)) onchange(v, el);
    });
    return el;
  };
  U.sel = (opts, val, onchange) => {
    const el = h('select', { onchange: () => onchange(el.value) }, opts.map(([v, l]) => h('option', { value: v }, l)));
    el.value = val;
    return el;
  };
  U.chk = (label, checked, onchange, title) => {
    const inp = h('input', { type: 'checkbox' });
    inp.checked = !!checked;
    inp.addEventListener('change', () => onchange(inp.checked));
    const el = h('label', { class: 'chk', title }, inp, h('span', null, label));
    el.input = inp;
    return el;
  };
  /** Schieberegler mit Zahlenfeld; fmt: Anzeigefaktor (z. B. 100 für %) */
  U.slider = (label, val, min, max, step, onchange, o) => {
    o = o || {};
    const f = o.factor || 1;
    const rng = h('input', { type: 'range', min, max, step, value: val });
    const num = h('input', { type: 'number', min: min * f, max: max * f, step: step * f, value: +(val * f).toFixed(o.digits != null ? o.digits : 2), class: 'w64' });
    rng.addEventListener('input', () => {
      num.value = +(rng.value * f).toFixed(o.digits != null ? o.digits : 2);
      onchange(+rng.value);
    });
    num.addEventListener('change', () => {
      const v = FD.clamp(+num.value / f, min, max);
      rng.value = v;
      onchange(v);
    });
    const el = h('div', { class: 'srow' }, h('span', { class: 'slbl', title: o.title }, label), rng, num, o.unit ? h('span', { class: 'unit' }, o.unit) : null);
    el.set = (v) => {
      rng.value = v;
      if (document.activeElement !== num) num.value = +(v * f).toFixed(o.digits != null ? o.digits : 2);
    };
    return el;
  };
  U.card = (title, ...children) => h('div', { class: 'card' }, title ? h('h3', null, title) : null, ...children);
  U.row = (...c) => h('div', { class: 'row' }, ...c);
  U.field = (label, input) => h('label', { class: 'field' }, h('span', null, label), input);
  U.hint = (text) => h('p', { class: 'hint', html: text });
  U.matrix = (rows, digits, rowLabels, colLabels) => {
    const t = h('table', { class: 'matrix' });
    if (colLabels) t.appendChild(h('tr', null, rowLabels ? h('td') : null, colLabels.map((c) => h('td', { class: 'lbl', style: { textAlign: 'right' } }, c))));
    rows.forEach((r, i) =>
      t.appendChild(
        h(
          'tr',
          null,
          rowLabels ? h('td', { class: 'lbl' }, rowLabels[i]) : null,
          r.map((v) => h('td', { class: 'v' }, typeof v === 'number' ? v.toFixed(digits == null ? 3 : digits) : v))
        )
      )
    );
    return t;
  };
  U.seg = (opts, val, onchange, cls) => {
    const el = h('div', { class: 'subnav seg-sm ' + (cls || '') });
    const btns = opts.map(([v, l, t]) =>
      h(
        'button',
        {
          type: 'button',
          title: t,
          onclick: () => {
            el.set(v);
            onchange(v);
          },
        },
        l
      )
    );
    el.append(...btns);
    el.set = (v) => btns.forEach((b, i) => b.classList.toggle('active', opts[i][0] === v));
    el.set(val);
    return el;
  };
  U.copy = (text) => {
    try {
      navigator.clipboard.writeText(text);
      FD.toast('In die Zwischenablage kopiert', 'ok');
    } catch (e) {
      FD.toast('Kopieren nicht möglich', 'err');
    }
  };
  /** Gedrückt halten = wiederholen bzw. halten (onUp beim Loslassen) */
  U.holdBtn = (label, onDown, onUp, cls, title) => {
    const b = U.btn(label, null, cls, title);
    let on = false;
    b.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      on = true;
      b.classList.add('on');
      onDown();
    });
    const up = () => {
      if (!on) return;
      on = false;
      b.classList.remove('on');
      onUp && onUp();
    };
    ['pointerup', 'pointerleave', 'pointercancel'].forEach((ev) => b.addEventListener(ev, up));
    return b;
  };
  U.deg = (r, d) => FD.fmt(r * FD.R2D, d == null ? 1 : d);

  /** Bereich registrieren; def.group = Reiter, unter dem er erscheint (Standard: eigener Reiter) */
  U.register = function (id, def) {
    def.id = id;
    def.group = def.group || id;
    U.tabs.push(def);
  };
  const tabOf = (id) => U.tabs.find((t) => t.id === id);
  U.show = function (id) {
    let leaf = tabOf(id);
    if (!leaf) leaf = U.tabs.find((t) => t.group === id);
    if (!leaf) return;
    const top = leaf.group;
    for (const t of U.TOP) {
      t.btn.classList.toggle('active', t.id === top);
      t.pane.classList.toggle('active', t.id === top);
    }
    for (const t of U.tabs) {
      t.pane.classList.toggle('active', t === leaf);
      if (t.subBtn) t.subBtn.classList.toggle('active', t === leaf);
    }
    U.lastSub[top] = leaf.id;
    const prev = U.active;
    U.active = leaf.id;
    U.activeTop = top;
    document.body.dataset.tab = top;
    document.body.dataset.sub = leaf.id;
    if (prev !== leaf.id) {
      const p = tabOf(prev);
      if (p && p.leave) p.leave();
      if (leaf.enter) leaf.enter();
    }
    FD.store.set('tab', leaf.id);
    setTimeout(() => FD.view.resize(), 30);
  };

  // ------------------------------------------------------------------
  // Farbschema
  // ------------------------------------------------------------------
  let themeBtn;
  U.setTheme = function (t) {
    document.documentElement.dataset.theme = t;
    FD.store.set('theme', t);
    if (themeBtn) {
      themeBtn.textContent = t === 'light' ? '☾' : '☀';
      themeBtn.title = t === 'light' ? 'Dunkle Darstellung (Dark Mode)' : 'Helle Darstellung';
    }
    FD.emit('theme', t);
  };
  // Umgebung abdunkeln (Boden, Möbel, Wände, Hintergrund) für besseren Kontrast zum weißen Roboter – unabhängig vom Farbschema
  let envBtn;
  U.setEnvDark = function (on, persist) {
    on = !!on;
    if (on) document.documentElement.dataset.env = 'dark';
    else delete document.documentElement.dataset.env;
    if (persist !== false) FD.store.set('envDark', on); // Demo: nur anzeigen, gespeicherte Wahl bleibt
    if (envBtn) {
      envBtn.classList.toggle('on', on);
      envBtn.title = on ? 'Umgebung wieder hell darstellen' : 'Umgebung abdunkeln (besserer Kontrast zum Roboter)';
    }
    if (FD.view.setEnvDark) FD.view.setEnvDark(on);
  };

  // ------------------------------------------------------------------
  // Werkzeugleiste über der 3D-Ansicht
  // ------------------------------------------------------------------
  let elStatus, elTime, elPause, elHold, camSel, recBtn, recBadge, estopBtn;
  function buildToolbar() {
    const tb = document.getElementById('toolbar');
    elStatus = h('span', { class: 'pill ok status-pill' }, h('span', { class: 'pill-txt' }, 'Bereit'));
    elTime = h('span', { class: 'simtime' }, 't = 0.00 s');
    elPause = U.btn('❚❚', () => U.togglePause(), 'icon', 'Simulation anhalten / fortsetzen (P)');
    elHold = U.btn('✋', () => U.toggleHold(), 'icon', 'Roboterbewegung anhalten / fortsetzen – Zeit läuft weiter (Leertaste)');
    estopBtn = U.btn('⛔', () => (FD.sim.estop ? FD.sim.ackEstop() : FD.sim.triggerEstop('NOT-HALT (Werkzeugleiste)')), 'icon estop-btn', 'NOT-HALT auslösen / quittieren (Esc-Taste löst nicht aus)');
    const speed = U.sel(
      [
        ['0.25', '0.25×'],
        ['0.5', '0.5×'],
        ['1', '1×'],
        ['2', '2×'],
        ['5', '5×'],
        ['10', '10×'],
      ],
      '1',
      (v) => (FD.sim.speed = +v)
    );
    speed.title = 'Simulationsgeschwindigkeit';
    U.speedSel = speed;
    const toggles = [
      ['tcp', 'TCP', 'TCP-Punkte (orange) anzeigen'],
      ['labels', 'Text', 'Beschriftungen im 3D-Bild (Tische, Ziele, Ladestation …)'],
      ['frames', 'KS', 'Koordinatensysteme (TMR, Arm-Basen, DH-Frames, TCP)'],
      ['trace', 'Spur', 'Spur der Basis und der TCPs'],
      ['path', 'Pfad', 'Geplanter Pfad und Vorausschaupunkt'],
      ['lidar', 'Lidar', 'Scanpunkte der beiden nanoScan3'],
      ['rays', 'Strahlen', 'Lidar-Strahlen (jeder dritte)'],
      ['particles', 'Partikel', 'Partikel der Lokalisierung'],
      ['ghosts', 'Schätzung', 'Geschätzte Posen: AMCL (violett), Odometrie (orange)'],
      ['fields', 'Felder', 'Sicherheitsfelder: Schutzfeld (rot), Warnfeld (gelb)'],
      ['workspace', 'Arbeitsraum', 'Reichweite 855 mm und Manipulierbarkeit 700 mm um J2 (Handbuch Kap. 4.2)'],
      ['cad', 'CAD', 'Detailmodell aus franka_description (TMR, Spine, Montagekit, Kopf, FR3-Glieder) statt vereinfachter Geometrie – nur über Webserver'],
    ].map(([k, l, t]) => {
      const b = U.btn(
        l,
        () => {
          FD.view.show[k] = !FD.view.show[k];
          b.classList.toggle('on', FD.view.show[k]);
          FD.view.applyShow();
        },
        'chip' + (FD.view.show[k] ? ' on' : ''),
        t
      );
      b.dataset.show = k;
      return b;
    });
    U.syncToggles = () => toggles.forEach((b) => b.classList.toggle('on', !!FD.view.show[b.dataset.show]));
    camSel = U.sel(
      FD.view.VIEWS.map(([k, l, key]) => [k, `${key}  ${l}`]),
      'iso',
      (v) => FD.view.setView(v)
    );
    camSel.title = 'Ansicht (Tasten 1–0)';
    FD.on('view', (v) => camSel && (camSel.value = v));
    recBtn = U.btn('⏺ Daten', () => U.toggleRec(), 'chip rec', 'Messdaten aufzeichnen (50 Hz) – erneut klicken: Stopp und CSV speichern');
    tb.append(
      elStatus,
      elTime,
      elPause,
      elHold,
      speed,
      U.btn('↺', () => {
        FD.sim.reset();
        FD.toast('Simulation zurückgesetzt');
      }, 'chip', 'Simulation, Roboter und Objekte zurücksetzen'),
      estopBtn,
      h('span', { class: 'sep' }),
      ...toggles,
      U.btn('⌫', () => FD.view.clearTrace(), 'chip', 'Spuren löschen'),
      h('span', { class: 'grow' }),
      camSel,
      h('span', { class: 'sep' }),
      recBtn
    );
    const demoBtn = document.getElementById('demoBtn');
    const demoMenu = document.getElementById('demoMenu');
    if (demoBtn && demoMenu) {
      demoBtn.addEventListener('click', (e) => {
        e.stopPropagation();
        demoMenu.classList.toggle('open');
      });
      demoMenu.addEventListener('click', (e) => {
        const b = e.target.closest('[data-demo]');
        if (!b) return;
        demoMenu.classList.remove('open');
        U.startDemo(b.dataset.demo);
      });
      document.addEventListener('click', () => demoMenu.classList.remove('open'));
    } else if (demoBtn) demoBtn.addEventListener('click', () => U.startDemo());
    recBadge = document.getElementById('recBadge');
  }

  // Datenaufzeichnung: Scope-Puffer ab Start als CSV
  let rec = null;
  U.toggleRec = function () {
    if (!rec) {
      rec = { t0: FD.sim.t };
      recBtn.classList.add('on');
      FD.toast('Aufzeichnung läuft – erneut klicken zum Speichern');
      return;
    }
    const rows = FD.sim.scope.filter((s) => s.t >= rec.t0);
    rec = null;
    recBtn.classList.remove('on');
    recBtn.textContent = '⏺ Daten';
    recBadge.classList.remove('show');
    const head = ['t', 'x', 'y', 'th', 'x_odom', 'y_odom', 'th_odom', 'x_amcl', 'y_amcl', 'th_amcl', 'vx', 'vy', 'w', 'vx_soll', 'vy_soll', 'w_soll', 'spine', 'spine_soll']
      .concat([1, 2, 3, 4, 5, 6, 7].map((i) => 'qL' + i), [1, 2, 3, 4, 5, 6, 7].map((i) => 'qR' + i), ['tcpL_x', 'tcpL_y', 'tcpL_z', 'tcpR_x', 'tcpR_y', 'tcpR_z', 'wL', 'wR', 'SoC', 'imu_wx', 'imu_wy', 'imu_wz', 'imu_ax', 'imu_ay', 'imu_az', 'wz_odom']);
    const f = (v, d) => (v == null || !Number.isFinite(v) ? '' : v.toFixed(d == null ? 4 : d).replace('.', ','));
    const lines = rows.map((s) =>
      [s.t, ...s.b, ...s.o, ...(s.e || [null, null, null]), ...s.v, ...s.vc, s.s, s.sc, ...s.qL, ...s.qR, ...s.pL, ...s.pR, s.wL, s.wR, s.soc, ...(s.imu || [null, null, null, null, null, null, null])].map((v) => f(v)).join(';')
    );
    FD.download('fr3duo_messdaten_' + new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-') + '.csv', head.join(';') + '\n' + lines.join('\n'), 'text/csv;charset=utf-8');
    FD.toast(rows.length + ' Messpunkte gespeichert', 'ok');
  };

  U.togglePause = function () {
    FD.sim.paused = !FD.sim.paused;
    FD.toast(FD.sim.paused ? 'Simulation angehalten – P setzt fort' : 'Simulation läuft');
  };
  U.toggleHold = function () {
    FD.sim.hold = !FD.sim.hold;
    FD.toast(FD.sim.hold ? 'Roboterbewegung angehalten – Leertaste setzt fort' : 'Roboterbewegung fortgesetzt');
  };

  // ------------------------------------------------------------------
  // HUD
  // ------------------------------------------------------------------
  let hudBase, hudArms, hudEstop, hudPause, hudSafety, hudReflex, hudBat;
  function buildHud() {
    const hud = document.getElementById('hud');
    hudBase = h('div', { class: 'box' });
    hudArms = h('div', { class: 'box' });
    hud.append(hudBase, hudArms);
    const hr = document.getElementById('hudRight');
    hudEstop = h('div', { class: 'estop' }, h('span', null, '⛔ NOT-HALT'), h('span', { class: 'reason', style: { fontWeight: 500 } }), U.btn('Quittieren', () => FD.sim.ackEstop(), 'small'));
    hudReflex = h(
      'div',
      { class: 'estop reflex' },
      h('span', null, '⚠ Reflex: Kollision'),
      h('span', { class: 'reason', style: { fontWeight: 500 } }),
      U.btn('Fehler quittieren', () => FD.sim.errorRecovery(), 'small', 'entspricht FrankaRobot.automatic_error_recovery()')
    );
    hudPause = h('div', { class: 'box pausebox' });
    hudSafety = h('div', { class: 'box monbox' });
    hudBat = h('div', { class: 'box' });
    hr.append(hudEstop, hudReflex, hudPause, hudSafety, hudBat);
    const upd = () => {
      hudEstop.classList.toggle('show', FD.sim.estop);
      hudEstop.querySelector('.reason').textContent = FD.sim.estopReason;
      const r = FD.sim.reflex;
      hudReflex.classList.toggle('show', !!r);
      hudReflex.querySelector('.reason').textContent = r ? r.a + ' ↔ ' + r.b : '';
    };
    FD.on('estop', upd);
    FD.on('reflex', upd);
  }
  function updateHud() {
    const S = FD.sim;
    const b = S.base,
      v = S.vel;
    const L = FD.loc.est;
    let s = `<b>Basis</b>&nbsp; x ${FD.fmt(b.x, 3)} &nbsp;y ${FD.fmt(b.y, 3)} m &nbsp;θ ${U.deg(b.th)}°<br><b>v</b> ${FD.fmt(v.vx, 2)} | ${FD.fmt(v.vy, 2)} m/s &nbsp;ω ${FD.fmt(v.w * FD.R2D, 0)} °/s`;
    if (L && FD.loc.on) s += `<br><b>AMCL</b> Δ ${FD.fmt(Math.hypot(L.x - b.x, L.y - b.y) * 1000, 0)} mm · Δθ ${U.deg(FD.wrapPi(L.th - b.th), 1)}°`;
    s += `<br><b>Odom</b> Δ ${FD.fmt(Math.hypot(S.odom.x - b.x, S.odom.y - b.y) * 1000, 0)} mm · Δθ ${U.deg(FD.wrapPi(S.odom.th - b.th), 1)}°`;
    hudBase.innerHTML = s;
    let a = `<b>Spine</b> ${FD.fmt(S.spine.s * 1000, 0)} mm · J2 ${FD.fmt((C.spine.j2Min + S.spine.s) * 1000, 0)} mm`;
    for (const side of C.arms) {
      const p = FD.M4.pos(S.frames[side][9]);
      const held = S.arm[side].held;
      a += `<br><b>TCP ${side}</b> ${FD.fmt(p[0], 3)} ${FD.fmt(p[1], 3)} ${FD.fmt(p[2], 3)} m · ${FD.fmt(S.arm[side].grip * 1000, 0)} mm${held ? ` · <span class="ok">${held.name}</span>` : ''}`;
    }
    hudArms.innerHTML = a;
    hudPause.style.display = S.paused || S.hold ? '' : 'none';
    hudPause.innerHTML = S.paused ? '❚❚ SIMULATION ANGEHALTEN · P setzt fort' : FD.twin && FD.twin.active() ? '✋ ZWILLING GESPERRT · Totmann: Shift oder RB halten' : '✋ BEWEGUNG ANGEHALTEN · Leertaste setzt fort';
    const sf = S.safety;
    const items = [];
    if (S.bump) items.push(`<div class="err">● Kollision Basis: ${S.bump}</div>`);
    // Robotermodi: Felder aus twin_node (realer TMR, echte Scans)
    const ext = sf.ext,
      pre = ext ? 'Roboter: ' : '';
    if (ext && !ext.on) items.push(ext.avail === false ? '<span class="muted">Roboter: Schutz-/Warnfeld nicht eingerichtet (scan_safety:=false)</span>' : '<div class="warn">● Roboter: Schutz-/Warnfeld ABGESCHALTET</div>');
    else if (!ext && !sf.enabled) items.push('<span class="muted">Sicherheitsfelder aus</span>');
    else if (!ext && sf.muted) items.push('<span class="warn">● Felder stummgeschaltet (Andocken)</span>');
    else if (sf.state === 'schutz') items.push(`<div class="err">● ${pre}Schutzfeld verletzt – Stopp</div>`);
    else if (sf.state === 'warn') items.push(`<div class="warn">● ${pre}Warnfeld – ${FD.fmt(sf.scale * 100, 0)} % Geschwindigkeit</div>`);
    else if (sf.state === 'teil' || sf.state === 'ohne') {
      const miss = ['front', 'rear'].filter((k) => !(ext.lidars || {})[k]).map((k) => (k === 'front' ? 'vorne' : 'hinten'));
      items.push(`<div class="warn">● Roboter: kein Scan (${miss.join(', ')}) – max. 0,1 m/s</div>`);
    } else items.push(`<span class="ok">● ${pre}Felder frei</span>`);
    const col = S.collisions;
    if (col.length) items.push(`<div class="err">● ${col[0].a} ↔ ${col[0].b}</div>`);
    hudSafety.className = 'box monbox ' + (sf.state === 'schutz' || S.bump || col.length ? 'viol' : sf.state === 'warn' || sf.state === 'teil' || sf.state === 'ohne' ? 'warn' : '');
    hudSafety.innerHTML = items.join('');
    const bt = S.battery;
    if (FD.twin && FD.twin.connected) { hudBat.innerHTML = '<b>Akku</b> realer TMR: kein Wert (nur am UI-Panel)'; return; }
    hudBat.innerHTML = `<b>Akku</b> ${FD.fmt(bt.soc * 100, 0)} % · ${FD.fmt(S.batteryVoltage(), 2)} V · ${FD.fmt(bt.power, 0)} W${bt.charging ? ' · <span class="ok">⚡ lädt</span>' : ''}`;
  }

  function updateToolbar() {
    const S = FD.sim;
    elTime.textContent = 't = ' + S.t.toFixed(2) + ' s';
    elPause.textContent = S.paused ? '▶' : '❚❚';
    elPause.classList.toggle('on', S.paused);
    elHold.classList.toggle('on', S.hold);
    estopBtn.classList.toggle('on', S.estop);
    let cls = 'pill ok',
      txt = 'Manuell';
    if (S.estop) (cls = 'pill err'), (txt = 'NOT-HALT');
    else if (S.reflex) (cls = 'pill err'), (txt = 'Reflex');
    else if (FD.task.running) (cls = 'pill run'), (txt = FD.task.status);
    else if (FD.teach && FD.teach.running) (cls = 'pill run'), (txt = FD.teach.status);
    else if (FD.nav.active()) (cls = 'pill run'), (txt = 'Navigation · ' + (FD.nav.goal && FD.nav.goal.name ? FD.nav.goal.name : FD.nav.state));
    if (S.hold) txt += ' · angehalten';
    elStatus.className = cls + ' status-pill';
    if (elStatus.firstChild.textContent !== txt) {
      elStatus.firstChild.textContent = txt;
      elStatus.title = txt;
    }
    if (rec) {
      const n = FD.sim.scope.filter((s) => s.t >= rec.t0).length;
      recBtn.textContent = '■ ' + n;
      recBadge.textContent = 'Messdaten ' + (FD.sim.t - rec.t0).toFixed(1) + ' s';
      recBadge.classList.add('show');
    }
  }

  // ------------------------------------------------------------------
  // Scope (Zeitverläufe)
  // ------------------------------------------------------------------
  const RGB = ['#f03e3e', '#37b24d', '#1c7ed6'];
  // Scope-Signale: ist/soll lesen ein Sample der Simulation (FD.sim.scope). Mit verbundenem Zwilling zeigt „Ist“ den
  // realen TMR: real(r) liest ein Sample aus FD.twin.scope (src 'twin', 20 Hz) bzw. FD.slam.imu (src 'imu', IMU);
  // real: null = am Roboter nicht verfügbar; sollReal: false = Soll ist am Roboter bedeutungslos (dann ausgeblendet).
  const IMU_CH = (names, k0, sc) => names.map((n, i) => ({ name: n, color: RGB[i], ist: (s) => s.imu && s.imu[k0 + i] * sc, real: (r) => r.imu[k0 + i] * sc, noSoll: true }));
  const SIGNALS = {
    vel: {
      label: 'Basisgeschwindigkeit [m/s, rad/s]',
      ch: ['vx', 'vy', 'ω'].map((n, i) => ({ name: n, color: RGB[i], ist: (s) => s.v[i], soll: (s) => s.vc[i], real: (r) => r.v && r.v[i] })),
    },
    pose: {
      label: 'Basispose x, y [m] (Ist = wahr, Soll = AMCL)',
      realLabel: 'Basispose x, y [m] (Ist = TMR: SLAM-Pose bzw. Odometrie)',
      ch: ['x', 'y'].map((n, i) => ({ name: n, color: RGB[i], ist: (s) => s.b[i], soll: (s) => s.e && s.e[i], real: (r) => r.b && r.b[i], sollReal: false })),
    },
    locerr: {
      label: 'Lokalisierungsfehler [mm]',
      realLabel: 'Lokalisierungsfehler [mm] – am Roboter ohne wahre Pose nicht messbar',
      ch: [
        { name: 'Odometrie', color: '#f08c00', ist: (s) => Math.hypot(s.o[0] - s.b[0], s.o[1] - s.b[1]) * 1000, noSoll: true, real: null },
        { name: 'AMCL', color: '#7048e8', ist: (s) => (s.e ? Math.hypot(s.e[0] - s.b[0], s.e[1] - s.b[1]) * 1000 : null), noSoll: true, real: null },
      ],
    },
    qL: {
      label: 'Gelenkwinkel links [°]',
      ch: C.jointColors.map((c, i) => ({ name: 'q' + (i + 1), color: c, ist: (s) => s.qL[i] * FD.R2D, soll: (s) => s.qLc[i] * FD.R2D, real: (r) => r.qL && r.qL[i] * FD.R2D })),
    },
    qR: {
      label: 'Gelenkwinkel rechts [°]',
      ch: C.jointColors.map((c, i) => ({ name: 'q' + (i + 1), color: c, ist: (s) => s.qR[i] * FD.R2D, soll: (s) => s.qRc[i] * FD.R2D, real: (r) => r.qR && r.qR[i] * FD.R2D })),
    },
    tcp: {
      label: 'TCP-Position (Welt) [m]',
      ch: [
        ...['xL', 'yL', 'zL'].map((n, i) => ({ name: n, color: RGB[i], ist: (s) => s.pL[i], noSoll: true, real: (r) => r.pL && r.pL[i] })),
        ...['xR', 'yR', 'zR'].map((n, i) => ({ name: n, color: RGB[i], ist: (s) => s.pR[i], noSoll: true, dash: true, real: (r) => r.pR && r.pR[i] })),
      ],
    },
    spine: { label: 'Spine-Hub [mm]', ch: [{ name: 'Hub', color: '#19b6ae', ist: (s) => s.s * 1000, soll: (s) => s.sc * 1000, real: (r) => r.s != null && r.s * 1000 }] },
    manip: {
      label: 'Manipulierbarkeit w = √det(J·Jᵀ)',
      ch: [
        { name: 'links', color: '#1c7ed6', ist: (s) => s.wL, noSoll: true, real: (r) => r.wL },
        { name: 'rechts', color: '#e8590c', ist: (s) => s.wR, noSoll: true, real: (r) => r.wR },
      ],
    },
    soc: {
      label: 'Akku-Ladezustand [%]',
      realLabel: 'Akku-Ladezustand [%] – der TMR meldet keinen Ladezustand (weder ROS noch Desk-API)',
      ch: [{ name: 'SoC', color: '#40c057', ist: (s) => s.soc, noSoll: true, real: null }],
    },
    imuW: {
      label: 'IMU Drehrate ω [°/s] (TMR-KS, Sim: ideal)',
      realLabel: 'IMU Drehrate ω [°/s] (olixSense X1, TMR-KS; < 1,4 °/s meldet der Sensor als 0)',
      src: 'imu',
      ch: [...IMU_CH(['ωx', 'ωy', 'ωz'], 0, FD.R2D), { name: 'ωz Odometrie', color: '#868e96', dash: true, ist: (s) => s.imu && s.imu[6] * FD.R2D, real: (r) => r.imu[6] * FD.R2D, noSoll: true }],
    },
    imuA: {
      label: 'IMU Beschleunigung a [m/s²] (TMR-KS, mit g; Sim: ideal)',
      realLabel: 'IMU Beschleunigung a [m/s²] (olixSense X1, TMR-KS, mit g)',
      src: 'imu',
      ch: IMU_CH(['ax', 'ay', 'az'], 3, 1),
    },
  };
  const SCOPE_DEF = { sig: 'vel', on: {}, soll: true, ist: true, win: 10, open: true };
  function loadScopeState() {
    const st = Object.assign({}, SCOPE_DEF, FD.store.get('scope', {}));
    if (!SIGNALS[st.sig]) st.sig = 'vel';
    st.on = st.on || {};
    for (const k in SIGNALS) if (!Array.isArray(st.on[k]) || st.on[k].length !== SIGNALS[k].ch.length) st.on[k] = SIGNALS[k].ch.map(() => true);
    if (![5, 10, 30, 60].includes(+st.win)) st.win = 10;
    return st;
  }
  let scopePlot,
    scopeEl,
    chanEl,
    setScopeOpen = () => {},
    scopeState = loadScopeState();
  U.setScopeSignal = (k) => {
    scopeState.sig = k;
    if (U._sigSel) U._sigSel.value = k;
    U._renderChannels && U._renderChannels();
  };
  function buildScope() {
    scopeEl = document.getElementById('scope');
    const cv = h('canvas');
    scopePlot = new FD.Plot(cv);
    const save = () => FD.store.set('scope', scopeState);
    const toggle = U.btn(scopeState.open ? '▾ Scope' : '▸ Scope', () => setScopeOpen(!scopeState.open), 'small');
    setScopeOpen = (open) => {
      scopeState.open = open;
      toggle.textContent = open ? '▾ Scope' : '▸ Scope';
      scopeEl.classList.toggle('collapsed', !open);
      save();
      FD.view.resize();
    };
    const sigSel = U.sel(
      Object.entries(SIGNALS).map(([k, s]) => [k, s.label]),
      scopeState.sig,
      (v) => {
        scopeState.sig = v;
        save();
        renderChannels();
      }
    );
    U._sigSel = sigSel;
    sigSel.title = 'Dargestellte Größe';
    chanEl = h('span', { style: { display: 'inline-flex', gap: '10px', alignItems: 'center', flexWrap: 'wrap' } });
    const sollChk = U.chk('Soll (gestrichelt)', scopeState.soll, (v) => {
      scopeState.soll = v;
      save();
    });
    const istChk = U.chk('Ist', scopeState.ist, (v) => {
      scopeState.ist = v;
      save();
    });
    function renderChannels() {
      const sig = SIGNALS[scopeState.sig];
      chanEl.innerHTML = '';
      sig.ch.forEach((c, i) =>
        chanEl.appendChild(
          U.chk(h('span', { style: { color: c.color, fontWeight: 600 } }, c.name), scopeState.on[scopeState.sig][i], (v) => {
            scopeState.on[scopeState.sig][i] = v;
            save();
          })
        )
      );
      const noSoll = sig.ch.every((c) => c.noSoll);
      sollChk.style.display = istChk.style.display = noSoll ? 'none' : '';
    }
    U._renderChannels = renderChannels;
    const head = h(
      'div',
      { class: 'head' },
      toggle,
      sigSel,
      chanEl,
      h('span', { class: 'sep' }),
      sollChk,
      istChk,
      h('span', { class: 'grow' }),
      U.sel(
        [
          ['5', '5 s'],
          ['10', '10 s'],
          ['30', '30 s'],
          ['60', '60 s'],
        ],
        String(scopeState.win),
        (v) => {
          scopeState.win = +v;
          save();
        }
      )
    );
    renderChannels();
    scopeEl.append(head, cv);
    scopeEl.classList.toggle('collapsed', !scopeState.open);
  }
  function series(data, get) {
    const out = [];
    for (const s of data) {
      const v = get(s);
      if (v == null || !Number.isFinite(v)) continue;
      out.push([s.t, v]);
    }
    return out;
  }
  const tail = (arr, t0) => {
    let a = arr.length;
    while (a > 0 && arr[a - 1].t >= t0) a--;
    return arr.slice(a);
  };
  function updateScope() {
    if (!scopeState.open) return;
    const S = FD.sim;
    const t1 = S.t,
      t0 = t1 - scopeState.win;
    const data = tail(S.scope, t0);
    const sig = SIGNALS[scopeState.sig];
    const on = scopeState.on[scopeState.sig];
    // verbundener Zwilling: „Ist“ = realer TMR
    const real = !!(FD.twin && FD.twin.connected);
    const rdata = real ? tail(sig.src === 'imu' ? (FD.slam && FD.slam.imu) || [] : FD.twin.scope, t0) : null;
    const out = [];
    sig.ch.forEach((c, i) => {
      if (!on[i]) return;
      const ist = scopeState.ist || c.noSoll;
      if (ist && !(real && c.real === null)) out.push({ name: c.name, color: c.color, dash: c.dash ? [6, 3] : null, data: real ? series(rdata, c.real) : series(data, c.ist) });
      if (scopeState.soll && !c.noSoll && !(real && c.sollReal === false)) out.push({ name: ist ? null : c.name, color: c.color, dash: [4, 3], width: 1, data: series(data, c.soll) });
    });
    let title = real ? (sig.realLabel || sig.label) + ' · Ist = realer TMR' : sig.label;
    if (real && sig.src === 'imu' && !rdata.length) title += ' – keine IMU-Daten (SLAM-Brücke twin_slam ≥ V1.7 nötig)';
    scopePlot.draw({ series: out, xRange: [Math.max(0, t0), Math.max(t1, scopeState.win)], xLabel: 't [s]', title });
  }

  // ------------------------------------------------------------------
  // Tastatur
  //   global: Leertaste anhalten, P Pause, 1–0 Ansichten, F1 Vollbild
  //   Manuelle Steuerung: W/S vor/zurück, A/D seitwärts, Q/E drehen, R/F Spine, Pfeile/Bild↑↓ TCP kartesisch, G Greifer, Tab Arm wechseln
  // ------------------------------------------------------------------
  U.keysHeld = new Set();
  const typing = (el) => el && (el.tagName === 'TEXTAREA' || el.tagName === 'SELECT' || el.isContentEditable || (el.tagName === 'INPUT' && !['range', 'checkbox', 'radio', 'button'].includes(el.type)));
  const keyName = (e) => e.key.toLowerCase();
  U.DRIVE_KEYS = ['w', 'a', 's', 'd', 'q', 'e', 'r', 'f', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright', 'pageup', 'pagedown'];

  function onKeyDown(e) {
    if (typing(e.target)) return;
    const k = keyName(e);
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    if (k === 'escape' && U.demoState) {
      e.preventDefault();
      U.stopDemo();
      return;
    }
    if (k === 'f1' || (k === 'escape' && U.fullState)) {
      e.preventDefault();
      if (!e.repeat && (k === 'f1' || U.fullState)) U.toggleFull();
      return;
    }
    if (k === 'escape' && FD.view.picking()) {
      FD.view.cancelPick();
      return;
    }
    if (k === ' ') {
      e.preventDefault();
      if (document.activeElement && document.activeElement !== document.body) document.activeElement.blur();
      if (!e.repeat) U.toggleHold();
      return;
    }
    if (k === 'p' && !e.repeat) {
      e.preventDefault();
      U.togglePause();
      return;
    }
    const code = e.code && e.code.startsWith('Numpad') ? e.code.slice(6) : k;
    const v = FD.view.VIEWS.find((x) => x[2] === code);
    if (v && !e.repeat) {
      e.preventDefault();
      FD.view.setView(v[0]);
      return;
    }
    if (U.DRIVE_TABS.includes(U.active)) {
      if (U.DRIVE_KEYS.includes(k)) {
        e.preventDefault();
        if (!U.keysHeld.has(k)) {
          U.keysHeld.add(k);
          FD.emit('keys');
        }
        return;
      }
      if (k === 'g' && !e.repeat) FD.sim.toggleGrip(U.activeArm);
      if (k === 'tab') {
        e.preventDefault();
        U.setActiveArm(U.activeArm === 'L' ? 'R' : 'L');
      }
    }
  }
  function onKeyUp(e) {
    const k = keyName(e);
    if (U.keysHeld.delete(k)) FD.emit('keys');
  }
  U.activeArm = 'L';
  // Reiter, in denen Fahrtasten (W/A/S/D, Q/E, R/F, Pfeile) wirken
  U.DRIVE_TABS = ['manual', 'fr3', 'nav-slam'];
  U.setActiveArm = (s) => {
    U.activeArm = s;
    FD.emit('activeArm', s);
  };
  /** Manuelle Fahrbefehle aus Tastatur/Knöpfen/Controller zusammenführen (Aufruf je Bild) */
  U.manual = { vx: 0, vy: 0, w: 0, spine: 0, cart: [0, 0, 0], src: null };
  U.tick = function (dt) {
    const S = FD.sim;
    const m = U.manual;
    let vx = m.vx,
      vy = m.vy,
      w = m.w,
      sp = m.spine;
    const cart = m.cart.slice();
    if (U.DRIVE_TABS.includes(U.active)) {
      const kh = U.keysHeld;
      if (kh.has('w')) vx += 1;
      if (kh.has('s')) vx -= 1;
      if (kh.has('a')) vy += 1;
      if (kh.has('d')) vy -= 1;
      if (kh.has('q')) w += 1;
      if (kh.has('e')) w -= 1;
      if (kh.has('r')) sp += 1;
      if (kh.has('f')) sp -= 1;
      if (kh.has('arrowup')) cart[0] += 1;
      if (kh.has('arrowdown')) cart[0] -= 1;
      if (kh.has('arrowleft')) cart[1] += 1;
      if (kh.has('arrowright')) cart[1] -= 1;
      if (kh.has('pageup')) cart[2] += 1;
      if (kh.has('pagedown')) cart[2] -= 1;
    }
    const pad = FD.pad && FD.pad.out;
    if (pad && pad.active) {
      vx += pad.vx;
      vy += pad.vy;
      w += pad.w;
      sp += pad.spine;
      for (let i = 0; i < 3; i++) cart[i] += pad.cart[i];
    }
    let driving = Math.abs(vx) + Math.abs(vy) + Math.abs(w) > 1e-3;
    // Vorschau der Fahrt („FR3 Control“): Fahrbefehle verschieben nur die graue Zielpose, der Roboter steht
    if (driving && U.basePreviewDrive && U.basePreviewDrive(FD.clamp(vx, -1, 1), FD.clamp(vy, -1, 1), FD.clamp(w, -1, 1), dt)) driving = false;
    if (driving) {
      if (FD.nav.active() || FD.task.running) {
        FD.task.stop();
        FD.nav.cancel();
        FD.toast('Automatik abgebrochen – manuelle Fahrt');
      }
      if (U.driveFrame === 'world') {
        // feldorientiert: Welt-Befehl in das TMR-KS drehen
        const c = Math.cos(S.base.th),
          sn = Math.sin(S.base.th);
        [vx, vy] = [c * vx + sn * vy, -sn * vx + c * vy];
      }
      const vm = C.tmr.vmax * S.vScale,
        wm = C.tmr.wmax * Math.max(0.3, S.vScale);
      S.setBaseCmd(FD.clamp(vx, -1, 1) * vm, FD.clamp(vy, -1, 1) * vm, FD.clamp(w, -1, 1) * wm, 'manual');
      U._drove = true;
    } else if (U._drove && S.baseOwner === 'manual') {
      S.setBaseCmd(0, 0, 0, 'manual');
      U._drove = false;
    }
    if (sp && !S.paused) S.setSpine(S.spine.cmd + FD.clamp(sp, -1, 1) * C.spine.vmax * 0.8 * dt);
    if ((cart[0] || cart[1] || cart[2]) && !S.paused && U.cartJog && !(U.cartPreviewJog && U.cartPreviewJog(cart, dt))) U.cartJog(cart, dt);
  };

  // ------------------------------------------------------------------
  // Demo-Modus: Vollbild, Endlos-Mission (Würfel zwischen Tischen), Kopfkamera eingeblendet
  // ------------------------------------------------------------------
  U.demoState = null;
  /** Sortier-Demo: jede Runde neue Anordnung, zufällige Farbzuordnung (jede Kiste mind. eine Farbe) und Regalplätze */
  // Sortier-Demo: Folgekamera von vorne über den Tisch auf Roboter und Kisten
  const SORT_FOLLOW = [4.4, -0.7, 2.0];
  function demoSortRun() {
    const W = FD.world;
    const names = W.SORT_COLORS.map((c) => c[0]);
    let assign;
    do {
      assign = {};
      for (const n of names) assign[n] = Math.random() < 0.5 ? 'A' : 'B';
    } while (new Set(Object.values(assign)).size < 2);
    const slots = ['Regal 1 · Platz 1', 'Regal 1 · Platz 2', 'Regal 2 · Platz 1', 'Regal 2 · Platz 2'].sort(() => Math.random() - 0.5);
    Object.assign(W.sort, { assign, slot: { A: slots[0], B: slots[1] }, seed: 1 + Math.floor(Math.random() * 1e6), perColor: 2 });
    FD.sim.loadScenario('sortieren');
    FD.nav.src = 'amcl';
    setTimeout(() => U.demoState && FD.view.setView('folgen', { follow: SORT_FOLLOW }), 80);
    FD.missions.sort();
  }
  function demoRun() {
    const d = U.demoState;
    if (!d) return;
    if (d.kind === 'sort') return demoSortRun();
    const W = FD.world;
    const cubes = W.objects.filter((o) => !FD.sim.twoArm(o) && !o.held);
    if (!cubes.length) return;
    // abwechselnd: Würfel von dort holen, wo sie liegen, und auf den jeweils anderen Tisch bringen; zwischendurch Tablett bzw. Kiste
    d.k = (d.k || 0) + 1;
    const tray = W.objects.find((o) => o.kind === 'tray');
    const box = W.objects.find((o) => o.kind === 'box');
    if (box && d.k % 8 === 2 && W.surfaces.some((s) => s.name === 'Schrank')) {
      const on = W.surfaceAt(box.T[3], box.T[7], box.T[11]);
      FD.missions.tray(box.id, on && on.name === 'Schrank' ? 'Werkbank' : 'Schrank');
      return;
    }
    if (tray && d.k % 4 === 0) {
      const onA = W.surfaceAt(tray.T[3], tray.T[7], tray.T[11]);
      FD.missions.tray(tray.id, onA && onA.name === 'Tisch A' ? 'Tisch B' : 'Tisch A');
      return;
    }
    const o = cubes[d.k % cubes.length];
    const on = W.surfaceAt(o.T[3], o.T[7], o.T[11]);
    const dest = on && on.name === 'Tisch A' ? 'Tisch B' : 'Tisch A';
    FD.missions.fetch(o.id, dest, 'auto');
  }
  /** Ansichtsleiste im Demo-Modus: Perspektiven, Kamerabild, GELLO ein/aus */
  function buildDemoViews() {
    const el = document.getElementById('demoViews');
    if (!el || el.childElementCount) return;
    const V = FD.view;
    const views = [
      ['folgen', 'Folgen'],
      ['iso', 'Iso'],
      ['vorne', 'Vorne'],
      ['seite', 'Seite'],
      ['oben', 'Oben'],
      ['kopf', 'Kopfkamera'],
    ];
    const btns = views.map(([k, l]) => h('button', { type: 'button', 'data-view': k, onclick: () => V.setView(k) }, l));
    const pipBtn = h('button', { type: 'button', class: 'dv-toggle', title: 'Kopfkamera als Bild im Bild', onclick: () => {
      V.pip = V.pip ? null : 'kopf';
      mark();
    } }, 'Bild im Bild');
    const gelBtn = h('button', { type: 'button', class: 'dv-toggle', title: 'GELLO-Pult in der Demo einblenden', onclick: () => {
      if (U.demoState) U.demoState.gello = !U.demoState.gello;
      mark();
    } }, 'GELLO');
    const mark = () => {
      btns.forEach((b) => b.classList.toggle('active', b.dataset.view === V.viewName));
      pipBtn.classList.toggle('active', !!V.pip);
      gelBtn.classList.toggle('active', !!(U.demoState && U.demoState.gello));
    };
    el.append(...btns, h('span', { class: 'dv-sep' }), pipBtn, gelBtn);
    FD.on('view', mark);
    U.markDemoViews = mark;
  }
  // Vollbild für die Demo. Ohne Benutzergeste (Start über den Link-Parameter ?demo, Gamepad) lehnt der Browser ab:
  // dann läuft die Demo im Fenster, und der erste Klick (nicht auf „Demo beenden“) schaltet auf Vollbild.
  function demoFullscreen(first) {
    const de = document.documentElement;
    if (!de.requestFullscreen || document.fullscreenElement || !U.demoState) return;
    de.requestFullscreen()
      .then(() => U.demoState && (U.demoState.fs = true))
      .catch(() => {
        if (!U.demoState) return;
        if (first) FD.toast('Klick in die Ansicht schaltet auf Vollbild · Esc beendet die Demo');
        window.addEventListener('pointerdown', (e) => !(e.target.closest && e.target.closest('.demo-exit')) && demoFullscreen(false), { once: true, capture: true });
      });
  }
  // Demo direkt beim Laden starten, wenn die Seite mit ?demo (Labor) bzw. ?demo=sort aufgerufen wird (Link „Demo“ der Labor-Übersicht)
  U.demoFromUrl = function () {
    const q = new URLSearchParams(location.search);
    if (!q.has('demo')) return;
    const kind = q.get('demo');
    q.delete('demo'); // nach dem Beenden bzw. Neuladen wieder die normale Seite
    history.replaceState(null, '', location.pathname + (q.toString() ? '?' + q : '') + location.hash);
    U.startDemo(kind);
  };
  U.startDemo = function (kind) {
    if (U.demoState) return;
    if (U.fullState) U.toggleFull();
    const S = FD.sim,
      V = FD.view;
    kind = kind === 'sort' ? 'sort' : 'labor';
    buildDemoViews();
    U.demoState = { kind, gello: false, pip: V.pip, view: V.viewName, speed: S.speed, scope: scopeState.open, scenario: FD.world.scenario, src: FD.nav.src, sort: JSON.parse(JSON.stringify(FD.world.sort)), show: { labels: V.show.labels, trace: V.show.trace }, envDark: !!V.envDark };
    // Demo: keine TCP-Spuren, keine Beschriftungen, abgedunkelte Umgebung (höherer Kontrast) – ohne die eigene Einstellung zu speichern
    Object.assign(V.show, { labels: false, trace: false });
    V.applyShow(false);
    U.setEnvDark(true, false);
    if (U.syncToggles) U.syncToggles();
    const title = document.getElementById('demoTitle');
    if (title) title.textContent = kind === 'sort' ? 'Würfel sortieren & einlagern' : 'Mobile Manipulation';
    document.body.classList.add('demo');
    demoFullscreen(true);
    S.paused = false;
    S.hold = false;
    S.speed = 1;
    if (S.estop) S.ackEstop();
    S.errorRecovery();
    if (kind === 'sort') S.speed = 2; // ca. 7,5 min Simulationszeit je Runde → im Zeitraffer
    else S.loadScenario('labor');
    FD.nav.src = 'amcl';
    V.pip = 'kopf';
    setTimeout(() => {
      V.resize();
      V.setView('folgen', kind === 'sort' ? { follow: SORT_FOLLOW } : undefined);
      if (U.markDemoViews) U.markDemoViews();
    }, 80);
    demoRun();
  };
  U.stopDemo = function () {
    const d = U.demoState;
    if (!d) return;
    U.demoState = null;
    FD.task.stop();
    const S = FD.sim,
      V = FD.view;
    S.speed = d.speed;
    Object.assign(FD.world.sort, d.sort); // Sortierkonfiguration des Benutzers wiederherstellen
    S.loadScenario(d.scenario);
    FD.nav.src = d.src;
    Object.assign(V.show, d.show); // Anzeigen und Kontrast wie vor der Demo
    V.applyShow(false);
    U.setEnvDark(d.envDark, false);
    if (U.syncToggles) U.syncToggles();
    document.body.classList.remove('demo');
    if (document.fullscreenElement && document.exitFullscreen) document.exitFullscreen().catch(() => {});
    if (!d.scope) setScopeOpen(false);
    V.pip = d.pip;
    setTimeout(() => {
      V.resize();
      V.setView(d.view === 'folgen' ? 'iso' : d.view);
    }, 80);
  };
  FD.on('task', () => {
    if (U.demoState && !FD.task.running) setTimeout(() => U.demoState && !FD.task.running && demoRun(), U.demoState.kind === 'sort' ? 5000 : 1500); // Sortier-Demo: Ergebnis kurz zeigen
  });

  // Vollbild (F1): nur Hauptansicht und Scope
  U.fullState = null;
  U.toggleFull = function () {
    if (U.demoState) return;
    const d = U.fullState;
    if (!d) {
      U.fullState = { scope: scopeState.open, fs: false };
      document.body.classList.add('fullview');
      if (!scopeState.open) setScopeOpen(true);
      const de = document.documentElement;
      if (de.requestFullscreen && !document.fullscreenElement)
        de.requestFullscreen()
          .then(() => U.fullState && (U.fullState.fs = true))
          .catch(() => {});
    } else {
      U.fullState = null;
      document.body.classList.remove('fullview');
      if (!d.scope) setScopeOpen(false);
      if (document.fullscreenElement && document.exitFullscreen) document.exitFullscreen().catch(() => {});
    }
    setTimeout(() => FD.view.resize(), 80);
  };
  document.addEventListener('fullscreenchange', () => {
    if (!document.fullscreenElement && U.demoState && U.demoState.fs) U.stopDemo();
    if (!document.fullscreenElement && U.fullState && U.fullState.fs) U.toggleFull();
  });

  // Rahmen für das eingeblendete Kamerabild
  let pipFrame;
  function updatePip() {
    const r = FD.view.pipRect;
    if (!pipFrame) {
      pipFrame = h('div', { class: 'pip-frame' }, h('div', { class: 'pip-title' }));
      document.getElementById('viewport').appendChild(pipFrame);
    }
    pipFrame.style.display = r ? '' : 'none';
    if (!r) return;
    Object.assign(pipFrame.style, { left: r.x + 'px', top: r.y + 'px', width: r.w + 'px', height: r.h + 'px' });
    const v = FD.view.VIEWS.find((x) => x[0] === FD.view.pip);
    pipFrame.firstChild.textContent = v ? v[1] : '';
  }

  // ------------------------------------------------------------------
  // Init & Update
  // ------------------------------------------------------------------
  U.init = function () {
    document.querySelectorAll('.version').forEach((el) => (el.textContent = FD.VERSION));
    FD.showLastModified();
    themeBtn = document.getElementById('themeBtn');
    themeBtn.addEventListener('click', () => U.setTheme(document.documentElement.dataset.theme === 'light' ? 'dark' : 'light'));
    U.setTheme(FD.store.get('theme', 'dark'));
    envBtn = document.getElementById('envBtn');
    envBtn.addEventListener('click', () => U.setEnvDark(!FD.view.envDark));
    U.setEnvDark(FD.store.get('envDark', true)); // Standard: Umgebung abgedunkelt (höherer Kontrast zum weißen Roboter)
    buildToolbar();
    buildHud();
    buildScope();
    const tabsEl = document.getElementById('tabs'),
      panes = document.getElementById('panes');
    for (const top of U.TOP) {
      top.btn = h('button', { class: 'tab-btn', type: 'button', role: 'tab', onclick: () => U.show(U.lastSub[top.id] || top.id) }, top.title);
      top.pane = h('div', { class: 'pane' });
      tabsEl.appendChild(top.btn);
      panes.appendChild(top.pane);
      const kids = U.tabs.filter((t) => t.group === top.id);
      if (kids.length > 1) {
        const nav = h('div', { class: 'subnav' });
        for (const t of kids) {
          t.subBtn = h('button', { type: 'button', onclick: () => U.show(t.id) }, t.title);
          nav.appendChild(t.subBtn);
        }
        top.pane.appendChild(nav);
      }
      for (const t of kids) {
        t.pane = h('div', { class: 'pane' });
        top.pane.appendChild(t.pane);
        t.build(t.pane);
      }
    }
    if (U.buildEnv) U.buildEnv(document.getElementById('envPanel'));
    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', () => {
      U.keysHeld.clear();
      FD.emit('keys');
    });
    const st = FD.store.get('tab', 'overview');
    U.show(tabOf(st) ? st : 'overview');
  };

  let lastUi = 0,
    lastScope = 0;
  U.update = function (now) {
    if (now - lastUi > 80) {
      lastUi = now;
      updateToolbar();
      updateHud();
      const t = tabOf(U.active);
      if (t && t.update) t.update();
      if (U.updateEnv) U.updateEnv();
    }
    if (now - lastScope > 50) {
      lastScope = now;
      updateScope();
    }
    updatePip();
  };
})();
