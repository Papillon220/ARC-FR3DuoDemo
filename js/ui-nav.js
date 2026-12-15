/* MobileFR3DuoSim – Reiter „Localization & Navigation“: Navigation, Lokalisierung (AMCL, Odometrie), Kartierung und Sensoren */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const C = FD.config;
  const W = FD.world;

  const srcSeg = (val, onchange) =>
    U.seg(
      [
        ['truth', 'Ground Truth', 'Wahre Pose (nur in der Simulation verfügbar)'],
        ['odom', 'Odometrie', 'Koppelnavigation aus Radweg (und IMU)'],
        ['amcl', 'AMCL', 'Partikelfilter mit Lidar und Karte'],
      ],
      val,
      onchange
    );

  // ------------------------------------------------------------------
  // Mehrpunkt-Route: Wegpunkte per Klick in die 3D-Ansicht (Ziehen = Ausrichtung) oder aus der Zielliste
  // ------------------------------------------------------------------
  const routeEls = { adding: false };
  function routeCard(placeSel) {
    const N = FD.nav,
      RT = N.route;
    const arm = () =>
      FD.view.pick((g) => {
        N.routeAdd(g);
        if (routeEls.adding) arm();
      });
    const setAdding = (on) => {
      routeEls.adding = on;
      routeEls.addBtn.textContent = on ? '✓ Fertig' : '＋ Punkte im 3D-Bild';
      routeEls.addBtn.classList.toggle('primary', on);
      if (on) {
        FD.toast('Wegpunkte auf den Boden klicken, zum Ausrichten ziehen – danach mit Mausrad oder ↺/↻ am Punkt drehen. „Fertig“ oder Esc beendet');
        arm();
      } else if (FD.view.picking()) FD.view.cancelPick();
    };
    routeEls.addBtn = U.btn('＋ Punkte im 3D-Bild', () => setAdding(!routeEls.adding), 'small', 'Jeder Klick auf den Boden setzt einen Wegpunkt; Ziehen legt die Ausrichtung fest, danach Mausrad oder ↺/↻ am Punkt');
    routeEls.setAdding = setAdding;
    routeEls.list = h('div', { class: 'route-list' });
    routeEls.info = h('div', { class: 'muted' });
    const loopChk = U.chk('Rundkurs', RT.loop, (v) => {
      RT.loop = v;
      FD.emit('route');
    });
    const fill = () => {
      routeEls.list.innerHTML = '';
      if (!RT.pts.length) {
        routeEls.list.append(h('div', { class: 'muted' }, 'Noch keine Wegpunkte.'));
      } else {
        const rows = RT.pts.map((p, i) =>
          h(
            'tr',
            { class: (RT.running && RT.cur === i ? 'cur ' : '') + (RT.sel === i ? 'sel ' : '') + 'hov', onclick: () => N.routeSelect(RT.sel === i ? -1 : i) },
            h('td', { class: 'num' }, String(i + 1)),
            h('td', null, p.name),
            h('td', { class: 'num' }, p.x.toFixed(2)),
            h('td', { class: 'num' }, p.y.toFixed(2)),
            h('td', { class: 'num' }, p.th != null ? (p.th * FD.R2D).toFixed(0) + '°' : '–'),
            h(
              'td',
              { class: 'nowrap', onclick: (e) => e.stopPropagation() },
              U.btn('↺', (e) => N.routeRotate(i, (e && e.shiftKey ? 5 : 15) * FD.D2R), 'chip', 'Um 15° gegen den Uhrzeigersinn drehen (Umschalt: 5°)'),
              U.btn('↻', (e) => N.routeRotate(i, -(e && e.shiftKey ? 5 : 15) * FD.D2R), 'chip', 'Um 15° im Uhrzeigersinn drehen (Umschalt: 5°)'),
              U.btn('✕', () => N.routeRemove(i), 'chip', 'Wegpunkt entfernen')
            )
          )
        );
        routeEls.list.append(h('table', { class: 'tbl' }, h('tr', null, ['#', 'Name', 'x [m]', 'y [m]', 'θ', ''].map((x) => h('th', null, x))), rows));
      }
      const n = RT.pts.length;
      routeEls.info.textContent = n
        ? `${n} Wegpunkt${n > 1 ? 'e' : ''}${RT.loop && n > 2 ? ' · Rundkurs' : ''}` + (RT.running ? ` · fährt zu Punkt ${RT.cur + 1}` + (RT.laps ? ` · Runde ${RT.laps + 1}` : '') : '')
        : '';
    };
    FD.on('route', fill);
    fill();
    return U.card(
      'Mehrpunkt-Route (Wegpunkte)',
      h(
        'div',
        { class: 'row' },
        routeEls.addBtn,
        U.btn('＋ Ziel aus Liste', () => N.routeAdd(Object.assign({ name: placeSel.value }, W.places[placeSel.value])), 'small', 'Das oben gewählte benannte Ziel als Wegpunkt anhängen'),
        U.btn('↶', () => N.routeRemove(), 'small', 'Letzten Wegpunkt entfernen'),
        U.btn('Alle löschen', () => N.routeClear(), 'small')
      ),
      h(
        'div',
        { class: 'row' },
        U.seg(
          [
            ['pass', 'durchfahren', 'Ein durchgehender Pfad über alle Punkte – Zwischenpunkte werden ohne Halt passiert, ausgerichtet wird nur am letzten Punkt'],
            ['stop', 'anhalten', 'Jeden Punkt einzeln anfahren, dort anhalten und ausrichten'],
          ],
          RT.mode,
          (v) => (RT.mode = v)
        ),
        loopChk
      ),
      h('div', { class: 'row' }, U.btn('Planen', () => N.routePlan(), 'small', 'Gesamtpfad über alle Wegpunkte planen und anzeigen'), U.btn('▶ Route abfahren', () => N.routeRun(), 'small primary'), U.btn('■ Stopp', () => N.cancel(), 'small')),
      routeEls.info,
      routeEls.list,
      U.hint('Wie in der MobileRobotSim: Wegpunkte der Reihe nach setzen und abfahren. Beim Durchfahren plant A* (bzw. der gewählte Planer) jeden Abschnitt und hängt die Teilpfade aneinander; der Pure-Pursuit-Regler bremst erst vor dem letzten Punkt. Ausrichtung nachträglich ändern: Mausrad über einem Wegpunkt (5°, Umschalt 1°), Klick auf ↺/↻ neben dem ausgewählten Punkt (15°, Umschalt 5°) oder Pfeilspitze ziehen; Zeile anklicken wählt den Punkt aus. Die Route wird je Szenario im Browser gespeichert.')
    );
  }

  // ------------------------------------------------------------------
  // Navigation
  // ------------------------------------------------------------------
  let navEls = {};
  U.register('nav-plan', {
    group: 'nav',
    title: 'Navigation',
    build(pane) {
      const N = FD.nav,
        cfg = N.cfg;
      const placeSel = h('select');
      const fillPlaces = () => {
        placeSel.innerHTML = '';
        for (const k of Object.keys(W.places)) placeSel.appendChild(h('option', { value: k }, k));
      };
      fillPlaces();
      FD.on('world', fillPlaces);
      const goalOf = () => Object.assign({ name: placeSel.value }, W.places[placeSel.value]);
      const pickBtn = U.btn('◎ Ziel im 3D-Bild', () => {
        FD.toast('Ziel auf den Boden klicken, zum Ausrichten ziehen (Esc bricht ab)');
        FD.view.pick((g) => {
          g.name = 'Ziel';
          if (navEls.autoGo.input.checked) N.go(g);
          else N.planOnly(g);
        });
      }, 'small', 'Klick = Position, Ziehen = Ausrichtung');
      navEls.status = h('div', { class: 'status' });
      navEls.stats = h('div', { class: 'kv' });
      navEls.autoGo = U.chk('nach Klick sofort fahren', true, () => {});
      pane.append(
        U.card(
          'Ziel',
          h('div', { class: 'row' }, placeSel, U.btn('Planen', () => N.planOnly(goalOf()), 'small'), U.btn('▶ Fahren', () => N.go(goalOf()), 'small primary'), U.btn('■ Stopp', () => N.cancel(), 'small')),
          h('div', { class: 'row' }, pickBtn, navEls.autoGo),
          h(
            'div',
            { class: 'row' },
            U.btn('Rundfahrt (alle Ziele)', () => N.goSeq(Object.entries(W.places).map(([k, p]) => Object.assign({ name: k }, p)), true), 'small', 'Alle benannten Ziele zyklisch anfahren'),
            U.btn('⚡ Andocken', () => N.dock(), 'small', 'Zur Ladestation fahren und andocken (Schutzfelder werden zum Andocken stummgeschaltet)')
          ),
          h('div', { class: 'subhead' }, 'Positionsquelle der Navigation'),
          srcSeg(N.src, (v) => (N.src = v)),
          navEls.status,
          navEls.stats
        ),
        routeCard(placeSel),
        U.card(
          'Globaler Planer (Raster 5 cm)',
          h(
            'div',
            { class: 'row' },
            U.seg(
              [
                ['astar', 'A*'],
                ['dijkstra', 'Dijkstra'],
                ['greedy', 'Greedy'],
              ],
              cfg.planner,
              (v) => (cfg.planner = v)
            ),
            U.chk('8-Nachbarschaft', cfg.diag, (v) => (cfg.diag = v)),
            U.chk('glätten', cfg.smooth, (v) => (cfg.smooth = v))
          ),
          U.slider('Heuristik w', cfg.hw, 0.5, 5, 0.1, (v) => (cfg.hw = v), { digits: 1, title: 'f = g + w·h (w > 1: schneller, nicht mehr optimal)' }),
          U.slider('r_innen', cfg.rInsc, 0.2, 0.6, 0.01, (v) => {
            cfg.rInsc = v;
            FD.view.mapDirty();
          }, { unit: 'm', title: 'Sperrradius: halbe TMR-Breite 0,29 m + Reserve' }),
          U.slider('r_Kosten', cfg.rInfl, 0.3, 1.5, 0.05, (v) => {
            cfg.rInfl = v;
            FD.view.mapDirty();
          }, { unit: 'm', title: 'Kostenzone um Hindernisse' }),
          U.slider('Kostengewicht', cfg.wInfl, 0, 20, 0.5, (v) => {
            cfg.wInfl = v;
            FD.view.mapDirty();
          }, { digits: 1 }),
          U.chk('dynamische Hindernisse aus dem Scan (lokale Kostenkarte)', cfg.dynamic, (v) => (cfg.dynamic = v)),
          U.chk('Suchraum anzeigen (expandierte Knoten)', FD.view.show.search, (v) => {
            FD.view.show.search = v;
            FD.view.applyShow();
          })
        ),
        U.card(
          'Pfadverfolgung (holonomer Pure Pursuit)',
          U.slider('v_max', cfg.vmax, 0.1, 1.5, 0.05, (v) => (cfg.vmax = v), { unit: 'm/s' }),
          U.slider('Vorausschau', cfg.ld, 0.2, 2, 0.05, (v) => (cfg.ld = v), { unit: 'm' }),
          U.slider('k_θ', cfg.kth, 0.5, 5, 0.1, (v) => (cfg.kth = v), { digits: 1 }),
          h('div', { class: 'subhead' }, 'Ausrichtung während der Fahrt'),
          U.seg(
            [
              ['path', 'Fahrtrichtung'],
              ['goal', 'Zielorientierung'],
              ['fixed', 'konstant'],
            ],
            cfg.heading,
            (v) => (cfg.heading = v)
          ),
          U.hint('Holonom: Fahrtrichtung und Blickrichtung sind entkoppelt. v = v<sub>max</sub>·(p<sub>L</sub> − p)/|p<sub>L</sub> − p|, Abbremsen mit √(2·a·d), ω = k<sub>θ</sub>·(θ<sub>soll</sub> − θ). Blockiert das Schutzfeld länger als 2 s, wird mit den aktuellen Scanpunkten neu geplant.')
        )
      );
    },
    update() {
      const N = FD.nav;
      if (routeEls.adding && !FD.view.picking()) routeEls.setAdding(false); // mit Esc beendet
      const st ={ idle: 'bereit', drive: 'fährt', rotate: 'richtet aus', dock: 'dockt an', done: 'Ziel erreicht', fail: 'Fehler', planned: 'geplant' }[N.state] || N.state;
      navEls.status.className = 'status ' + (N.active() ? 'running' : N.state === 'fail' ? 'error' : '');
      navEls.status.textContent = 'Status: ' + st + (N.goal && N.goal.name ? ' · ' + N.goal.name : '') + (N.msg ? ' · ' + N.msg : '') + (N.active() && N.crossErr != null ? ` · Querabweichung ${(N.crossErr * 1000).toFixed(0)} mm` : '');
      const s = N.stats;
      navEls.stats.innerHTML = s ? `<b>expandiert</b><span class="mono">${s.expanded} Knoten</span><b>Rechenzeit</b><span class="mono">${s.ms.toFixed(1)} ms</span>${s.length != null ? `<b>Pfadlänge</b><span class="mono">${s.length.toFixed(2)} m (Raster ${s.rawLength.toFixed(2)} m)</span>` : ''}` : '';
    },
  });

  // ------------------------------------------------------------------
  // Lokalisierung
  // ------------------------------------------------------------------
  let locEls = {};
  U.register('nav-loc', {
    group: 'nav',
    title: 'Lokalisierung',
    build(pane) {
      const L = FD.loc,
        c = L.cfg,
        S = FD.sim,
        oc = S.odomCfg;
      locEls.info = h('div', { class: 'kv' });
      pane.append(
        U.card(
          'Monte-Carlo-Lokalisierung (Partikelfilter, AMCL-Prinzip)',
          U.chk('Lokalisierung aktiv', L.on, (v) => (L.on = v)),
          h(
            'div',
            { class: 'row' },
            U.btn('An wahrer Pose starten', () => L.init(S.base, { xy: 0.1, th: 0.05 }), 'small'),
            U.btn('Startpose klicken', () => {
              FD.toast('Geschätzte Startpose auf den Boden klicken und ziehen');
              FD.view.pick((g) => {
                L.init(g, { xy: 0.25, th: 0.2 });
                L.resetOdom(g);
              });
            }, 'small', 'wie „2D Pose Estimate“ in RViz'),
            U.btn('Global (gleichverteilt)', () => L.global(), 'small'),
            U.btn('Roboter entführen', () => kidnap(), 'small', 'Kidnapped Robot: Roboter heimlich versetzen')
          ),
          U.slider('Partikel N', c.n, 50, 3000, 50, (v) => (c.n = v), { digits: 0 }),
          U.slider('α1 (Dreh→Dreh)', c.a1, 0, 0.5, 0.01, (v) => (c.a1 = v)),
          U.slider('α2 (Weg→Dreh)', c.a2, 0, 0.5, 0.01, (v) => (c.a2 = v)),
          U.slider('α3 (Weg→Weg)', c.a3, 0, 0.5, 0.01, (v) => (c.a3 = v)),
          U.slider('α4 (Dreh→Weg)', c.a4, 0, 0.5, 0.01, (v) => (c.a4 = v)),
          U.slider('σ_hit', c.sigma, 0.02, 0.5, 0.01, (v) => (c.sigma = v), { unit: 'm' }),
          U.slider('Strahlen', c.beams, 10, 200, 5, (v) => (c.beams = v), { digits: 0 }),
          U.slider('Zufallsinjektion', c.inject, 0, 0.2, 0.005, (v) => (c.inject = v), { factor: 100, unit: '%', digits: 1 }),
          locEls.info,
          U.hint('Bewegungs-Update mit dem Odometrie-Inkrement seit dem letzten Scan, Mess-Update mit dem Likelihood Field der Karte (Abstand jedes Scanpunkts zum nächsten Hindernis), Resampling (Low Variance), wenn N<sub>eff</sub> &lt; N/2.')
        ),
        U.card(
          'Odometrie',
          U.slider('Schlupf (zufällig)', oc.slip, 0, 0.1, 0.002, (v) => (oc.slip = v), { factor: 100, unit: '%', digits: 1 }),
          U.slider('Gierrauschen', oc.yawNoise, 0, 0.1, 0.002, (v) => (oc.yawNoise = v), { factor: 100, unit: '%', digits: 1 }),
          U.slider('Skalierung (systematisch)', oc.sysScale, 0.95, 1.05, 0.001, (v) => (oc.sysScale = v), { factor: 100, unit: '%', digits: 1, title: 'z. B. falscher Radradius' }),
          U.slider('Gierdrift (systematisch)', oc.sysYaw, -0.05, 0.05, 0.001, (v) => (oc.sysYaw = v), { factor: FD.R2D, unit: '°/m', digits: 2 }),
          U.chk('Gierwinkel aus IMU (olixSense X1 Pro)', oc.imu, (v) => (oc.imu = v)),
          h(
            'div',
            { class: 'row' },
            U.btn('Odometrie = wahre Pose', () => L.resetOdom(S.base), 'small'),
            U.btn('UMBmark ⟲', () => umbmark(1), 'small', 'Quadrat 3 m × 3 m gegen den Uhrzeigersinn, gesteuert nur mit Odometrie'),
            U.btn('UMBmark ⟳', () => umbmark(-1), 'small', 'Quadrat im Uhrzeigersinn')
          ),
          locEls.umb = h('div', { class: 'hint' }),
          U.hint('UMBmark (Borenstein): Der Roboter fährt ein Quadrat und regelt dabei nur auf die Odometrie. Die Abweichung zwischen Start- und Endpunkt (wahre Pose) zeigt systematische Fehler – im und gegen den Uhrzeigersinn unterschiedlich.')
        )
      );
      function kidnap() {
        const [x0, y0, x1, y1] = W.bounds;
        for (let k = 0; k < 200; k++) {
          const b = { x: x0 + Math.random() * (x1 - x0), y: y0 + Math.random() * (y1 - y0), th: (Math.random() * 2 - 1) * Math.PI };
          if (W.dist(b.x, b.y, 'dNav') > 0.6 && !S.baseCollision(b)) {
            FD.nav.cancel();
            S.teleport(b);
            FD.toast('Roboter versetzt – findet AMCL die neue Pose? (Tipp: Zufallsinjektion > 0)', 'warn');
            return;
          }
        }
      }
      function umbmark(dir) {
        const S = FD.sim;
        const o = S.odom;
        const a = 3;
        const pts = [
          [a, 0],
          [a, dir * a],
          [0, dir * a],
          [0, 0],
        ];
        const c = Math.cos(o.th),
          s = Math.sin(o.th);
        let th = o.th;
        const goals = pts.map(([u, v], i) => {
          th = o.th + (dir * Math.PI * (i + 1)) / 2;
          return { x: o.x + c * u - s * v, y: o.y + s * u + c * v, th: FD.wrapPi(i === 3 ? o.th : th), name: 'UMBmark ' + (i + 1) };
        });
        const start = Object.assign({}, S.base);
        const prevSrc = FD.nav.src,
          prevHeading = FD.nav.cfg.heading;
        FD.nav.src = 'odom';
        FD.nav.cfg.heading = 'goal';
        FD.nav.goSeq(goals, false);
        const done = () => {
          if (FD.nav.queue.length || FD.nav.active()) return setTimeout(done, 300);
          FD.nav.src = prevSrc;
          FD.nav.cfg.heading = prevHeading;
          const e = Math.hypot(S.base.x - start.x, S.base.y - start.y);
          locEls.umb.innerHTML = `UMBmark ${dir > 0 ? '⟲' : '⟳'}: Endfehler (wahr) <b>${(e * 1000).toFixed(0)} mm</b>, Δθ ${FD.fmt(FD.wrapPi(S.base.th - start.th) * FD.R2D, 1)}°`;
        };
        setTimeout(done, 1000);
        if (!FD.nav.active()) FD.toast('UMBmark konnte nicht starten (Platz für 3 × 3 m nötig)', 'warn');
      }
    },
    update() {
      const L = FD.loc,
        S = FD.sim;
      const e = L.est;
      if (!e) return;
      locEls.info.innerHTML = `<b>Schätzung</b><span class="mono">${e.x.toFixed(3)} ${e.y.toFixed(3)} m · ${(e.th * FD.R2D).toFixed(1)}°</span><b>Fehler</b><span class="mono">${(Math.hypot(e.x - S.base.x, e.y - S.base.y) * 1000).toFixed(0)} mm · ${(FD.wrapPi(e.th - S.base.th) * FD.R2D).toFixed(1)}°</span><b>Streuung σ</b><span class="mono">${(e.sx * 1000).toFixed(0)} / ${(e.sy * 1000).toFixed(0)} mm · ${(e.sth * FD.R2D).toFixed(1)}°</span><b>N_eff</b><span class="mono">${L.neff.toFixed(0)} / ${L.p.length} · ${L.updates} Updates</span>`;
    },
  });

  // ------------------------------------------------------------------
  // Kartierung und Sensoren
  // ------------------------------------------------------------------
  let mapEls = {};
  U.register('nav-map', {
    group: 'nav',
    title: 'Karte & Sensoren',
    build(pane) {
      const M = FD.mapping,
        S = FD.sim,
        sc = S.scan;
      mapEls.info = h('div', { class: 'kv' });
      pane.append(
        U.card(
          'Kartenanzeige (Boden)',
          U.seg(
            [
              ['off', 'aus'],
              ['static', 'Belegung'],
              ['cost', 'Kostenkarte'],
              ['slam', 'Kartierung'],
            ],
            FD.view.mapMode,
            (v) => FD.view.setMapMode(v)
          ),
          U.hint('<b>Belegung</b>: schwarz = für den Lidar sichtbar (Scan-Ebene 0,19 m), grau = nur für die Planung (z. B. Tischplatten). <b>Kostenkarte</b>: rot = gesperrt (r_innen), orange = Kostenzone.')
        ),
        U.card(
          'Kartierung (Occupancy Grid, Log-Odds)',
          U.chk('Kartierung aktiv', M.on, (v) => {
            M.on = v;
            if (v) FD.view.setMapMode('slam');
          }),
          h('div', { class: 'subhead' }, 'Pose für die Kartierung'),
          srcSeg(M.src, (v) => (M.src = v)),
          U.slider('l_occ', M.lOcc, 0.1, 2, 0.05, (v) => (M.lOcc = v)),
          U.slider('l_free', M.lFree, -2, -0.05, 0.05, (v) => (M.lFree = v)),
          h('div', { class: 'row' }, U.btn('Karte löschen', () => M.clear(), 'small'), U.btn('⬇ PGM', () => FD.download('karte_' + W.scenario + '.pgm', M.exportPGM(), 'image/x-portable-graymap'), 'small', 'Karte im ROS-map_server-Format (Auflösung 0,05 m)')),
          U.hint('Inverses Sensormodell: Zellen entlang des Strahls frei (l_free), Endpunkt belegt (l_occ). Mit Pose aus der Odometrie verzerrt sich die Karte mit der Drift – Motivation für SLAM.')
        ),
        U.card(
          'Lidar (2 × SICK nanoScan3)',
          U.slider('Winkelauflösung', sc.res, 0.25, 3, 0.25, (v) => (sc.res = v), { unit: '°' }),
          U.slider('Rauschen σ', sc.noise, 0, 0.1, 0.002, (v) => (sc.noise = v), { factor: 1000, unit: 'mm', digits: 0 }),
          U.slider('Scanrate', sc.hz, 2, 30, 1, (v) => (sc.hz = v), { unit: 'Hz', digits: 0 }),
          mapEls.info,
          U.hint('Montage vorne links und hinten rechts (diagonal), je 275° Öffnungswinkel → 360° Rundumsicht. Die Scan-Ebene liegt in 0,19 m Höhe: Tischplatten sind unsichtbar, nur die Tischbeine erscheinen im Scan.')
        ),
        U.card(
          'Sicherheitsfelder',
          U.chk('Schutz- und Warnfeld aktiv', S.safety.enabled, (v) => (S.safety.enabled = v)),
          U.hint('Schutzfeld = 6 cm + Bremsweg v²/(2·a<sub>max</sub>) → Stopp. Warnfeld = Schutzfeld + 0,3 m + 0,8 s·v → Geschwindigkeit wird verringert. v ist die Soll-Geschwindigkeit des Fahrbefehls (die Feldsätze im nanoScan3 schalten nach der Ist-Geschwindigkeit – in Software ergäbe das einen zittrigen Regelkreis über die Odometrie). Die erlaubte Geschwindigkeit folgt Rampen (Bremsen 1 m/s², Anfahren 0,5 m/s²), am Schutzfeldrand höchstens √(2·a·(d − p)); das Schutzfeld gibt erst 2 cm weiter wieder frei. Am realen TMR (Schatten/Zwilling) rechnet twin_node dasselbe aus den echten Scans – für Browser und Gamepad; einblendbar unter „SLAM &amp; Zwilling“ → Anzeige.')
        )
      );
    },
    update() {
      const S = FD.sim;
      const n = S.scan.beams.length,
        hits = S.scan.beams.filter((b) => b.hit).length;
      mapEls.info.innerHTML = `<b>Strahlen</b><span class="mono">${n} (${hits} Treffer)</span><b>min. Abstand</b><span class="mono">${Number.isFinite(S.safety.minDist) ? (S.safety.minDist * 1000).toFixed(0) + ' mm' : '–'}</span>`;
    },
  });
})();
