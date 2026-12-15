/* MobileFR3DuoSim – Reiter „Mobile Manipulation“: Missionen, Basisplatzierung (Erreichbarkeitskarte), Ganzkörperbewegung */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const C = FD.config;
  const W = FD.world,
    M4 = FD.M4,
    K = FD.kin;

  function objSelect() {
    const el = h('select');
    const fill = () => {
      const v = el.value;
      el.innerHTML = '';
      for (const o of W.objects) el.appendChild(h('option', { value: o.id }, o.name + (FD.sim.twoArm(o) ? ' (zweiarmig, ' + o.mass.toFixed(1).replace('.', ',') + ' kg)' : '')));
      if (v && W.objects.some((o) => String(o.id) === v)) el.value = v;
    };
    fill();
    FD.on('world', fill);
    return el;
  }
  function surfSelect() {
    const el = h('select');
    const fill = () => {
      el.innerHTML = '';
      for (const s of W.surfaces) el.appendChild(h('option', { value: s.name }, s.name));
    };
    fill();
    FD.on('world', fill);
    return el;
  }

  // ------------------------------------------------------------------
  // Missionen
  // ------------------------------------------------------------------
  let stepsEl, taskStatus;
  U.register('mm-task', {
    group: 'mm',
    title: 'Missionen',
    build(pane) {
      const oSel = objSelect(),
        sSel = surfSelect();
      const arm = U.sel(
        [
          ['auto', 'Arm automatisch'],
          ['L', 'linker Arm'],
          ['R', 'rechter Arm'],
        ],
        'auto',
        () => {}
      );
      const srcSel = U.sel(
        [
          ['amcl', 'Navigation mit AMCL'],
          ['truth', 'Navigation mit Ground Truth'],
          ['odom', 'Navigation mit Odometrie'],
        ],
        FD.nav.src,
        (v) => (FD.nav.src = v)
      );
      FD.on('world', () => {
        const b = W.surfaces.find((s) => /Tisch B|Packtisch/.test(s.name));
        if (b) sSel.value = b.name;
      });
      setTimeout(() => {
        const b = W.surfaces.find((s) => /Tisch B|Packtisch/.test(s.name));
        if (b) sSel.value = b.name;
      }, 0);
      stepsEl = h('ol', { class: 'steps' });
      taskStatus = h('div', { class: 'status' }, 'Keine Mission aktiv');
      pane.append(
        U.card(
          'Holen und Ablegen',
          U.field('Objekt', oSel),
          U.field('Ablage', sSel),
          h('div', { class: 'row' }, arm, srcSel),
          h(
            'div',
            { class: 'row' },
            U.btn('▶ Mission starten', () => {
              if (FD.sim.reflex) FD.sim.errorRecovery();
              FD.missions.fetch(+oSel.value, sSel.value, arm.value);
            }, 'small primary'),
            U.btn('■ Abbrechen', () => FD.task.stop(), 'small'),
            U.btn('⚡ Laden', () => FD.missions.charge(), 'small', 'Arme einziehen, Spine absenken, andocken'),
            U.btn('Objekte zurücksetzen', () => FD.sim.resetObjects(), 'small')
          ),
          U.hint(
            'Tablett und Kiste haben zwei Griffe und werden automatisch mit beiden Armen gegriffen; die Kiste (4 kg) übersteigt die Nutzlast eines FR3 (3 kg abzüglich 0,9 kg Greifer) und ist nur zweiarmig zu heben (2 kg je Arm). Die Basispose wird aus Kandidaten vor der objektnächsten Kante gewählt (IK erfolgreich, kollisionsfrei, beste Manipulierbarkeit; zweiarmig: Griffe links/rechts, Platz zum Drehen).'
          )
        ),
        U.card('Schrittkette', taskStatus, stepsEl)
      );
      FD.on('task', renderSteps);
    },
    update() {
      const T = FD.task;
      taskStatus.className = 'status ' + (T.running ? 'running' : /Fehler/.test(T.status) ? 'error' : '');
      taskStatus.textContent = T.name ? T.name + ' – ' + (T.running ? 'läuft' : T.status) : 'Keine Mission aktiv';
    },
  });
  function renderSteps() {
    if (!stepsEl) return;
    stepsEl.innerHTML = '';
    const ic = { offen: '○', läuft: '▶', erledigt: '✓', Fehler: '✗', abgebrochen: '■' };
    let phase = null;
    for (const st of FD.task.steps) {
      if (st.phase && st.phase !== phase) {
        phase = st.phase;
        stepsEl.appendChild(h('li', { class: 'step-phase' }, phase));
      }
      const typ = { nav: 'NAV', spine: 'SPINE', ptp: 'PTP', lin: 'LIN', grip: 'GRIP', dock: 'DOCK', fn: 'FN', wait: 'WAIT' }[st.t] || st.t;
      stepsEl.appendChild(h('li', { class: 'step ' + st.state.replace('ä', 'ae') }, h('span', { class: 'sic' }, ic[st.state] || '○'), h('span', { class: 'badge' }, typ + (st.side && st.side !== 'LR' ? ' ' + st.side : '')), ' ', st.label));
    }
  }

  // ------------------------------------------------------------------
  // Use Case: Würfel sortieren und einlagern
  // ------------------------------------------------------------------
  const SLOT_NAMES = ['Regal 1 · Platz 1', 'Regal 1 · Platz 2', 'Regal 2 · Platz 1', 'Regal 2 · Platz 2'];
  const hex = (c) => '#' + c.toString(16).padStart(6, '0');
  let sortEls = {};
  /** Zuordnung geändert: speichern, Kistenkennung und Regalmarkierungen neu zeichnen */
  function sortChanged() {
    W.saveSort();
    if (FD.view.refreshSort) FD.view.refreshSort();
    renderSortInfo();
  }
  function renderSortInfo() {
    if (!sortEls.code) return;
    sortEls.code.innerHTML = '';
    for (const k of ['A', 'B']) {
      const code = W.sortCode(k);
      sortEls.code.appendChild(
        h(
          'div',
          { class: 'sort-code' },
          h('b', null, 'Kiste ' + k),
          h('span', { class: 'sort-swatches' }, code.length ? code.map((c) => h('i', { style: { background: hex(c[1]) }, title: c[0] })) : h('em', null, 'keine Farbe')),
          h('span', null, '→ ' + W.sort.slot[k])
        )
      );
    }
    const err = FD.missions.sortCheck();
    sortEls.err.textContent = err || '';
    sortEls.err.style.display = err ? '' : 'none';
  }
  /** Szenario (neu) laden – z. B. nach Änderung der Würfelzahl oder Mischen */
  function sortReload() {
    FD.task.stop();
    FD.sim.loadScenario('sortieren');
    if (FD.view.viewName !== 'folgen') FD.view.setView('iso');
  }
  U.register('mm-sort', {
    group: 'mm',
    title: 'Sortieren',
    build(pane) {
      const S = FD.sim;
      const rows = W.SORT_COLORS.map(([name, col]) =>
        h(
          'div',
          { class: 'row sort-row' },
          h('span', { class: 'sort-cube', style: { background: hex(col) } }),
          h('span', { class: 'sort-name' }, name),
          (sortEls['seg_' + name] = U.seg(
            [
              ['A', 'Kiste A'],
              ['B', 'Kiste B'],
            ],
            W.sort.assign[name],
            (v) => {
              W.sort.assign[name] = v;
              sortChanged();
            }
          ))
        )
      );
      const slotSel = (k) => {
        const el = U.sel(
          SLOT_NAMES.map((n) => [n, n]),
          W.sort.slot[k],
          (v) => {
            W.sort.slot[k] = v;
            sortChanged();
          }
        );
        sortEls['slot' + k] = el;
        return el;
      };
      sortEls.code = h('div', { class: 'sort-codes' });
      sortEls.err = h('div', { class: 'status error' });
      sortEls.status = h('div', { class: 'status' }, '–');
      sortEls.phases = h('ol', { class: 'steps' });
      const perSeg = U.seg(
        [
          [1, '1 je Farbe (4)'],
          [2, '2 je Farbe (8)'],
        ],
        W.sort.perColor,
        (v) => {
          W.sort.perColor = v;
          W.saveSort();
          sortReload();
        }
      );
      pane.append(
        U.card(
          'Würfel sortieren & einlagern',
          U.hint(
            'Farbige Würfel liegen gemischt auf dem Sortiertisch. Der Roboter legt sie einzeln in die Kiste mit passender <b>Farbkennung</b> (farbige Bänder am Kistenrand), – dabei steht die Basis still am Sortierplatz. Danach hebt er jede Kiste <b>zweiarmig an den seitlichen Griffen</b> an, fährt um die Hindernisse herum zum Regal (Regal 1 links, Regal 2 hinter dem Roboter) und stellt sie auf den Platz, der mit derselben Kennung markiert ist.'
          ),
          h(
            'div',
            { class: 'row' },
            U.btn('Szenario laden', sortReload, 'small', 'Szenario „Sortieren & Einlagern“ laden (Würfel und Kisten auf Ausgangslage)'),
            U.btn('🔀 Neu mischen', () => {
              W.sort.seed = 1 + Math.floor(Math.random() * 1e6);
              W.saveSort();
              sortReload();
            }, 'small', 'Würfel zufällig auf dem Tisch anordnen'),
            U.btn('Feste Anordnung', () => {
              W.sort.seed = 0;
              W.saveSort();
              sortReload();
            }, 'small')
          ),
          U.field('Würfel', perSeg)
        ),
        U.card('Farbkennung der Kisten', ...rows, sortEls.code),
        U.card(
          'Regalplätze',
          U.field('Kiste A →', slotSel('A')),
          U.field('Kiste B →', slotSel('B')),
          U.hint('Der zugeordnete Platz wird im Regal mit der Farbkennung der Kiste markiert (Klebeband-Rahmen auf dem Boden, Kennschild an der Vorderkante); freie Plätze sind weiß.')
        ),
        U.card(
          'Ablauf',
          sortEls.err,
          h(
            'div',
            { class: 'row' },
            U.btn('▶ Sortieren starten', () => {
              if (S.reflex) S.errorRecovery();
              if (W.scenario !== 'sortieren') sortReload();
              FD.missions.sort();
            }, 'small primary'),
            U.btn('■ Abbrechen', () => FD.task.stop(), 'small'),
            U.btn('Zurücksetzen', () => {
              FD.task.stop();
              S.reset();
            }, 'small', 'Roboter auf Start, Würfel und Kisten auf Ausgangslage')
          ),
          sortEls.status,
          sortEls.phases,
          U.hint('Die einzelnen Schritte (NAV, SPINE, PTP, LIN, GRIP) zeigt die Schrittkette im Reiter „Missionen“. Beim Sortieren legt erst der linke Arm alle Würfel in Kiste A, dann der rechte alle in Kiste B – ohne Zwischenparken; der freie Arm parkt außen; IK-Lösungen werden nur akzeptiert, wenn PTP-Weg, Absenken und Rückzug kollisionsfrei sind.')
        )
      );
      FD.on('world', () => {
        for (const [name] of W.SORT_COLORS) sortEls['seg_' + name].set(W.sort.assign[name]);
        sortEls.slotA.value = W.sort.slot.A;
        sortEls.slotB.value = W.sort.slot.B;
        perSeg.set(W.sort.perColor);
        renderSortInfo();
      });
      FD.on('task', renderSortPhases);
      renderSortInfo();
    },
    update() {
      const T = FD.task;
      if (!sortEls.status) return;
      const mine = T.name === 'Würfel sortieren & einlagern';
      const inBox = W.objects.filter((o) => o.tag && o.inBox && o.inBox.box === W.sortBoxFor(o)).length;
      const cubes = W.objects.filter((o) => o.tag).length;
      const t = mine && FD.sim.sortT0 != null ? FD.sim.t - FD.sim.sortT0 : 0;
      sortEls.status.className = 'status ' + (mine && T.running ? 'running' : mine && /Fehler/.test(T.status) ? 'error' : '');
      sortEls.status.textContent =
        (mine ? (T.running ? 'läuft' : T.status) + ' · ' + Math.floor(t / 60) + ':' + String(Math.floor(t % 60)).padStart(2, '0') + ' min · ' : '') +
        inBox + '/' + cubes + ' Würfel einsortiert';
    },
  });
  /** Fortschritt je Phase (Würfel bzw. Kiste) */
  function renderSortPhases() {
    if (!sortEls.phases) return;
    sortEls.phases.innerHTML = '';
    const T = FD.task;
    if (T.name !== 'Würfel sortieren & einlagern') return;
    const ic = { offen: '○', läuft: '▶', erledigt: '✓', Fehler: '✗', abgebrochen: '■' };
    const phases = [];
    for (const st of T.steps) {
      let p = phases[phases.length - 1];
      if (!p || p.name !== st.phase) phases.push((p = { name: st.phase, states: [] }));
      p.states.push(st.state);
    }
    for (const p of phases) {
      const st = p.states.find((s) => s === 'Fehler' || s === 'abgebrochen') || (p.states.includes('läuft') ? 'läuft' : p.states.every((s) => s === 'erledigt') ? 'erledigt' : 'offen');
      sortEls.phases.appendChild(h('li', { class: 'step ' + st.replace('ä', 'ae') }, h('span', { class: 'sic' }, ic[st]), ' ', p.name));
    }
  }

  // ------------------------------------------------------------------
  // Basisplatzierung (inverse Erreichbarkeit)
  // ------------------------------------------------------------------
  let reach = null,
    reachInfo;
  U.register('mm-reach', {
    group: 'mm',
    title: 'Basisplatzierung',
    build(pane) {
      const oSel = objSelect();
      const cfg = { side: 'L', step: 0.1, radius: 1.3 };
      reachInfo = h('div', { class: 'kv' });
      const compute = () => {
        const o = W.objects.find((x) => x.id === +oSel.value);
        if (!o) return;
        const p = M4.pos(o.T);
        reach = FD.grasp.reachMap(p, cfg.side, { step: cfg.step, radius: cfg.radius });
        FD.view.showReach(reach);
        const ok = reach.cells.filter((c) => c.w > 0);
        const best = ok.sort((a, b) => b.w - a.w)[0];
        reach.best = best;
        reachInfo.innerHTML = `<b>Kandidaten</b><span class="mono">${reach.cells.length}</span><b>erreichbar</b><span class="mono">${ok.length} (${((100 * ok.length) / reach.cells.length).toFixed(0)} %)</span><b>Kollision Basis</b><span class="mono">${reach.cells.filter((c) => c.coll).length}</span><b>Spine-Hub</b><span class="mono">${(reach.s * 1000).toFixed(0)} mm</span><b>Rechenzeit</b><span class="mono">${reach.ms.toFixed(0)} ms</span>${best ? `<b>beste Pose</b><span class="mono">(${best.x.toFixed(2)}, ${best.y.toFixed(2)}, ${(best.th * FD.R2D).toFixed(0)}°) w = ${best.w.toFixed(4)}</span>` : ''}`;
        if (FD.view.viewName !== 'oben') FD.view.setView('iso');
      };
      pane.append(
        U.card(
          'Erreichbarkeitskarte',
          U.field('Objekt', oSel),
          h(
            'div',
            { class: 'row' },
            U.seg(
              [
                ['L', 'linker Arm'],
                ['R', 'rechter Arm'],
              ],
              cfg.side,
              (v) => (cfg.side = v)
            )
          ),
          U.slider('Raster', cfg.step, 0.05, 0.25, 0.05, (v) => (cfg.step = v), { unit: 'm' }),
          U.slider('Radius', cfg.radius, 0.6, 2, 0.1, (v) => (cfg.radius = v), { unit: 'm' }),
          h(
            'div',
            { class: 'row' },
            U.btn('Berechnen', compute, 'small primary'),
            U.btn('Beste Pose anfahren', () => reach && reach.best && FD.nav.go({ x: reach.best.x, y: reach.best.y, th: reach.best.th, name: 'beste Basispose' }), 'small'),
            U.btn('Ausblenden', () => {
              reach = null;
              FD.view.showReach(null);
            }, 'small')
          ),
          reachInfo,
          U.hint('Für jede Rasterposition der Basis (TMR blickt zum Objekt, um den Schulterversatz gedreht) wird die IK für eine senkrechte Greifpose gelöst. <span style="color:#2f9e44">grün</span> = gute Manipulierbarkeit, <span style="color:#e8590c">orange</span> = gerade erreichbar, <span style="color:#c92a2a">rot</span> = nicht erreichbar, grau = Basis kollidiert bzw. zu nah an Hindernissen für die Navigation.')
        )
      );
    },
    leave() {},
  });

  // ------------------------------------------------------------------
  // Ganzkörperbewegung: TCP folgt verschiebbarem Zielmarker
  // ------------------------------------------------------------------
  let wbEls = {},
    wbOn = false;
  const wb = { mode: 'whole', w: { base: 1, rot: 0.2, spine: 1 } };
  U.register('mm-wb', {
    group: 'mm',
    title: 'Ganzkörper',
    build(pane) {
      wbEls.info = h('div', { class: 'kv' });
      const startBtn = U.btn('Zielmarker einblenden', () => toggle(), 'small primary');
      const toggle = () => {
        wbOn = !wbOn;
        startBtn.classList.toggle('on', wbOn);
        startBtn.textContent = wbOn ? 'Zielmarker ausblenden' : 'Zielmarker einblenden';
        if (wbOn) FD.view.showTarget(FD.sim.frames[U.activeArm][9], (T) => (wb.target = T));
        else {
          FD.view.showTarget(null);
          wb.target = null;
          FD.sim.setBaseCmd(0, 0, 0, 'manual');
        }
      };
      wb.toggle = toggle;
      const seg = U.seg(
        [
          ['L', 'Links'],
          ['R', 'Rechts'],
        ],
        U.activeArm,
        (v) => {
          U.setActiveArm(v);
          if (wbOn) FD.view.showTarget(FD.sim.frames[v][9], (T) => (wb.target = T));
        }
      );
      pane.append(
        U.card(
          'TCP folgt dem Zielmarker',
          seg,
          U.seg(
            [
              ['arm', 'nur Arm (7)'],
              ['spine', 'Arm + Spine (8)'],
              ['whole', 'Ganzkörper (11)'],
            ],
            wb.mode,
            (v) => (wb.mode = v)
          ),
          h('div', { class: 'row' }, startBtn, U.btn('Drehen', () => FD.view.setTargetMode('rotate'), 'small'), U.btn('Schieben', () => FD.view.setTargetMode('translate'), 'small')),
          U.slider('Gewicht Basis x/y', wb.w.base, 0.05, 5, 0.05, (v) => (wb.w.base = v), { digits: 2 }),
          U.slider('Gewicht Basis θ', wb.w.rot, 0.0, 2, 0.05, (v) => (wb.w.rot = v), { digits: 2 }),
          U.slider('Gewicht Spine', wb.w.spine, 0.05, 5, 0.05, (v) => (wb.w.spine = v), { digits: 2 }),
          wbEls.info,
          U.hint('Gewichtete, gedämpfte Pseudoinverse über q<sub>1…7</sub>, Hub, x, y, θ: große Gewichte = Variable bewegt sich bevorzugt. Den Marker weit vom Roboter wegziehen – im Modus „nur Arm“ bleibt der TCP an der Arbeitsraumgrenze stehen, im Ganzkörpermodus fährt die Basis nach.')
        )
      );
    },
    leave() {
      if (wbOn) wb.toggle();
    },
    update() {
      const S = FD.sim;
      if (!wbOn) return;
      const T = S.frames[U.activeArm][9];
      const e = wb.target ? FD.V3.dist(M4.pos(T), M4.pos(wb.target)) : 0;
      wbEls.info.innerHTML = `<b>Abstand TCP–Ziel</b><span class="mono">${(e * 1000).toFixed(0)} mm</span><b>w</b><span class="mono">${(S.manip ? S.manip[U.activeArm] : 0).toFixed(4)}</span><b>Hub</b><span class="mono">${(S.spine.s * 1000).toFixed(0)} mm</span>`;
    },
  });
  // Regelschleife der Ganzkörperbewegung (je Bild)
  FD.on('frame', () => {
    if (!wbOn || !wb.target || FD.sim.paused) return;
    const S = FD.sim;
    const side = U.activeArm;
    const r = K.ik({ side, target: wb.target, q: S.arm[side].qc, s: S.spine.cmd, base: S.base, mode: wb.mode, iters: 6, w: wb.w, rest: FD.poses.get('home', side) });
    // Schrittweite begrenzen (sonst springt der Arm)
    const q = S.arm[side].qc.map((v, i) => v + FD.clamp(r.q[i] - v, -0.03, 0.03));
    S.setArmCmd(side, q);
    if (wb.mode !== 'arm') S.setSpine(r.s);
    if (wb.mode === 'whole') {
      const b = S.base,
        dx = r.base.x - b.x,
        dy = r.base.y - b.y,
        dth = FD.wrapPi(r.base.th - b.th);
      const c = Math.cos(b.th),
        s = Math.sin(b.th);
      S.setBaseCmd(4 * (c * dx + s * dy), 4 * (-s * dx + c * dy), 4 * dth, 'manual');
    }
  });
})();
