/* MobileFR3DuoSim – Reiter „Gello“: Franka GELLO Duo über Simulink (Co-Simulation) bzw. OpenRB-150 (USB)
 * auslesen, darstellen und den Mobile FR3 Duo (fast) synchron mitbewegen */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const C = FD.config;
  const G = FD.gello;
  const deg = (r) => (r == null ? '–' : (r * FD.R2D).toFixed(1));

  // ------------------------------------------------------------------
  // Verbindung & Anzeige
  // ------------------------------------------------------------------
  const live = {};
  U.register('gello-live', {
    group: 'gello',
    title: 'Verbindung & Anzeige',
    build(pane) {
      // Quelle
      live.src = U.seg(
        [
          ['off', 'Aus'],
          ['demo', 'Demo', 'Simulierter GELLO Duo im Browser – dieselbe Bewegung wie die Variante „Simulation“ des Simulink-Modells'],
          ['ws', 'Simulink Co-Sim', 'Simulink (gello_cosim) → UDP → tools/gello-bridge.js → WebSocket'],
          ['serial', 'USB (OpenRB-150)', 'Mit Simulink programmierte OpenRB-150 über USB (Web Serial, Chrome/Edge)'],
        ],
        G.source,
        (v) => G.setSource(v).then(() => showSrc())
      );
      const wsUrl = h('input', { type: 'text', value: G.opt.wsUrl, class: 'mono', style: { width: '170px' } });
      wsUrl.addEventListener('change', () => {
        G.opt.wsUrl = wsUrl.value.trim();
        G.save();
      });
      live.wsRow = U.row(U.field('Bridge', wsUrl), U.btn('Verbinden', () => G.setSource('ws').then(showSrc), 'small primary'));
      live.serRow = U.row(
        U.btn('Controller verbinden …', () => G.addSerial(false), 'small primary', 'Port eines OpenRB-150 auswählen (für den zweiten Arm erneut klicken)'),
        U.btn('Bekannte verbinden', () => G.addSerial(true), 'small', 'Bereits freigegebene Ports ohne Auswahldialog öffnen'),
        U.btn('Trennen', () => G.disconnect(), 'small')
      );
      live.status = h('div', { class: 'hint gello-status' });
      // Zustand der Arme
      live.armTbl = h('table', { class: 'tbl gello-tbl' });
      // Gelenkwinkel
      live.qTbl = h('table', { class: 'tbl gello-tbl' });
      live.err = h('div', { class: 'kv' });
      // Anzeige & Kopplung
      const opt = (k, label, title, fn) =>
        h(
          'div',
          null,
          U.chk(label, G.opt[k], (v) => {
            G.opt[k] = v;
            G.save();
            fn && fn(v);
          }, title)
        );
      live.recBtn = U.btn('⏺ Aufzeichnen', () => {
        if (G.rec) {
          const n = G.stopRec();
          live.recBtn.classList.remove('on');
          FD.toast(n ? n + ' Zeilen gespeichert' : 'Keine Daten aufgezeichnet', n ? 'ok' : 'warn');
        } else {
          G.startRec();
          live.recBtn.classList.add('on');
        }
      }, 'small rec', 'GELLO- und FR3-Gelenkwinkel mit 25 Hz aufzeichnen – erneut klicken speichert CSV');
      pane.append(
        U.card('Datenquelle', live.src, live.wsRow, live.serRow, live.status),
        U.card('GELLO-Arme', live.armTbl),
        U.card('Gelenkwinkel GELLO → FR3 Duo [°]', live.qTbl, live.err),
        U.card(
          'Anzeige & Kopplung',
          opt('follow', 'Mobile FR3 Duo folgt dem GELLO', 'Gelenkwinkel 1:1 als Sollwerte (wie franka_gello_state_publisher), Griff → Öffnungsweite des Greifers', (v) => !v && C.arms.forEach((s) => (G.arms[s].cmd = ''))),
          opt('showGello', 'GELLO Duo anzeigen'),
          opt('showRobot', 'Mobile FR3 Duo anzeigen'),
          opt('ghost', 'GELLO-Sollwerte als Geist am FR3', 'Türkiser Geister-Arm in Robotergröße: so steht der GELLO gerade – der FR3 folgt mit seinen Geschwindigkeitsgrenzen', (v) => !v && clearGhosts()),
          opt('swap', 'Arme tauschen (links ↔ rechts)', 'Falls die Controller beim Programmieren vertauscht wurden'),
          U.row(U.btn('Ansicht GELLO + FR3', () => FD.view.setView('gello'), 'small'), U.btn('Ruhepose', () => restPose(), 'small', 'FR3 Duo in die Ruhepose des GELLO fahren (Kopplung vorher aus)'), live.recBtn),
          U.hint('Der GELLO Duo ist kinematisch gleich aufgebaut wie der FR3 Duo, nur verkleinert (Darstellung 1 : 2, Annahme). Seine Gelenkwinkel gehen unverändert als Sollwerte an den Roboter; der FR3 folgt mit seinen Geschwindigkeitsgrenzen und der Kollisionsüberwachung – daher <i>fast</i> synchron. Fehlen neue Telegramme länger als 0,3 s, hält der Arm.')
        )
      );
      showSrc();
    },
    enter() {
      // beim Öffnen des Reiters Roboter und GELLO-Pult gemeinsam zeigen (nach dem Start erst, wenn die Szene steht)
      setTimeout(() => FD.view.setView('gello'), 0);
    },
    leave() {
      clearGhosts();
    },
    update() {
      updateLive();
    },
  });
  function showSrc() {
    if (!live.src) return;
    live.src.set(G.source);
    live.wsRow.style.display = G.source === 'ws' ? '' : 'none';
    live.serRow.style.display = G.source === 'serial' ? '' : 'none';
  }
  FD.on('gelloSource', showSrc);
  function clearGhosts() {
    FD.view.setGhost('L', null);
    FD.view.setGhost('R', null);
  }
  function restPose() {
    for (const s of C.arms) FD.sim.setArmCmd(s, G.P.qcal[s]);
  }

  function updateLive() {
    live.status.textContent = G.status + (G.stats.bad ? ` · ${G.stats.bad} fehlerhafte Telegramme verworfen` : '');
    const t = performance.now() / 1000;
    const head = h('tr', null, ['', 'Status', 'Rate', 'Servos', 'Alter', 'FR3'].map((x) => h('th', null, x)));
    const rows = C.arms.map((s) => {
      const A = G.arms[s];
      const fresh = G.fresh(s);
      const st = !A.frames ? ['–', ''] : !fresh ? ['keine Daten', 'warn'] : !A.valid ? ['wartet', 'warn'] : A.nOk < 8 ? ['Servo fehlt', 'warn'] : [A.sim ? 'Simulation' : 'Hardware', 'ok'];
      return h(
        'tr',
        null,
        h('td', null, s === 'L' ? 'links' : 'rechts'),
        h('td', null, h('span', { class: 'pill ' + st[1] }, st[0])),
        h('td', { class: 'num nowrap' }, A.frames ? A.rate.toFixed(0) + ' Hz' : '–'),
        h('td', { class: 'num', title: A.frames ? `Baudrate ${G.BAUDS[A.baud] || '?'} · ${A.lost} Telegramme verloren` : '' }, A.frames ? A.nOk + '/8' : '–'),
        h('td', { class: 'num nowrap' }, A.frames ? Math.min(9999, Math.round((t - A.t) * 1000)) + ' ms' : '–'),
        h('td', null, A.cmd || '–')
      );
    });
    live.armTbl.replaceChildren(head, ...rows);
    // Gelenkwinkel
    const S = FD.sim;
    const qh = h('tr', null, ['', 'GELLO L', 'FR3 L', 'GELLO R', 'FR3 R'].map((x) => h('th', { class: 'num' }, x)));
    const qr = [];
    for (let i = 0; i < 7; i++)
      qr.push(h('tr', null, h('td', null, 'q' + (i + 1)), ...C.arms.flatMap((s) => [h('td', { class: 'num gello-g' }, deg(G.arms[s].q && G.arms[s].q[i])), h('td', { class: 'num' }, deg(S.arm[s].q[i]))])));
    qr.push(
      h(
        'tr',
        null,
        h('td', null, 'Griff'),
        ...C.arms.flatMap((s) => [h('td', { class: 'num gello-g' }, G.arms[s].q ? Math.round(G.arms[s].grip * 100) + ' %' : '–'), h('td', { class: 'num' }, Math.round(S.arm[s].grip * 1000) + ' mm')])
      )
    );
    live.qTbl.replaceChildren(qh, ...qr);
    const e = C.arms.map((s) => G.followError(s));
    live.err.innerHTML = `<b>max. Folgefehler</b><span class="mono">links ${deg(e[0])}° · rechts ${deg(e[1])}°</span>` + (G.rec ? `<b>Aufnahme</b><span class="mono">${G.rec.rows.length} Zeilen</span>` : '');
    // Geist: GELLO-Sollwerte in Robotergröße
    if (G.opt.ghost) for (const s of C.arms) FD.view.setGhost(s, G.arms[s].q && G.fresh(s) ? G.arms[s].q : null);
  }

  // ------------------------------------------------------------------
  // Simulink & Kalibrierung
  // ------------------------------------------------------------------
  const cal = {};
  U.register('gello-sim', {
    group: 'gello',
    title: 'Simulink & Kalibrierung',
    build(pane) {
      const code = (t) => h('code', { class: 'mono' }, t);
      const step = (n, title, ...c) => h('div', { class: 'gello-step' }, h('b', null, n + ' ' + title), ...c);
      pane.append(
        U.card(
          'Ablauf',
          step('①', 'Co-Simulation ohne Controller', U.hint('Eingabeaufforderung im Ordner der Web-App: <code>node tools/gello-bridge.js</code>. In MATLAB (Ordner <code>simulink</code>): <code>gello_cosim</code>. Hier Quelle „Simulink Co-Sim“ wählen.')),
          step('②', 'Controller programmieren', U.hint('Je einen OpenRB-150 anstecken, COM-Port im Geräte-Manager ablesen und in MATLAB <code>gello_flash(\'links\', \'COM5\')</code> bzw. <code>gello_flash(\'rechts\', \'COM6\')</code> aufrufen. Zielhardware „Arduino MKRZero“ (gleicher SAMD21 wie der OpenRB-150). Klappt das Laden nicht: Reset zweimal drücken (Bootloader) und <code>gello_flash(arm, port, \'bossac\')</code>.')),
          step('③', 'Auslesen per USB', U.hint('Simulink schließen bzw. den Port freigeben, Quelle „USB (OpenRB-150)“, „Controller verbinden …“ für beide Controller. Jeder Controller sendet seinen Arm im Telegramm mit – die Reihenfolge der Ports ist egal.')),
          step('④', 'Kalibrierung prüfen', U.hint('GELLO in die Ruhepose legen (Griffe auf den Stiften, weiße Punkte der zweiten Gelenke oben) und unten die Offsets berechnen lassen. Weichen sie von <code>gello_params.m</code> ab: dort eintragen und neu programmieren.'))
        ),
        U.card(
          'Modell GelloRB150.slx',
          U.hint('GELLO lesen (Variante <i>DXL</i>: C-Treiber <code>gello_dxl.cpp</code>, Sync Read der Servos ID 1–8, 57600 Bd, Protocol 2.0 · Variante <i>Simulation</i>: Bewegungsfolge, in Servo-Rohwerte zurückgerechnet) → Zustand (Stateflow: WARTEN → INIT → AKTIV ⇄ AUSFALL) → Kalibrierung q = (φ − Offset)·Vorzeichen, danach nur Differenzen, Tiefpass → Telegramm (Byte Pack, Prüfsumme) → USB bzw. UDP. Abtastzeit 40 ms (25 Hz).'),
          telegramTable()
        ),
        U.card('Rohwerte und Montage-Offsets', (cal.raw = h('div')), U.row(U.btn('Ruhepose → Offsets berechnen', () => calcOffsets(), 'small primary'), (cal.copy = U.btn('Für gello_params.m kopieren', () => cal.text && U.copy(cal.text), 'small'))), (cal.out = h('div', { class: 'mono gello-out' }))),
        U.card('Feinabgleich im Browser [°]', (cal.trim = h('div')), U.hint('Kleine Restfehler je Gelenk, nur für die Anzeige und die Kopplung in der Web-App (wird gespeichert). Dauerhaft besser über die Offsets im Simulink-Modell.'))
      );
      buildTrim();
    },
    update() {
      const t = h('table', { class: 'tbl gello-tbl' }, h('tr', null, ['ID', ...[1, 2, 3, 4, 5, 6, 7, 8]].map((x) => h('th', { class: 'num' }, String(x)))));
      for (const s of C.arms) t.appendChild(h('tr', null, h('td', null, s === 'L' ? 'links' : 'rechts'), ...G.arms[s].raw.map((v) => h('td', { class: 'num' }, G.arms[s].frames ? String(v) : '–'))));
      cal.raw.replaceChildren(t, U.hint('Ticks mod 4096 (4096 je Umdrehung, 2048 = Mittelstellung)'));
    },
  });
  function telegramTable() {
    const rows = [
      ['0–1', 'Kopf', 'A5 5A'],
      ['2', 'Typ', '0x10 + Arm (0 links, 1 rechts)'],
      ['3', 'Laufnummer', '0 … 255'],
      ['4–17', 'q1 … q7', 'int16 [mrad]'],
      ['18–19', 'Griff', 'uint16 [‰ Öffnung]'],
      ['20–35', 'Rohwerte ID 1–8', 'uint16 [Ticks mod 4096]'],
      ['36', 'Status', 'Bit 0 alle Servos ok · Bit 1 kalibriert · Bit 2 Simulation'],
      ['37 / 38', 'Servos / Baud', 'Anzahl · 0 = 57600, 1 = 1 M, 2 = 115200'],
      ['39', 'Prüfsumme', 'Summe Byte 2 … 38 mod 256'],
    ];
    return h('table', { class: 'tbl gello-tbl' }, h('tr', null, ['Byte', 'Inhalt', 'Kodierung'].map((x) => h('th', null, x))), rows.map((r) => h('tr', null, r.map((v) => h('td', null, v)))));
  }
  function calcOffsets() {
    const lines = [];
    const out = [];
    for (const s of C.arms) {
      const r = G.calcOffsets(s);
      if (!r) {
        out.push(h('div', null, (s === 'L' ? 'links' : 'rechts') + ': keine Daten'));
        continue;
      }
      const v = r.map((x) => x.off.toFixed(3)).join(' ');
      out.push(h('div', null, `${s === 'L' ? 'links ' : 'rechts'}: [${v}]  Rest: ${r.map((x) => (x.err * FD.R2D).toFixed(1)).join(' ')}°`));
      lines.push(`GELLO_OFFS(${s === 'L' ? 1 : 2}, :) = [${v}];   % ${s === 'L' ? 'links' : 'rechts'}, Ruhepose, Restfehler ${r.map((x) => (x.err * FD.R2D).toFixed(1)).join(' ')} Grad`);
    }
    const cur = (s) => G.P.offs[s].map((x) => x.toFixed(3)).join(' ');
    out.push(h('div', { class: 'hint' }, `Werte in gello_params.m: links [${cur('L')}], rechts [${cur('R')}]. Restfehler um ±180° bei einem Gelenk: Drehsinn (Vorzeichen) prüfen; große Restfehler (> 10°) sonst: GELLO nicht in der Ruhepose.`));
    cal.text = lines.join('\n');
    cal.out.replaceChildren(...out);
  }
  function buildTrim() {
    cal.trim.replaceChildren();
    for (const s of C.arms) {
      const row = h('div', { class: 'row gello-trim' }, h('span', { class: 'slbl' }, s === 'L' ? 'links' : 'rechts'));
      G.opt.trim[s].forEach((v, i) =>
        row.appendChild(
          U.num(v, (x) => {
            G.opt.trim[s][i] = FD.clamp(x, -30, 30);
            G.save();
          }, { step: 0.5, cls: 'w48', title: 'q' + (i + 1) })
        )
      );
      cal.trim.appendChild(row);
    }
    cal.trim.appendChild(U.btn('Feinabgleich zurücksetzen', () => {
      G.opt.trim = { L: [0, 0, 0, 0, 0, 0, 0], R: [0, 0, 0, 0, 0, 0, 0] };
      G.save();
      buildTrim();
    }, 'small'));
  }
})();
