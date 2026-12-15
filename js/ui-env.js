/* MobileFR3DuoSim – Panel „Umgebung“ (rechts): Szenario, dynamisches Hindernis, Kameras, Akku, Objekte */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const W = FD.world;

  let objList, batEl, socSl;
  U.buildEnv = function (root) {
    const S = FD.sim;
    const scen = U.sel(
      Object.entries(W.SCENARIOS).map(([k, s]) => [k, s.name]),
      W.scenario,
      (v) => {
        FD.task.stop();
        S.loadScenario(v);
        FD.view.setView(FD.view.viewName === 'folgen' ? 'folgen' : 'iso');
        FD.toast('Szenario: ' + W.SCENARIOS[v].name);
      }
    );
    FD.on('world', () => (scen.value = W.scenario));
    const personChk = U.chk('Person läuft durch den Raum (dynamisches Hindernis)', S.person.on, (v) => S.setPerson(v));
    root.append(
      U.card(
        'Umgebung',
        scen,
        h('div', { class: 'row' }, U.btn('Zurücksetzen', () => S.reset(), 'small'), U.btn('Objekte zurück', () => S.resetObjects(), 'small')),
        personChk,
        U.hint('Die Person ist nicht in der Karte enthalten – der Lidar sieht sie, AMCL und Planer müssen damit umgehen.')
      )
    );
    // Kameras
    const pip = U.seg(
      [
        [null, 'aus'],
        ['kopf', 'Kopf'],
        ['handL', 'Hand L'],
        ['handR', 'Hand R'],
        ['front', 'Front'],
        ['heck', 'Heck'],
        ['links', 'Links'],
        ['rechts', 'Rechts'],
      ],
      FD.view.pip,
      (v) => {
        FD.view.pip = v;
        FD.store.set('pip', v);
      },
      'wrap'
    );
    root.append(
      U.card(
        'Kameras (Bild im Bild)',
        pip,
        U.hint('Kopf: ZED Mini auf der Kopfhalterung (fährt mit dem Spine). Hand: RealSense D405 am Greifer. Front/Heck/Links/Rechts: RealSense D455 an den vier Seiten des TMR (Montagepunkte aus franka_description). Als Hauptansicht: Tasten 6–0 oder Auswahl in der Werkzeugleiste.')
      )
    );
    // Akku
    batEl = h('div', { class: 'kv' });
    socSl = U.slider('SoC', S.battery.soc, 0, 1, 0.01, (v) => (S.battery.soc = v), { factor: 100, unit: '%', digits: 0 });
    root.append(
      U.card(
        'Akku (48 V, 44 Ah)',
        batEl,
        socSl,
        h(
          'div',
          { class: 'row' },
          U.field(
            'Zeitraffer',
            U.sel(
              [
                ['1', '1×'],
                ['10', '10×'],
                ['60', '60×'],
                ['300', '300×'],
              ],
              '1',
              (v) => (S.batteryTimeScale = +v)
            )
          ),
          U.btn('⚡ Laden', () => FD.missions.charge(), 'small')
        ),
        U.hint('Spannung aus der SoC-Tabelle des Handbuchs (52,70 V = 100 % … 50,45 V = 15 %). Geladen wird induktiv (Wiferion CW1000, 1 kW), wenn der TMR über dem Ladepad steht.')
      )
    );
    // Objekte
    objList = h('div');
    root.append(U.card('Objekte', objList));
    FD.on('world', renderObjects);
    FD.on('objects', renderObjects);
    renderObjects();
  };
  function renderObjects() {
    if (!objList) return;
    objList.innerHTML = '';
    const t = h('table', { class: 'tbl compact' }, h('tr', null, h('th', null, 'Objekt'), h('th', null, 'Ort'), h('th')));
    for (const o of W.objects) {
      const sf = o.held ? null : W.surfaceAt(o.T[3], o.T[7], o.T[11]);
      const where = o.held ? 'im Greifer ' + Object.keys(o.held).join('+') : o.inBox ? 'in ' + o.inBox.box.name : sf ? sf.name : 'Boden';
      t.appendChild(
        h(
          'tr',
          null,
          h('td', null, h('span', { class: 'swatch', style: { background: '#' + o.color.toString(16).padStart(6, '0') } }), o.name),
          h('td', { class: o.held ? 'ok' : '' }, where),
          h(
            'td',
            null,
            U.btn('Holen', () => {
              U.show('mm-task');
              const dest = W.surfaces.find((s) => s.name !== (sf && sf.name) && /Tisch|tisch|Werkbank/.test(s.name));
              if (dest) FD.missions.fetch(o.id, dest.name, 'auto');
            }, 'small', 'Mission: zum nächsten anderen Tisch bringen')
          )
        )
      );
    }
    objList.appendChild(t);
  }
  U.updateEnv = function () {
    const S = FD.sim;
    if (!batEl) return;
    const bt = S.battery;
    batEl.innerHTML = `<b>Ladezustand</b><span class="mono">${(bt.soc * 100).toFixed(1)} %</span><b>Spannung</b><span class="mono">${S.batteryVoltage().toFixed(2)} V</span><b>Leistung</b><span class="mono">${bt.power.toFixed(0)} W</span><b>Laden</b><span class="${bt.charging ? 'ok' : 'muted'}">${bt.charging ? 'aktiv (angedockt)' : 'nein'}</span>`;
    socSl.set(bt.soc);
    if (U._objT === undefined || S.t - U._objT > 1) {
      U._objT = S.t;
      if (W.objects.some((o) => o.held)) renderObjects();
    }
  };
})();
