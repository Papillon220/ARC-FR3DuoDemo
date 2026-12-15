/* MobileFR3DuoSim – Reiter „Übersicht“: Systemdaten, Laborversuche, Lehrinhalte, Forschungsaufgaben, ToDo-Liste */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const C = FD.config;

  // ------------------------------------------------------------------
  // Katalog (Versuche, Lehrinhalte, Forschung) – jeder Eintrag abhakbar, mit Notiz
  // ------------------------------------------------------------------
  const VERSUCHE = [
    { id: 'v1', tab: 'manual', t: 'Holonome Fahrkinematik und Teleoperation', d: 'Fahren mit Tastatur, Knöpfen oder Gamepad (RB-Freigabe wie im Gamepad-Demo des Herstellers). Längs-, Quer- und Drehbewegung, Drehen um einen Punkt vor dem Roboter. Lenkwinkel und Raddrehzahlen der beiden Lenkantriebe nachrechnen.', lvl: 'Grundlagen', dur: '90 min' },
    { id: 'v2', tab: 'nav', t: 'Odometrie und Fehlerfortpflanzung', d: 'Systematische (Radradius, Gierdrift) und zufällige Fehler (Schlupf) einstellen; UMBmark-Quadrattest (3 m × 3 m, im und gegen den Uhrzeigersinn) fahren und Endfehler auswerten; IMU-Stützung des Gierwinkels vergleichen.', lvl: 'Grundlagen', dur: '90 min' },
    { id: 'v3', tab: 'nav', t: 'Lidar und Sicherheitsfelder', d: 'Zwei SICK nanoScan3 (275°) – Abdeckung, Scan-Ebene in 0,19 m (Tische: nur Beine sichtbar!). Geschwindigkeitsabhängige Schutz- und Warnfelder, Bremsweg v²/2a, Stummschaltung beim Andocken.', lvl: 'Grundlagen', dur: '60 min' },
    { id: 'v4', tab: 'nav', t: 'Monte-Carlo-Lokalisierung (AMCL-Prinzip)', d: 'Partikelzahl, Bewegungsrauschen α1–α4, Messmodell (Likelihood Field, σ), Resampling nach N_eff. Globale Lokalisierung und „Kidnapped Robot“. Fehler gegen Ground Truth im Scope.', lvl: 'Vertiefung', dur: '120 min' },
    { id: 'v5', tab: 'nav', t: 'Kartierung (Occupancy Grid)', d: 'Kartierung mit bekannter Pose (Log-Odds, inverses Sensormodell). Vergleich: Pose aus Ground Truth, Odometrie und AMCL – verzerrte Karten bei Odometriedrift. Export als PGM (ROS map_server).', lvl: 'Vertiefung', dur: '90 min' },
    { id: 'v6', tab: 'nav', t: 'Globale Pfadplanung', d: 'A*, Dijkstra, Greedy Best-First im Vergleich (expandierte Knoten, Rechenzeit, Pfadlänge). Heuristikgewicht, 4/8-Nachbarschaft, Inflation (inscribed radius) und Kostenzone, Glättung über Sichtlinien.', lvl: 'Grundlagen', dur: '90 min' },
    { id: 'v7', tab: 'nav', t: 'Pfadverfolgung und dynamische Hindernisse', d: 'Holonomer Pure Pursuit: Vorausschaudistanz, Ausrichtungsstrategie (Fahrtrichtung / Zielorientierung / konstant). Person kreuzt den Weg: Warnfeld, Stopp, Neuplanung mit lokaler Kostenkarte.', lvl: 'Vertiefung', dur: '90 min' },
    { id: 'v8', tab: 'kin', t: 'Vorwärtskinematik FR3 und Duo-Montage', d: 'Modifizierte DH-Parameter (Craig) des FR3, Transformationskette Welt → TMR → Spine → Montagekit (RPY ±51,2°/−10°/±26,5°) → Arm → TCP. Kontrolle der Schulterlage (±299 mm, 525 mm) gegen Handbuch Abb. 7.', lvl: 'Grundlagen', dur: '90 min' },
    { id: 'v9', tab: 'kin', t: 'Inverse Kinematik, Redundanz und Singularitäten', d: '7 Achsen → 1 redundanter Freiheitsgrad. Gedämpfte Pseudoinverse (DLS), Nullraumbewegung zur Ruhelage, Gelenkgrenzen. Manipulierbarkeit nach Yoshikawa entlang einer Bahn, Singularitäten erkennen.', lvl: 'Vertiefung', dur: '120 min' },
    { id: 'v10', tab: 'kin', t: 'Dual-Arm-Arbeitsraum und Spine-Hub', d: 'Reichweite (855 mm) und Bereich guter Manipulierbarkeit (700 mm) um J2, Überlappung beider Arme, ISO-Würfel. Einfluss des Spine-Hubs (J2-Höhe 706 … 1556 mm nach franka_description) auf erreichbare Ablagehöhen.', lvl: 'Grundlagen', dur: '60 min' },
    { id: 'v11', tab: 'mm', t: 'Basisplatzierung und inverse Erreichbarkeit', d: 'Für ein Objekt die Menge der Basisposen bestimmen, aus denen es greifbar ist (Erreichbarkeitskarte, Farbe = Manipulierbarkeit). Einfluss von Arm, Spine-Höhe und Hindernissen.', lvl: 'Vertiefung', dur: '90 min' },
    { id: 'v12', tab: 'mm', t: 'Mobiles Pick-and-Place', d: 'Schrittkette: Basis platzieren → navigieren → Spine → Vorgreifpose (PTP) → Absenken (LIN) → Greifen → Transportpose → Ablage. Fehlerfälle analysieren (unerreichbar, Kollision, Lokalisierungsfehler).', lvl: 'Vertiefung', dur: '120 min' },
    { id: 'v13', tab: 'mm', t: 'Zweiarmige Manipulation (geschlossene Kette)', d: 'Tablett mit beiden Armen greifen: synchrone Bewegung, Zwangsbedingung zwischen den Greifern. Was passiert, wenn ein Arm abweicht? (Zwangskraft → Objekt rutscht).', lvl: 'Fortgeschritten', dur: '90 min' },
    { id: 'v18', tab: 'mm', t: 'Zweiarmiges Heben und Platzieren einer Kiste (Nutzlastgrenze)', d: 'Transportkiste (4 kg) von der Werkbank auf den Schrank umsetzen: einarmig nicht möglich (Nutzlast FR3 3 kg abzüglich Greifer 0,9 kg – Kiste rutscht aus dem Greifer), zweiarmig je 2 kg. Basisplatzierung mit Griffen links/rechts, synchrones Absenken/Anheben, Höhenausgleich über den Spine (Kette bleibt geschlossen), Zwangsabweichung beobachten.', lvl: 'Fortgeschritten', dur: '90 min' },
    { id: 'v14', tab: 'mm', t: 'Ganzkörperbewegung (Basis + Spine + Arm)', d: 'TCP folgt einem verschiebbaren Zielmarker – nur Arm, Arm + Spine oder Ganzkörper (11 Freiheitsgrade, gewichtete Pseudoinverse). Gewichte und Verhalten an der Arbeitsraumgrenze.', lvl: 'Fortgeschritten', dur: '90 min' },
    { id: 'v15', tab: 'teach', t: 'Teach-In und Programmierung mit der Franka Toolbox for MATLAB', d: 'Posen beider Arme speichern, mit dem libfranka-MotionGenerator (Port aus der Toolbox) abfahren, als MATLAB-Skript (FrankaRobot, joint_point_to_point_motion) exportieren und am realen Roboter ausführen.', lvl: 'Grundlagen', dur: '120 min' },
    { id: 'v16', tab: 'teach', t: 'Teleoperation nach dem GELLO-Prinzip', d: 'Führungsarm (Leader) auf Gelenkebene, Folgearm mit Totzeit und Tiefpass. Einfluss der Latenz auf die Bedienbarkeit; Demonstrationen aufzeichnen (Datensatz für Imitation Learning).', lvl: 'Vertiefung', dur: '90 min' },
    { id: 'v17', tab: 'nav', t: 'Energie und autonomes Laden', d: 'Leistungsmodell (Fahren, Spine, Arme), SoC/Spannungs-Tabelle des Handbuchs, Andocken an der Wiferion-Ladestation (induktiv, Positionstoleranz).', lvl: 'Grundlagen', dur: '45 min' },
  ];
  const LEHRE = [
    { id: 'l1', t: 'Mobile Robotik', d: 'Holonome Kinematik, Odometrie, Sensorik (Lidar, IMU, RGB-D), Bayes-Filter, Partikelfilter, Occupancy-Grid-Mapping, SLAM-Grundlagen, Rasterplanung (A*/Dijkstra), Pfadverfolgung.' },
    { id: 'l2', t: 'Robotik / Manipulatoren', d: 'Homogene Transformationen, DH-Konvention (modifiziert), Vorwärts- und inverse Kinematik, Jacobi-Matrix, Singularitäten, Redundanz, Trajektorien (PTP/LIN, ruckbegrenzte Profile).' },
    { id: 'l3', t: 'Regelung von Robotern', d: 'Gelenk- und kartesische Impedanzregelung, Kraftregelung (Beispiele der MATLAB-Toolbox: cartesian_impedance_control, force_control), Kollisionserkennung und Reflexe.' },
    { id: 'l4', t: 'Mobile Manipulation', d: 'Ganzkörperkinematik, Basisplatzierung, Aufgaben- und Bewegungsplanung, bimanuelle Manipulation, Ablaufsteuerung (Schrittketten, Zustandsautomaten).' },
    { id: 'l5', t: 'Sicherheit', d: 'Not-Halt-Kategorien (TMR/Spine Kat. 0, FR3 Kat. 1, Handbuch Kap. 5.3.2), Schutzfelder, Normen (ISO 10218, ISO 3691-4, ISO/TS 15066), Gefährdungsbeurteilung für Prototypen.' },
    { id: 'l6', t: 'Software und Werkzeuge', d: 'libfranka / FCI, Franka Toolbox for MATLAB & Simulink, ROS 2 Humble (franka_ros2, Gamepad- und Sensor-Demo), Docker, Jetson AGX Orin, Netzwerk (192.0.2.x).' },
    { id: 'l7', t: 'Embodied AI', d: 'Teleoperation (GELLO Duo), Demonstrationsdaten, Imitation Learning, Vision-Language-Action-Modelle, Sim-to-Real.' },
  ];
  const FORSCHUNG = [
    { id: 'f1', t: 'Hierarchische Ganzkörperregelung', d: 'Priorisierte Aufgaben (TCP, Kollisionsvermeidung, Gelenkgrenzen, Basisbewegung) als QP-Kaskade für 18 Freiheitsgrade; Vergleich mit gewichteter Pseudoinverse.' },
    { id: 'f2', t: 'Lernbasierte Basisplatzierung', d: 'Inverse Reachability Maps vorberechnen bzw. lernen; schnelle Auswahl von Basisposen unter Hindernissen und für zweiarmige Aufgaben.' },
    { id: 'f3', t: 'Kooperative bimanuelle Manipulation', d: 'Interne Kräfte in der geschlossenen Kette begrenzen (Objekt-Impedanz), Lastaufteilung, Vergleich Master/Slave vs. symmetrische Regelung.' },
    { id: 'f4', t: 'Imitation Learning mit GELLO Duo', d: 'Aufzeichnung von Demonstrationen (Gelenk-, Kamera-, Basisdaten), Training von Policies (z. B. ACT, Diffusion Policy), Bewertung im Simulator und am realen System.' },
    { id: 'f5', t: 'Multisensor-Lokalisierung', d: 'Fusion von Rad-Odometrie, IMU (olixSense X1 Pro) und Lidar (EKF/UKF) – Vergleich mit AMCL; Robustheit bei veränderter Umgebung.' },
    { id: 'f6', t: 'Semantische Karten und Objektsuche', d: 'Objekterkennung mit D455/ZED Mini/D405, semantische Annotation der Karte, Suchstrategien für mobile Manipulation.' },
    { id: 'f7', t: 'Mensch-Roboter-Kollaboration im Labor', d: 'Speed & Separation Monitoring mit den nanoScan3, Personenprädiktion, sichere Geschwindigkeitsprofile für Basis und Arme.' },
    { id: 'f8', t: 'Energieoptimale Missionsplanung', d: 'Missionsplanung mit Akkumodell und Ladefenstern (Wiferion), Einfluss von Spine-Höhe und Armhaltung auf den Energiebedarf.' },
    { id: 'f9', t: 'Digitaler Zwilling', d: 'Kopplung dieses Simulators mit ROS 2 (rosbridge/WebSocket) und dem realen Roboter; Abgleich mit URDF/Meshes aus franka_description.' },
    { id: 'f10', t: 'Kalibrierung', d: 'Hand-Auge-Kalibrierung (D405), Extrinsik der Kopfkamera, kinematische Kalibrierung der Duo-Montage und des Spine.' },
  ];
  const TODO_DEFAULT = [
    ['Inbetriebnahme', 'Franka World ID an Agile Robots mitteilen (Software-Freischaltung)'],
    ['Inbetriebnahme', 'Gefährdungsbeurteilung und Sicherheitsunterweisung (Prototyp, nicht nach IEC 60204 zertifiziert)'],
    ['Inbetriebnahme', 'Tägliche Prüfung der Not-Halt-Taster (2 am TMR, 1 Funk-Not-Halt) einführen'],
    ['Inbetriebnahme', 'Netzwerkplan dokumentieren (Router 192.0.2.1, TMR .10, rechts .11, links .12, Companion .50)'],
    ['Inbetriebnahme', 'Ladestation aufstellen, Wiferion-Pad ausrichten, Rescue-Charging testen'],
    ['Inbetriebnahme', 'Franka Toolbox for MATLAB (franka-fr3.mltbx) installieren, FCI-Verbindung testen'],
    ['Inbetriebnahme', 'ROS-2-Workspace auf dem Jetson (companion) prüfen, Gamepad- und Sensor-Demo ausführen'],
    ['Inbetriebnahme', 'Franka GELLO Duo aufbauen (OpenRB-150, franka_gello_duo.yaml anpassen)'],
    ['Simulator', 'Privates GitHub-Repository anlegen und Projekt hochladen'],
    ['Simulator', 'Geometrie mit realem Gerät abgleichen (Spine-Hub, Montagekit, Greifer-TCP)'],
    ['Simulator', 'URDF/Meshes aus franka_description für die 3D-Darstellung übernehmen'],
    ['Simulator', 'Impedanz- und Kraftregelung der Arme simulieren (Beispiele der Toolbox)'],
    ['Simulator', 'Video-Aufnahme der 3D-Ansicht ergänzen'],
    ['Lehre', 'Versuchsanleitungen für V1–V7 (Mobile Robotik) schreiben'],
    ['Lehre', 'Versuchsanleitungen für V8–V16 (Manipulation) schreiben'],
    ['Lehre', 'Bewertungsraster und Abgabeformat (CSV-Messdaten, MATLAB-Skripte) festlegen'],
    ['Forschung', 'Themen für Studien- und Bachelorarbeiten ausschreiben'],
  ];

  const store = {
    cat: FD.store.get('catalog', {}),
    todo: FD.store.get('todo', null),
  };
  if (!store.todo) store.todo = TODO_DEFAULT.map(([cat, text], i) => ({ id: 't' + (i + 1), cat, text, done: false }));
  const save = () => {
    FD.store.set('catalog', store.cat);
    FD.store.set('todo', store.todo);
  };

  let root;
  function catItem(it, withTab) {
    const st = store.cat[it.id] || {};
    const note = h('textarea', { class: 'note', rows: 2, placeholder: 'Notiz …' });
    note.value = st.note || '';
    note.addEventListener('change', () => {
      store.cat[it.id] = Object.assign(store.cat[it.id] || {}, { note: note.value });
      save();
    });
    const det = h('details', { class: 'cat-more' }, h('summary', null, 'Notiz'), note);
    const chk = h('input', { type: 'checkbox' });
    chk.checked = !!st.done;
    const row = h(
      'div',
      { class: 'cat-item' + (st.done ? ' done' : '') },
      h('label', { class: 'cat-head' }, chk, h('span', { class: 'cat-title' }, it.t)),
      h(
        'div',
        { class: 'cat-meta' },
        it.lvl ? h('span', { class: 'badge' }, it.lvl) : null,
        it.dur ? h('span', { class: 'badge' }, it.dur) : null,
        withTab && it.tab ? U.btn('→ ' + U.TOP.find((t) => t.id === it.tab).title, () => U.show(it.tab), 'small') : null
      ),
      h('p', { class: 'cat-desc' }, it.d),
      det
    );
    chk.addEventListener('change', () => {
      store.cat[it.id] = Object.assign(store.cat[it.id] || {}, { done: chk.checked });
      row.classList.toggle('done', chk.checked);
      save();
      renderProgress();
    });
    return row;
  }

  let progEl, todoList, todoFilter = 'alle';
  function renderProgress() {
    const all = VERSUCHE.concat(LEHRE, FORSCHUNG);
    const done = all.filter((i) => store.cat[i.id] && store.cat[i.id].done).length;
    const td = store.todo.filter((t) => t.done).length;
    progEl.innerHTML = '';
    const bar = (label, a, b) => h('div', { class: 'prog' }, h('span', null, label), h('div', { class: 'bar' }, h('i', { style: { width: (b ? (100 * a) / b : 0) + '%' } })), h('span', { class: 'mono' }, a + ' / ' + b));
    progEl.append(bar('Katalog', done, all.length), bar('ToDo', td, store.todo.length));
  }
  function renderTodo() {
    todoList.innerHTML = '';
    const cats = [...new Set(store.todo.map((t) => t.cat))];
    for (const cat of cats) {
      if (todoFilter !== 'alle' && todoFilter !== cat) continue;
      const items = store.todo.filter((t) => t.cat === cat && (todoFilter !== 'offen' || !t.done));
      if (!items.length) continue;
      todoList.appendChild(h('div', { class: 'subhead' }, cat + ' (' + items.filter((t) => t.done).length + '/' + items.length + ')'));
      for (const t of items) {
        const chk = h('input', { type: 'checkbox' });
        chk.checked = t.done;
        const txt = h('span', { class: 'todo-text', contenteditable: 'true', spellcheck: 'false' }, t.text);
        txt.addEventListener('blur', () => {
          t.text = txt.textContent.trim() || t.text;
          save();
        });
        txt.addEventListener('keydown', (e) => {
          if (e.key === 'Enter') {
            e.preventDefault();
            txt.blur();
          }
        });
        const row = h(
          'div',
          { class: 'todo' + (t.done ? ' done' : '') },
          chk,
          txt,
          t.doneAt ? h('span', { class: 'muted todo-date' }, t.doneAt) : null,
          U.btn('✕', () => {
            if (!confirm('Eintrag „' + t.text + '“ löschen?')) return;
            store.todo = store.todo.filter((x) => x !== t);
            save();
            renderTodo();
            renderProgress();
          }, 'small icon ghost', 'Eintrag löschen')
        );
        chk.addEventListener('change', () => {
          t.done = chk.checked;
          t.doneAt = t.done ? new Date().toLocaleDateString('de-DE') : null;
          save();
          renderTodo();
          renderProgress();
        });
        todoList.appendChild(row);
      }
    }
  }
  function exportMarkdown() {
    const line = (done, txt) => `- [${done ? 'x' : ' '}] ${txt}`;
    let md = `# Mobile FR3 Duo – Übersicht (${new Date().toLocaleDateString('de-DE')})\n\n## Laborversuche\n`;
    for (const v of VERSUCHE) md += line(store.cat[v.id] && store.cat[v.id].done, `**${v.t}** – ${v.d}`) + (store.cat[v.id] && store.cat[v.id].note ? `\n  - Notiz: ${store.cat[v.id].note}` : '') + '\n';
    md += '\n## Lehrinhalte\n';
    for (const v of LEHRE) md += line(store.cat[v.id] && store.cat[v.id].done, `**${v.t}** – ${v.d}`) + '\n';
    md += '\n## Forschungsaufgaben\n';
    for (const v of FORSCHUNG) md += line(store.cat[v.id] && store.cat[v.id].done, `**${v.t}** – ${v.d}`) + '\n';
    md += '\n## ToDo\n';
    for (const cat of [...new Set(store.todo.map((t) => t.cat))]) {
      md += `\n### ${cat}\n`;
      for (const t of store.todo.filter((x) => x.cat === cat)) md += line(t.done, t.text + (t.doneAt ? ` (erledigt ${t.doneAt})` : '')) + '\n';
    }
    FD.download('fr3duo_uebersicht.md', md, 'text/markdown;charset=utf-8');
  }

  U.register('overview', {
    title: 'Übersicht',
    build(pane) {
      root = pane;
      const t = C.tmr;
      const data = [
        ['System', 'Mobile FR3 Duo v0.2 (Prototyp), 18 Freiheitsgrade, 800 × 583 × 1461 mm, 225 kg'],
        ['Plattform', 'Tactile Mobile Robot (TMR): holonom, 1,5 m/s, 125 kg, Nutzlast 130 kg, 3-Punkt-Federung (Schwinge hinten); 2 lenkbare Antriebe ARGO Drive + 2 Lenkrollen'],
        ['Hubachse', 'Franka Spine: Kugelgewindetrieb, Hub 827 mm (Handbuch) bzw. 850 mm (franka_description), 0,3 m/s, 45 kg / max. 50 kg'],
        ['Geometrie', 'Kinematische Kette, Montagepunkte von Lidar und Kameras, Fahrwerk und Gelenkgrenzen (FR3 v2) aus franka_description (ROS 2 Humble, mobile_fr3_duo_v0_2)'],
        ['Arme', '2 × Franka Research 3 (je 7 Achsen, 3 kg), FR3 Duo Mounting Kit v0.3'],
        ['Greifer', 'Robotiq 2F-85 (Vision and Manipulation Kit), Handkameras RealSense D405'],
        ['Sensorik', '2 × SICK nanoScan3, 4 × RealSense D455, IMU olixSense X1 Pro, Kopfkamera ZED Mini'],
        ['Rechner', 'NVIDIA Jetson AGX Orin 64 GB, Ubuntu 22.04, ROS 2 Humble'],
        ['Energie', '4 × MuRata LFP 24 V/21 Ah → 48 V, 44 Ah; Laden induktiv (Wiferion CW1000) bis 2C'],
        ['Netz', 'Router 192.0.2.1 · TMR .10 · rechter Arm .11 · linker Arm .12 · Companion .50'],
        ['Not-Halt', 'TMR & Spine: Kat. 0 (STO, Bremsen) · FR3: Kat. 1 (kontrolliert anhalten)'],
      ];
      const intro = U.card(
        'Mobile FR3 Duo – Simulator für Lehre und Forschung',
        U.hint(
          'Browser-Simulator des mobilen Zweiarm-Manipulators von Franka Robotics: Fahrbewegung der holonomen Plattform, Hubachse und beide FR3-Arme. Die Reiter decken die Themen <b>Manuelle Steuerung</b>, <b>Kinematik</b>, <b>Localization &amp; Navigation</b>, <b>Mobile Manipulation</b> und <b>Teach-In &amp; MATLAB</b> ab. Maße und Kennwerte stammen aus dem <i>Prototype Manual and Datasheets</i> (R04245) und der <i>Franka Toolbox for MATLAB</i>; Annahmen sind im Simulator als solche gekennzeichnet.'
        ),
        h('table', { class: 'tbl kvt' }, data.map(([k, v]) => h('tr', null, h('th', null, k), h('td', null, v)))),
        h('div', { class: 'row' }, ...U.TOP.slice(1).map((tt) => U.btn(tt.title, () => U.show(tt.id), 'small')))
      );
      progEl = h('div', { class: 'progwrap' });
      const tools = h(
        'div',
        { class: 'row' },
        U.btn('⬇ Markdown', exportMarkdown, 'small', 'Übersicht mit Haken und Notizen als Markdown speichern'),
        U.btn('⬇ JSON', () => FD.download('fr3duo_uebersicht.json', JSON.stringify({ catalog: store.cat, todo: store.todo }, null, 1), 'application/json'), 'small', 'Stand sichern'),
        U.btn('⬆ JSON laden', () => {
          const inp = h('input', { type: 'file', accept: '.json' });
          inp.addEventListener('change', () => {
            const f = inp.files[0];
            if (!f) return;
            f.text().then((txt) => {
              try {
                const d = JSON.parse(txt);
                if (d.catalog) store.cat = d.catalog;
                if (Array.isArray(d.todo)) store.todo = d.todo;
                save();
                FD.toast('Stand geladen', 'ok');
                rebuild();
              } catch (e) {
                FD.toast('Datei nicht lesbar', 'err');
              }
            });
          });
          inp.click();
        }, 'small')
      );
      // ToDo-Liste
      todoList = h('div', { class: 'todolist' });
      const newCat = U.sel(
        [...new Set(store.todo.map((t) => t.cat).concat(['Inbetriebnahme', 'Simulator', 'Lehre', 'Forschung']))].map((c) => [c, c]),
        'Simulator',
        () => {}
      );
      const newTxt = h('input', { type: 'text', placeholder: 'Neue Aufgabe …', class: 'grow-input' });
      const add = () => {
        const txt = newTxt.value.trim();
        if (!txt) return;
        store.todo.push({ id: 't' + Date.now(), cat: newCat.value, text: txt, done: false });
        newTxt.value = '';
        save();
        renderTodo();
        renderProgress();
      };
      newTxt.addEventListener('keydown', (e) => e.key === 'Enter' && add());
      const filter = U.seg(
        [
          ['alle', 'Alle'],
          ['offen', 'Offen'],
          ['Inbetriebnahme', 'Inbetriebn.'],
          ['Simulator', 'Simulator'],
          ['Lehre', 'Lehre'],
          ['Forschung', 'Forschung'],
        ],
        todoFilter,
        (v) => {
          todoFilter = v;
          renderTodo();
        }
      );
      const todoCard = U.card('ToDo-Liste', filter, todoList, h('div', { class: 'row' }, newCat, newTxt, U.btn('+ Hinzufügen', add, 'small primary')), U.hint('Einträge per Klick auf den Text bearbeiten. Der Stand wird im Browser gespeichert (localStorage) und lässt sich als Markdown/JSON sichern.'));
      const grid = h(
        'div',
        { class: 'ov-grid' },
        h('div', { class: 'ov-col' }, intro, U.card('Fortschritt', progEl, tools), todoCard),
        h(
          'div',
          { class: 'ov-col' },
          U.card('Laborversuche', U.hint('Mögliche Versuche mit dem Simulator und am realen System – Haken = vorbereitet bzw. durchgeführt.'), ...VERSUCHE.map((v) => catItem(v, true))),
          U.card('Lehrinhalte', ...LEHRE.map((v) => catItem(v))),
          U.card('Forschungsaufgaben', U.hint('Themen für Projekt-, Studien- und Abschlussarbeiten.'), ...FORSCHUNG.map((v) => catItem(v)))
        )
      );
      pane.appendChild(grid);
      renderTodo();
      renderProgress();
      function rebuild() {
        pane.innerHTML = '';
        U.tabs.find((x) => x.id === 'overview').build(pane);
      }
    },
  });
})();
