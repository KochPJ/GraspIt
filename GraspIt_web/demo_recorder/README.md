# demo_recorder – Greif-Demonstrationen (Policy Learning)

Nimmt in Isaac Sim 2023.1.0-hotfix.1 Greif-Demonstrationen auf: In jeder Szene eines
Szenen-Verzeichnisses fährt der Roboter GraspSims beste Griffe für seine Aufstellung ab – anfahren,
greifen, heben als **ein Skill** – und jede Episode landet als ROS-Bag auf der Platte (siehe
[Aufnahme](#aufnahme) und [Was eine Episode enthält](#was-eine-episode-enthält)). Ohne Aufnahme
baut es eine Szene auf und hält still, zum Prüfen von Aufstellung und Kamera. Es gibt nur **eine
Umgebung**, keinen Cloner.

- **Szene:** Tisch und Objekte aus einer `scene.yaml` des scene_samplers (`/share/scenes*/scene_*`;
  `--scene_paths` und `--indices` wählen sie wie bei graspsim),
  mit derselben Objekt-Physik wie graspsim. Die Objekte behalten ihre eigenen Materialien und
  liegen, wo die Szene sie hinlegt – auch dort, wo der Roboter sie nicht erreicht. Relative
  `file_path`s (`assets/<name>.usd`) gelten relativ zu `/share`, also unter `/share/assets`
  (`ASSETS_DIR`). Fehlt ein Asset, bricht das Setup mit dem gesuchten Pfad ab.
- **Roboter:** Franka Panda oder UR5e mit Robotiq Hand-E (`--robot` bzw. die Aufstellung),
  aufgebaut wie in graspsim – der UR5e ohne Anbauteile, seine Finger schließen entlang `tool0`-y.
  Den Hand-E (Montage, Fingerantrieb, Fingergrenzen) nimmt `robots.py` direkt aus graspsims
  `UR5E_SPEC` (`graspsim/robot.py`): Slider 0 ist offen (50 mm, so die Startstellung), geschlossen
  wird Richtung −0,025, angetrieben wie die Finger des Franka (Beschleunigung, 6000/1000,
  höchstens 40 N) – beide greifen mit demselben Greifer. Eine Aufstellung mit `"finger_axis": "x"`
  („Robot Config“ → „Greifer“) montiert den Hand-E um 90° um seine Anfahrachse gedreht (Finger
  entlang `tool0`-x), wie GraspSim es dann tut; der TCP dreht mit dem Greifer (siehe `obs/tcp_pose`).
  Eine Aufstellung mit `"finger_extension": 20` (Fingerverlängerung in mm) streckt die Finger des
  Hand-E wie GraspSim (`graspsim/fingers.py`, `robot.py: stretch_finger_prims`), der TCP zwischen den
  Fingern rückt mit (Metadaten: `finger_extension`, `tcp_offset`).
  **Gelenkgrenzen wie das Original:** GraspSim weitet die Grenzen der Arme auf ±2π (±360°) auf,
  damit Lula öfter eine Hebebahn findet (beim Franka alle Gelenke, beim UR5e den Ellbogen). Die
  Demo-Aufnahme übernimmt davon nichts: Die Arme behalten die Grenzen ihrer USDs, und Lula rechnet
  mit Isaac Sims eigenen Dateien (`robot_specs.py`: `lula_description`, `lula_urdf`). Eine
  Hebebahn, die GraspSim nur mit den weiteren Grenzen fand, scheitert hier („keine Hebebahn
  (Lula)“) – dann folgt der nächste Griff des Objekts.
  Er steht **immer im Ursprung** (x = 0, y = 0, z = Tischhöhe); die ganze Szene wird als ein Prim
  (`/World/Scene`) in x und y verschoben, bis sein Standpunkt auf dem Tisch dort liegt (siehe
  [Wo der Roboter steht](#wo-der-roboter-steht)). Standard: Er blickt in Richtung −x/+y
  (Gierwinkel +135°, seine Basis-x-Achse zeigt dorthin) und ist auf der Tischecke beim größten x
  und kleinsten y montiert, 0,15 m (Franka) bzw. 0,12 m (UR5e) von beiden Kanten entfernt, und
  arbeitet diagonal über den Tisch. Die Basis bleibt in allen Episoden gleich, denn die
  Articulation hat eine feste Basis.
- **Kollisionen wie in graspsim:** in Isaac Sim dieselben Kollisionsformen (Konvex-Zerlegung der
  Finger, Arm und Hand ohne Kollision, `robots.configure_collisions`), in cuRobo dieselben
  Kollisionssphären – die Config, die graspsims `robot.py` dem Roboter gibt: graspsims eigene
  `franka.yml` bzw. `ur5e.yml` (`graspsim:…`, die UR5e mit den Sphären des Hand-E). Die API liest sie aus
  `/graspsim/robot.py` (der Container hängt `./graspsim` nur lesend ein), die Karte
  „Kollisionssphären (cuRobo)" öffnet sie.
- **Kameras:** Szenenkameras mit Farbbild (RGB) und Tiefenbild (`distance_to_image_plane`, in
  Metern – dieselbe z-Tiefe, die eine RealSense liefert), gebaut mit Isaacs `Camera`-Sensor wie in
  `graspsim/pl/pl.py`. Es sind immer die Kameras der **Aufstellung**, jede mit Auflösung und
  Bildwinkel ihrer eigenen Datei in `cameras/` (siehe unten): die **an der Hand** am Flansch, dort,
  wo ihre Hand-Eye-Kalibrierung sie hinsetzt – sie fahren mit dem Arm mit –, danach die **festen**
  neben dem Roboter, dort, wo die Aufstellung sie hinstellt (siehe „Feste Kameras“ unten).
  `--cameras` wählt, welche aufnehmen: `all` (Standard) oder ihre Namen (Dateiname ohne `.json`
  bzw. der Name der festen Kamera), durch Kommas getrennt. Eine Aufnahme braucht eine Kamera: Ohne
  Aufstellung oder mit einer ohne Kamera baut `demo_setup.py` die Szene nur auf (ohne Kamerabild),
  `--record` lehnt es ab. (`--camera_view` mit den Ansichten `front`, `shoulder`, `side`, `top`
  und `--camera_intrinsics` gibt es nicht mehr – seit 2026-12-14; die Einstellungen schon
  aufgenommener Szenen bleiben gleich, sie gelten weiter als aufgenommen.)

## Wo der Roboter steht: Aufstellungen

Welcher Roboter, wohin er blickt, wo am Tisch er steht und aus welcher Gelenkstellung er startet,
ist eine **Aufstellung**: eine JSON-Datei in `setups/` (neben `demo_recorder/`, im Container
`/setups`), gewählt mit `--setup <name>`. Dieselbe Datei nimmt **graspsim** (`--setup`), um die
Greiftrajektorien genau für diese Aufstellung zu planen und zu testen – Roboter und Szene stehen dort
genauso zueinander, die Trajektorien passen also hierher.

```json
{"name": "ur5e_ecke", "robot": "ur5e",
 "robot_yaw": 135.0, "table_anchor": "auto", "table_offset": [-0.12, 0.12],
 "home": {"shoulder_pan_joint": -2.815, "...": 0.0}}
```

| Feld | Bedeutung |
|---|---|
| `robot_yaw` | Blickrichtung (Basis-x-Achse) in Grad von +x nach +y: 0 = +x, 90 = +y, 180 = −x, −90 = −y |
| `table_anchor` | Standpunkt auf der Tischplatte: Ecke (`xmax_ymin` = größtes x, kleinstes y, …), Kantenmitte (`xmax`, `ymin`, …) oder `center`. `auto`: die Ecke bzw. Kante hinter dem Roboter, auf 45° gerundet |
| `table_offset` | Basis vom Standpunkt aus, `[dx, dy]` in Metern entlang x und y – immer angegeben |
| `home` | Startstellung aller Gelenke der Articulation, nach Namen |

Alles gilt relativ zu den Kanten der Tischplatte: Dieselbe Aufstellung passt auf jeden Tisch, egal
wie groß oder hoch; die Basis steht immer auf Höhe der Tischplatte. Die Szene wird um
`−(Standpunkt + Versatz)` verschoben (`placement.Placement.scene_shift`). Ohne `--setup` steht der
Roboter (`--robot`) wie bisher auf der Ecke +x/−y, Blick −x/+y, 0,15 m (Franka) bzw. 0,12 m (UR5e)
von beiden Kanten. `setups.py` und `placement.py` liegen in **graspsim/**: Beide nutzen sie, der
demo_recorder importiert sie von dort.

Auf der Webseite stellt der Reiter **Robot Config** die Aufstellungen ein und zeigt sie in 3D:
Roboter (URDF in der Startpose der Aufstellung), Tisch, Objekte und die Achsen der Welt, Blickrichtung per Knopf
oder Drehring, Standpunkt per Knopf, Versatz durch Ziehen des Tisches, die **Startpose** (`home`:
die Gelenke des Arms in Grad, die Finger wie in `robot_specs.py`), Greifer, Anfahrt, die
**Kameras an der Hand** – jede mit ihrem Blickfeld und, unter der 3D-Ansicht, ihrem Bild (`hand_eye`
und fx aus ihrer Datei, bei der Auflösung, die die Demo-Aufnahme in diesem Browser für sie eingestellt hat)
– und die Karte **Kollisionssphären (cuRobo)**. Die Kamera-Configs in `cameras/` stehen dort als
Liste (`GET /api/cameras`), angehakt sitzen sie an der Hand; ↻ durchsucht den Ordner neu, nachdem
dort eine Datei dazugekommen ist. **Speichern** schreibt
`setups/<name>.json` (über die API, als `SETUPS_UID`); GraspSim und die Demo-Aufnahme wählen sie über
ihre Option „Aufstellung“, die Demo-Aufnahme in der Karte **Aufstellung** samt den Kameras, die
aufnehmen. `web/src/lib/placement.js` rechnet dasselbe wie `placement.py`. Eine Aufstellung unter
demselben Namen zu ändern, macht graspsims Ergebnisse dafür ungültig: Es rechnet sie beim nächsten
Lauf neu.

## Aufnahme

`--record` (auf der Seite: **Aufnehmen**) geht die Szenen von `--scene_paths`/`--indices` in
graspsims Reihenfolge durch (`graspsim/scene_list.py`). Es braucht eine Aufstellung: GraspSims
Trajektorien gelten für genau eine.

1. **Griffe auswählen** (`demo_plan.py`, ohne Isaac): GraspSims Ergebnis der Szene für die
   Aufstellung (`setups/<name>/` neben der `scene.yaml`, nur wenn sein `setup.json` zur Aufstellung
   passt) mit dem Testsatz `--tests` (Standard `standard`: `dataset.json`, sonst
   `dataset.<testsatz>.json` – siehe `graspsim/test_sets.py`), das vollständige oder sonst das größte
   `*_maxN.json`, mit den Trajektorien, die es getestet hat (`graspsim/grasp_results.py`). Ein Griff
   kommt in Frage, wenn er **alle Tests** des Testsatzes bestanden hat (`--min_stage all`, der
   Standard) – oder mindestens den Test, den `--min_stage` nennt: beim Standard **lift** (Heben),
   **linear** (Linear-Schütteln) oder **pendulum** (Pendel, der letzte); bei einem eigenen Testsatz
   einer seiner Tests (`hold`, `shake`, `linear_2` …, auf der Seite als Auswahl). Greifen gehört
   immer dazu – GraspSim prüft das Schließen nicht eigens, ein Griff ohne Objekt fällt beim Heben
   auf. Die Episode vermerkt unter `graspsim_stage` den Namen des weitesten Tests.

   **Einen Test tiefer** (`--stage_fallback`, Standard an; auf der Seite „Zu wenige Griffe: je
   einen Test tiefer, bis zum ersten“): Reichen die Griffe eines Objekts mit `--min_stage` nicht für
   `--grasps_per_object` Episoden – es gibt zu wenige oder ihre Demos scheitern –, geht es mit
   denen weiter, die genau einen Test weniger bestanden haben, dann zwei weniger, bis zum ersten
   Test des Satzes; danach ist Schluss. Beim Standard und „alle Tests“ also Pendel → Linear → Lift,
   bei „mindestens linear“ Linear → Lift. Ein Objekt ganz ohne Griff mit `--min_stage` wird so mit
   den Griffen der Tests darunter aufgenommen. Jede Stufe wird für sich wie unten ausgewählt (a–c),
   die Stufen hintereinander: Ein Griff einer tieferen Stufe kommt erst dran, wenn die darüber
   aufgebraucht sind. Ein Griff des grasp_samplers zählt zu der höchsten Stufe, die eine seiner
   Trajektorien erreicht hat – seine gedrehte Kopie kommt in keiner tieferen Stufe noch einmal.
   Die Szenenleiste nennt die Objekte, deren geplante Episoden schon ohne gescheiterte Demo tiefer
   gehen („tiefer gestuft: … (bis Lift)“), `summary.json` unter `lower`. `--no-stage_fallback`: nur
   Griffe mit `--min_stage`, wie früher. Mit `--stage_fallback` aufgenommene Szenen haben andere
   Einstellungen (`selection.stage_fallback`): vorher aufgenommene werden neu aufgenommen.

   Je Objekt in drei Schritten (`choose_grasps`, die Bewegung jeder Trajektorie aus
   `grasp_results.motions`):

   **a) Auf direktem Weg** zum Griff:
   - Der grasp_sampler speichert jeden Griff zweimal, so wie er ist und um 180° um die
     Anfahrrichtung gedreht (Posen 2k und 2k+1 in `idx_lists`). Für den Parallelgreifer ist das
     derselbe Griff, nur die Hand andersherum – beim UR5e eine halbe Umdrehung von wrist_3. GraspSim
     braucht beide: Oft kommt der Arm nur an eine. Von den beiden nimmt die Aufnahme nur die mit dem
     kürzeren Weg der Gelenke, meist die, bei der sich die Hand weniger als 90° dreht; beide
     aufgenommen wären es derselbe Griff zweimal.
   - Keine Trajektorie, bei der sich Basis, Ellbogen oder Hand weiter als `--max_joint_turn`
     (Standard 90°, 0 = keine Grenze) von ihrem Start wegdrehen (`RobotSpec.turn_joints` – UR5e:
     shoulder_pan, elbow, wrist_3; Franka: Gelenke 1 und 7): Der Arm würde sich umdrehen oder in eine
     andere Konfiguration gehen, statt hinunter zum Griff zu fahren – cuRobo wählt die Zielstellung
     nicht nach der kürzesten Bewegung. Die Gelenke, die nur die Hand neigen, zählen nicht: Ein Griff
     von der Seite braucht sie.
   - Keine Trajektorie, deren TCP sich weiter als `--max_arc` (Standard 10 cm, 0 = keine Grenze) von
     der geraden Linie zwischen Start und Griff entfernt (`Motion.arc`). cuRobo plant im Gelenkraum
     und optimiert die Bewegung der Gelenke, nicht die Bahn des TCP: Schon eine gerade Linie im
     Gelenkraum ist für den TCP eine Kurve (die Basis schwenkt ihn auf einem Kreis, Schulter und
     Ellbogen auf Bögen), und die Gelenke laufen nicht im Gleichschritt – eines ist halb fertig,
     wenn ein anderes kaum angefangen hat, und die Hand schwingt aus. Bei `ur5_cam` auf scenes_5
     (22.205 Trajektorien, die mindestens gehoben haben) liegt der Bogen im Median bei 7,8 cm, bei
     38 % über 10 cm, bei 10 % über 22 cm; über die Szene hinweg fährt der TCP dabei kaum (im
     Median 2,7 cm über dem höheren Ende). Der TCP kommt aus den Gelenken jedes Wegpunkts mit den
     DH-Parametern des Arms (`graspsim/tcp_path.py`, UR5e und Franka, gegen GraspSims Griffposen
     auf unter 1 mm geprüft). Was die Grenze ausmacht (scenes_5, alle Tests mit Absteigen, 3
     Episoden je Objekt; Bogen der geplanten Episoden):

     | `--max_arc` | Objekte `ur5_cam_5cm` | Bogen Median / 90 % / max | Objekte `ur5_cam` | Bogen Median / 90 % / max |
     |---|---|---|---|---|
     | 0 (aus) | 132 | 5,0 / 13,5 / 53,7 cm | 312 | 6,3 / 15,0 / 55,2 cm |
     | 15 cm | 126 | 4,6 / 9,2 / 14,9 cm | 305 | 5,8 / 11,9 / 15,0 cm |
     | 10 cm | 122 | 4,5 / 8,4 / 10,0 cm | 292 | 5,3 / 9,2 / 10,0 cm |
     | 8 cm | 111 | 4,2 / 6,9 / 8,0 cm | 279 | 4,8 / 7,5 / 8,0 cm |
     | 5 cm | 92 | 3,8 / 4,9 / 5,0 cm | 226 | 3,4 / 4,7 / 5,0 cm |

     Nach dem Bogen statt dem Gelenkweg zu ordnen (c) bringt dagegen wenig – bei `ur5_cam` mit 10 cm
     Median 4,0 statt 5,3 cm – bei längeren Wegen (2,93 statt 2,66 rad): Die Grenze nimmt die
     krummen Bahnen heraus, die Reihenfolge bleibt der Weg.

   **b) Hält sicher:** von diesen der Anteil `--safe_share` (Standard 0,5, 1 = alle), der in GraspSims
   Tests am besten hielt – zuerst der weiteste bestandene Test, dann das geringste Rutschen: der
   mittlere Rang im Positions- und im Drehschlupf unter den Griffen des Objekts, jeweils der
   größte Wert über alle bestandenen Tests, das Schließen eingeschlossen (ein Griff, der das Objekt
   beim Zugreifen wegschiebt oder dreht, sieht auch in der Demo so aus). GraspSim misst seit dem
   03.12.2026 die Tests ab Beginn des Hebens und das Schließen getrennt; hier zählen beide
   addiert (`Grasp.slip_with_closing`). Rangplätze statt fester
   Grenzen: Die Objekte unterscheiden sich zu sehr – beim UR5e drehen sich die meisten im Griff um
   1–3°, die Franka-Objekte von scenes_3 um 7–50°. Es bleiben mindestens doppelt so viele wie
   `--grasps_per_object`, als Ersatz für gescheiterte Demos. Der Positionsschlupf ist erst in
   Datasets ab dem 22.10.2026 brauchbar (`graspsim/README.md`); ältere Szenen vorher in GraspSim mit
   **Fertige Szenen neu testen** testen.

   **c) Reihenfolge:** der kürzeste Weg der Gelenke zuerst (`Motion.path` – die kürzeste Episode,
   ruhige und gleichartige Demos), dann die kleinste Drehung von Basis, Ellbogen oder Hand, dann das
   geringste Rutschen. Ob ein Griff 2 oder 3 mm rutscht, macht für die Demo keinen Unterschied, ob
   der Arm 1,5 oder 4 rad fährt, schon – deshalb erst die Hürde, dann der Weg, statt einer
   gewichteten Summe.

   Die Szenenleiste sagt, wie viele Griffe so ausgelassen wurden (über alle Stufen); `summary.json` hält es fest
   (`left_out`: `turned`, `partners`, `unsafe`, `curved` – zu großer Bogen). Ein anderer Anteil oder die neue Reihenfolge sind
   andere Einstellungen: Szenen, die vorher aufgenommen wurden, werden neu aufgenommen.

   **Wie der Pendant-Export** (`--grasp_order pendant`, „Griffauswahl“ seit 2026-12-15): statt a–c
   genau die Griffe, die GraspSims Pendant-Export auflistet (`pendant_grasps`), damit die Sim
   dieselben Greifposen aufnimmt, die am echten Roboter angefahren werden. Gleich gerankt wie dort
   (`Grasp.rank_key`): der weiteste bestandene Test, dann der geringste Positions-, dann
   Drehschlupf in den Tests (ohne das Schließen). Davon Rang 1 bis `--grasps_per_object`, ohne
   Filter für Gelenkdrehung, Bogen oder gedrehte Kopien und ohne Ersatz: Eine gescheiterte Demo
   ersetzt nicht Rang N+1, den der Export nicht hat. `--safe_share`, `--max_joint_turn` und
   `--max_arc` wirken dann nicht. Jede Episode, jeder Versuch in `summary.json` und die
   Episoden-Metadaten tragen `pendant_rank`. Für dieselben Griffe wie der Export:
   „Episoden je Objekt“ = „Griffe je Objekt“ des Exports, und für dessen Standard „Nur Griffe, die
   alle Tests bestanden haben“ `--min_stage all` ohne `--stage_fallback`. Mit `--stage_fallback`
   folgen nach den Griffen aller Tests die der tieferen, wie beim Export ohne das Häkchen. Bei
   scene_11 (`ur5_real_scene_with_cams`) sind es genau die Trajektorien des Exports, die
   Standardauswahl nimmt keine davon.
2. **Objekte:** alle Objekte mit einem solchen Griff (mit `--stage_fallback` auch einem der Tests
   darunter), oder mit `--objects_per_scene N` N davon,
   zufällig, mit `--seed` je Szene wiederholbar.
3. **Episoden:** je Objekt bis zu `--grasps_per_object` (Standard 3), in der Reihenfolge aus 1 –
   eine gescheiterte ersetzt der nächste Griff, wenn nötig der einer tieferen Stufe. Eine Episode
   (`recording.py`):
   - Die Objekte liegen, wo die Szene sie hinlegt; anders als in GraspSim wird die Szene während der
     Anfahrt **nicht** weggeschoben, alles bleibt an Ort und Stelle.
   - Der Arm steht auf dem ersten Wegpunkt der Trajektorie (ihr Start, GraspSims Startvarianz), die
     Finger offen.
   - Die Trajektorie, ein Wegpunkt je Physikschritt (1/60 s) wie in GraspSim; still, bis der Arm
     dort ist. Jeder Wegpunkt geht mit der Geschwindigkeit an die Antriebe, mit der sich die
     Positionen so bewegen – nicht mit cuRobos, die für 0,01 s je Wegpunkt gilt: Die Dämpfung der
     Antriebe zieht zur Sollgeschwindigkeit, mit cuRobos lief der Arm bis zu 8° voraus und schwang
     am Ende bis zu 16 mm über die Griffpose hinaus und zurück.
   - Die Finger schließen 50 Schritte lang wie in GraspSim (Hand-E und Franka mit GraspSims
     Antrieb).
   - Der TCP hebt senkrecht um `--lift_height` (Standard 0,15 m, Lula wie GraspSims Anheben, aber
     in den Gelenkgrenzen des Roboters selbst), die
     Finger drücken dabei weiter zu; dann eine halbe Sekunde still. Die Hebebahn endet mit ihrem
     Endpunkt in Ruhe (Lulas Abtastung hört bis zu einen Schritt davor auf, noch in Bewegung), und
     in den stillen Phasen geht Sollgeschwindigkeit 0 an die Antriebe: Ein Antrieb behält sein
     Geschwindigkeitsziel, bis er ein neues bekommt, und das letzte der Hebebahn hielt den Arm
     Dämpfung/Steifigkeit × Geschwindigkeit (beim UR5e 0,1 s) über seinem Ziel – bis zu 9° und
     6 cm höher als gehoben.
   - **Gelungen**, wenn das Objekt um mindestens die halbe Hubhöhe gestiegen ist. Nur gelungene
     Episoden werden gespeichert; eine gescheiterte ersetzt der nächste Griff des Objekts.
     `summary.json` hält fest, was versucht wurde und woran es scheiterte (Hub, Greiferöffnung nach
     dem Schließen, wie weit die Anfahrt das Objekt verschoben hat).
4. **Fertig:** Eine Szene, deren `summary.json` vollständig ist und mit denselben Einstellungen
   entstand (auch derselben GraspSim-Datei samt Zeitstempel), wird beim nächsten Lauf übersprungen.
   Mit anderen Einstellungen, nach einem neuen GraspSim-Lauf oder nach einem Stopp wird sie neu
   aufgenommen, ihre alten Episoden gelöscht. `--rerecord` (auf der Seite: **Fertige Szenen neu
   aufnehmen**) nimmt auch fertige Szenen neu auf und ersetzt ihre Episoden; welche, wählt
   `--indices`. Mit demselben `--seed` sind Objektwahl und Texturen dieselben wie zuvor.

```
<output_dir>/<aufstellung>/index.json                           alle Episoden der Aufstellung
<output_dir>/<aufstellung>/<szenenverzeichnis>/<szene>/summary.json
<output_dir>/<aufstellung>/<szenenverzeichnis>/<szene>/bag_<zeit>/   eine Episode
```

`--output_dir` ist `/share/demos`, also `DEMOS_DIR` aus `.env` auf dem Host; die Dateien gehören dem
Host-Benutzer (`SETUPS_UID`, wie die Aufstellungen).

Was dabei auffällt:

- **Was GraspSim bestanden hat, gelingt nicht immer.** In GraspSim werden die Objekte während der
  Anfahrt weggeschoben und erst um den offenen Greifer zurückgesetzt. Ein Griff, bei dem das Objekt
  so breit ist wie der offene Greifer, besteht dort; hier schiebt der Finger es weg, oder es rutscht
  beim Heben heraus (gesehen: das Rohr `pipe` mit dem Franka, die Finger nach dem Schließen 77 mm
  offen). Solche Griffe scheitern hier und werden ersetzt.
- **Das Kamerabild hängt einen Render hinterher:** Ein Render liefert das Bild des Renders davor
  (gemessen). Deshalb wird vor jedem aufgenommenen Schritt zweimal gerendert, das zweite Mal ohne
  Physikschritt (`world.render()`): Bild und gespeicherter Zustand gehören zum selben Zeitpunkt.
- **Die Handkamera sieht das gegriffene Objekt oft nicht mehr:** Sie sitzt laut Hand-Eye-Kalibrierung
  seitlich am Greifer, die Finger liegen knapp über dem oberen Bildrand. Die Zielmaske ist dann leer.

### GPU

`--gpu N` (Standard `GRASPSIM_GPU`, sonst 0) lässt Isaac Sims Renderer und Physik auf GPU N laufen,
gezählt wie in `nvidia-smi` (graspsims `gpu.py`, wie bei graspsim). Der Container bekommt alle
GPUs des Hosts. Auf der Seite stehen sie unter „GPU“ mit Name, Speicher und Belegung beim Laden;
mit nur einer GPU ist das Feld ausgegraut. Eine GPU, die der Container nicht hat, lehnt die API vor
dem Start ab.

### Licht

`--light_rig` (Standard `Default`) stellt das Licht so ein wie das Lighting-Menü des Viewports unter
„Light Rigs“ (Default, Grey Studio, Colored Lights; graspsims `light_rig.py`), für Szenenkamera und
Livestream gleichermaßen. `stage` lässt nur das Kugellicht der Bodenplatte an, wie es bisher war.
Jede Szene ist eine neue Stage, deshalb wird das Rig nach dem Aufbau jeder Szene neu gesetzt. Von
selbst tut Kit das bei den unbenannten Stages von Isaac Sim nicht (`defaultRigIgnorePattern "^anon:"`).
Mit Default ist das Bild deutlich heller (mittlere Helligkeit 163 statt 65, gemessen) und hat
Schatten. Das Rig gehört zu den Einstellungen der Szene: Mit einem Rig aufgenommene Szenen werden neu
aufgenommen, wenn es sich ändert; Szenen von vorher (Licht der Stage) gelten nur mit `stage` als
aufgenommen.

### Zufällige Texturen

Mit `--textures <Verzeichnis>` bekommt jedes Objekt der Szene ein zufälliges Bild aus dem
Verzeichnis (`.jpg`, `.jpeg`, `.png` direkt darin) statt seines eigenen Materials (`textures.py`),
einmal je Szene: Alle Episoden einer Szene sehen dieselben Texturen, die nächste Szene andere.
Gleicher `--seed` und gleiche Szene (nach Namen) ergeben dieselben Bilder, beim Aufbauen wie beim
Aufnehmen. Auf der Webseite steht dort `/share/textures`,
sobald `TEXTURES_DIR` aus `.env` Bilder enthält (im Container nur lesend als `/share/textures`
eingehängt); ein leeres Feld lässt die Objekte, wie sie sind.

- **Projektion:** Die Meshes der Objekte haben keine UV-Koordinaten. OmniPBR projiziert das Bild
  deshalb im Rahmen des Objekts (`project_uvw`, Objektraum), so dass es mit dem Objekt mitwandert.
  Ein Bild ist `--texture_size` groß (Standard 0,1 m) und wiederholt sich danach; Drehung und
  Verschiebung sind ebenfalls zufällig.
- **Gebunden** wird das Material stärker als die eigenen Materialien der Meshes
  (`strongerThanDescendants`); Tiefe und Zielmaske ändern sich dadurch nicht.
- **Erstes Bild:** Eine neue Textur erscheint im Kamerabild erst ab dem dritten gerenderten
  Physikschritt (gemessen). Deshalb wird beim Zurücksetzen vor jeder Episode jeder der 6 Schritte
  gerendert (vorher nur der letzte; damit zeigte das erste Bild noch die alten Texturen).
- **Was die Szene bekam**, steht in `meta` jeder Episode und in `summary.json`: `textures` (je
  Objekt Bild, Drehung, Verschiebung), in `meta` dazu `texture_source` (Verzeichnis, Zahl der
  Bilder, Größe).
- **Einstellungen:** Verzeichnis, Bildzahl und Größe gehören zu den Einstellungen der Szene. Eine
  Szene, die ohne Texturen aufgenommen wurde, wird beim ersten Lauf mit Texturen neu aufgenommen,
  ihre alten Episoden werden dabei ersetzt. Ohne Texturen bleibt alles wie bisher.

### Umfang

| Auflösung | Aufnahmerate | Episode (3–4 s) |
|---|---|---|
| 640×360 | 15 Hz | 8–12 MB (gemessen) |
| 1280×720 | 15 Hz | ≈ 38 MB (gemessen, eine Episode) |

Bilder sind je Frame mit gzip komprimiert. Die Größe wächst etwa mit der Pixelzahl und linear mit
der Aufnahmerate (`--record_hz`: 5, 6, 10, 12, 15, 20, 30, 60 – Teiler der 60 Hz der Physik).
`--resolution 640x360` behält Bildwinkel und Seitenverhältnis der echten Kamera.

`--resolution` gilt für alle Kameras (`640x360`) oder je Kamera (`cam94=224x224,fixed_1=640x360`,
der Name wie bei `--cameras`), beides auch zusammen: die genannten ihre, die übrigen die ohne Namen.
Leer, oder für eine Kamera, die nicht genannt ist: die Auflösung ihrer Datei. Die Seite stellt sie
unter „Aufnehmen mit“ neben jeder Kamera ein und zeigt an, wenn eine nur die Mitte ihres Bildes
sieht (anderes Seitenverhältnis). Eine eigene Auflösung einer Kamera gehört zu den Einstellungen
der Szene (`camera_resolutions` in `summary.json`); ohne eine bleiben schon aufgenommene Szenen
aufgenommen.

## Was eine Episode enthält

Ein ROS-2-Bag je Episode, seit 2026-12-16 **in derselben Form wie bei Demo-Aufnahme (Real)**
(`demo_dataset.py`, geschrieben ohne ROS von `ros_bag.py`):

```
bag_<JJJJMMTT_HHMMSS>/            UTC, wie der Recorder der echten Zelle
    metadata.yaml                 rosbag2 (Humble, Version 5, sqlite3)
    bag_<…>_0.db3
    grasp.json                    welcher Griff; unter "sim" die Beschreibung der Episode
```

Was für die echten Bags geschrieben ist, liest auch diese (`ros2 bag info`/`play`, `bag_to_npy`):
dieselben Topics, Typen, Kodierungen und Frames.

| Topic | Typ | Inhalt |
|---|---|---|
| `<kamera>/color/image_raw/compressed` | CompressedImage | Farbbild, JPEG mit Qualität 95 |
| `<kamera>/depth/image_raw/compressed` | CompressedImage | Tiefe (Abstand zur Bildebene), 16-Bit-PNG in mm; 0 = nichts getroffen oder außerhalb 50–5000 mm, wie beim Kamera-Dienst der echten Zelle |
| `<kamera>/color/camera_info`, `<kamera>/depth/camera_info` | CameraInfo | K der Szenenkamera in der Auflösung der Aufnahme, ohne Verzeichnung (`d` = 0) |
| `/joint_states` | JointState | die sechs Armgelenke in der Reihenfolge des echten Treibers, ohne `effort` |
| `/tcp_pose_broadcaster/pose` | PoseStamped | der TCP in `base` |
| `/robotiq_gripper/position`, `/Robotiq2FGripperRobotInputMsg` | Float32, Robotiq2FGripperRobotInput | Greiferposition 3 (offen, 50 mm) bis 230 (zu); `g_pr` der Befehl (0 auf, 255 zu), `g_obj` ob die Finger noch fahren (0) oder am Objekt stehen (2) |
| `/tf`, `/tf_static` | TFMessage | die Glieder des Arms und `base → tool0_controller`; einmal am Anfang die festen Frames und die Kameras |
| `/recording_stage` | String | leer: Anfahren, Schließen und Heben sind ein Skill |

`<kamera>` ist das Topic der echten Kamera aus ihrer Datei in `cameras/` (`"topic"`, z. B.
`/flange_camera/cam_419122270994`; ohne den Eintrag `/flange_camera/<name>` bzw. `/top_camera/<name>`).

Was nur die Simulation weiß, steht zusätzlich unter `/sim` – ein Programm für die echten Bags
übergeht es:

| Topic | Typ | Inhalt |
|---|---|---|
| `/sim/joint_target`, `/sim/tcp_target` | JointState, PoseStamped | das Ziel, das in diesem Physikschritt an die Antriebe ging, und der TCP, den es ergibt |
| `/sim/finger_joints` | JointState | die Fingergelenke (`Slider_1`, `Slider_2`) |
| `/sim/object_pose` | PoseStamped | das gegriffene Objekt in `base` – zur Auswertung, nicht als Eingabe einer Policy |
| `/sim<kamera>/target_mask/compressed` | CompressedImage | PNG, 255 auf dem gegriffenen Objekt (Instanzsegmentierung) |

**Zeit und Takt:** Die Bilder kommen mit `--record_hz`, alles andere mit jedem Physikschritt (60 Hz;
am echten Arm kommen die Gelenke mit 500 Hz, der Greifer mit 10 Hz). Die Zeitstempel sind die
Simulationszeit ab dem Beginn der Aufnahme; ein Bild hat genau den Stempel des Zustands, den es
zeigt. Der Zustand eines Schritts ist der, bevor sein Ziel kam.

**Posen** gelten wie am echten Roboter in `base` der UR-Steuerung (`base_link` um 180° um z gedreht,
beim Franka `panda_link0`). Die Sim-Kinematik trifft mit den Gelenkwinkeln eines echten Bags dessen
TCP auf 0,8 mm und 0,3° (2026-12-16). `tool0_controller` ist `tool0`, entlang z bis zum TCP verschoben und nicht mit dem
Greifer gedreht, wie der TCP am Pendant eingestellt ist. Er liegt zwischen den Fingerspitzen des
**simulierten** Greifers, 145 mm vor `tool0`; am echten sind es 151,8 mm.

**Greiferposition:** 3 ↔ 50 mm und 230 ↔ 0 mm zwischen den Fingerspitzen, geeicht an Griffen, die es
echt und in der Simulation gibt: Charger_1 73 (34,6 mm; in der Simulation 33,7), Plastik_6 213
(3,7 mm; 3,2).

`grasp.json` hat die Felder der echten Aufnahme (`task` die Aufstellung, `file` GraspSims Datensatz,
`object`, `name`, `rank` – der Rang im Pendant-Export bei `--grasp_order pendant`, sonst `null` –,
`tcp_pose`, `flange_pose`, `tcp_override` …; `null`, was es nur echt gibt). Unter `sim` beschreibt es
die Episode: Szene, Aufstellung (samt Inhalt), Roboter, Objekt (Name, Index, Modelldatei, Prim),
Trajektorie und Griff (Index in `trajectorys.json` und in der Griffdatei, aus der GraspSim plante:
`graspsim_files.grasps` – `grasps.hdf5`, beim UR5e `grasps_hand_e.hdf5`, wo die Szene sie hat),
GraspSims bestandener Test, Rutschen und Griffpose, Start-Gelenke und Startvarianz, `cameras` (die
erste ist die Hauptkamera; je mit `name`, `topic`, Intrinsik K, Auflösung, Hand-Eye), Basispose,
Tisch, Einstellungen der Aufnahme, Hub, wie weit andere Objekte verschoben wurden, mit `--textures`
die Texturen der Objekte.

Mit ROS lesen:

```bash
ros2 bag info bag_20261216_192341
ros2 run data_acquisition bag_to_npy bag_20261216_192341
```

Ohne ROS, nach aufgenommenen Schritten (`demo_recorder/` im `PYTHONPATH`; numpy und Pillow):

```python
from demo_dataset import Episode
with Episode("bag_20261216_192341") as e:
    rgb, depth, mask = e.rgb(0), e.depth(0), e.mask(0)      # Schritt 0 der Hauptkamera
    other = [e.rgb(0, name) for name in e.cameras]          # alle Kameras
    values = e.values()     # obs/joint_pos, obs/tcp_pose, obs/gripper_width, action/joint_pos, …
```

`values()` gibt die Posen im Basisrahmen `base_link` (x, y, z, qw, qx, qy, qz), die y-Achse des TCP in
Schließrichtung der Finger. Die Aktion von Schritt t ist das letzte Ziel vor Schritt t+1: wo der Arm
dann sein soll – und ist, gemessen auf höchstens 1,5° genau.

**Ältere Episoden** (Version 1 bis 3) sind je eine HDF5-Datei (`<objekt>_t<trajektorie>.hdf5`). Die
Episoden-Ansicht zeigt sie weiter (`demo_hdf5.py`). Ihre Szenen gelten als mit anderen Einstellungen
aufgenommen: Die nächste Aufnahme nimmt sie als Bags neu auf und löscht dabei die alten Dateien.

Woran die Policy erkennt, **welches** Objekt sie greifen soll: an der Zielmaske (für jedes Objekt,
auch unbekannte; am echten Roboter aus einem Segmentierungsmodell) oder am Objektnamen in
`grasp.json`.
Zum Prüfen, ob sie verallgemeinert, nach Szene bzw. Objektmodell trennen, nicht nach Episode.

## Auf der Webseite

Reiter **Demo-Aufnahme**. Oben die **Szenenleiste**: die Szenen des Szenen-Verzeichnisses, jede mit
einem Chip, was eine Aufnahme mit diesen Optionen dort täte (bereit · N Griffe, nichts
aufzunehmen, N Episoden schon aufgenommen, wird neu aufgenommen) bzw. während der Aufnahme
(wartet, nimmt auf, fertig, übersprungen), und darunter zur gewählten Szene die Objekte, GraspSims
Testergebnis und was schon aufgenommen ist (`POST /api/demo/scenes`, `demo_plan.overview`).

Hat die gewählte Szene Episoden auf der Platte, ist ihr Chip anklickbar (▶-Symbol) und öffnet das
Fenster **Episoden**: die Episoden der Szene (aus `summary.json`, Wahl oben, ‹ › blättert) und zu
jeder im selben Schritt
- **Farbbild** mit der Zielmaske (abschaltbar) und **Tiefe** in Farbe – logarithmische Skala, fest
  über die ganze Episode (Bereich daneben: 1. bis 99. Perzentil, höchstens wie die Kameravorschau);
  bei mehreren Kameras die gewählte (Knöpfe darüber; Bilder, Sichtpyramide und Punktwolke folgen ihr);
- **3D**: Tisch, Szene und Roboter wie in „Robot Config“, der Roboter an der Basispose der
  Episode in ihren Gelenkstellungen (`obs/joint_pos`), das gegriffene Objekt in der Farbe der Maske
  nach `obs/object_pose` bewegt (die anderen grau, wo die Szene sie hat), die Bahn des TCP (blau
  offen, orange nach dem Schließbefehl) und des Objekts, das Soll des TCP (`action/tcp_pose`), die
  Kamera als Sichtpyramide und auf Wunsch die Tiefe des Schritts als **Punktwolke** im Basisrahmen.
  Am UR5e hängt der Hand-E wie in Isaac Sim, die Finger nach den aufgezeichneten `Slider_1`/`Slider_2`
  (siehe „Hand-E auf der Seite“ im Haupt-README). (Das `tool0` des URDF der Seite liegt schon 0,145 m
  vor dem Flansch, am TCP – der aufgezeichnete `obs/tcp_pose` trifft es auf unter 0,1 mm; bei gedrehtem
  Greifer ist der TCP um `tcp_yaw` gegen es gedreht.) Der Hand-E ist so gedreht, wie die Aufstellung der
  Episode (`setup_definition`) ihn montiert;
- **Kurven** über die Zeit: Gelenkwinkel (Ist durchgezogen; Soll gestrichelt, eingetragen beim Zielschritt t+1), Soll −
  Ist (größte Gelenkabweichung), Öffnung des Greifers, Höhe von TCP und Objekt über dem Tisch und ihr
  Abstand; hinterlegt, wo der Greifer zu befohlen ist. Ein Klick in eine Kurve springt dorthin.

Abspielen mit 0,25× bis 2×, auf Wunsch in Schleife; Leertaste, ← →, Pos1, Ende. Mit **Alle Episoden**
folgt am Ende einer Episode gleich die nächste (vorausgeladen, ohne Pause), mit Schleife nach der
letzten wieder die erste; eine andere gewählt, spielt es dort weiter. Die API dazu liest
die Bags direkt, ohne Isaac Sim und ohne ROS (`api/demo_episodes.py`): `POST /api/demo/episodes` (die
Episoden einer Szene mit Aufstellung und Ausgabe-Verzeichnis des Formulars), `GET /api/demo/episode`
(Beschreibung und Werte), `GET /api/demo/episode/frame` (rgb, depth, mask eines Schritts als Bild)
und `GET /api/demo/episode/cloud` (Punktwolke, binär) – nur Episoden unter `/share`.

Der Papierkorb neben der Episodenwahl (oder die Taste Entf) **löscht die gezeigte Episode** nach
einer Rückfrage (`POST /api/demo/episode/delete`): ihren Bag, ihren Eintrag in `summary.json` – dort
unter `"deleted"` festgehalten, ihr Versuch in `"attempts"` mit `"deleted": true` – und in `index.json`
der Aufstellung. Die Szene gilt danach weiter als aufgenommen: Eine Aufnahme überspringt sie wie
zuvor, ersetzt die gelöschte Episode also nicht; erst eine, die die Szene neu aufnimmt (andere
Einstellungen, `--rerecord`), nimmt sie mit allen anderen wieder auf. Während die Aufnahme gerade bei
dieser Szene ist, lehnt die API ab (409) – sie schreibt `summary.json` nach jeder Episode neu.

**Echte Aufnahmen:** Dasselbe Fenster zeigt die Bags der Demo-Aufnahme (Real), dort über **Episoden
ansehen** geöffnet (`real_episode.py`, Haupt-README unter „Demo-Aufnahme (Real)“). Die API liest sie unter
`/share/demos_real` (`REAL_DEMOS_DIR`): `GET /api/demo/real/tasks` (die Ordner mit Bags),
`GET /api/demo/real/episodes?task=…` (die Bags einer Aufgabe, neueste zuerst) und
`POST /api/demo/real/episode/delete` (verschiebt einen nach `.trash/<Aufgabe>/`); Werte, Bilder und
Punktwolke kommen über dieselben Routen wie bei den simulierten.

Links **Aufbauen** (die oben gewählte Szene aufbauen und stillhalten), **Aufnehmen** (alle Szenen),
**Stopp** – eine laufende Episode wird verworfen, die Szene beim nächsten Mal neu aufgenommen. Dazu
der Fortschritt (Szenen, gespeicherte und gescheiterte Episoden, Szene, Objekt, Griff), was aufgebaut
wurde (Roboter, Standpunkt, Verschiebung der Szene, Basispose, Tisch, Objekte), die Karte **Roboter
am Tisch** und die Optionen von `demo_setup.py`, die der Aufnahme in einem eigenen Abschnitt. Rechts
zeigen Livestream, Farb- und Tiefenbild der Kamera (auch während der Aufnahme) und die Ausgabe.

Mit eingeschaltetem WebRTC-Livestream stürzt Isaac Sim beim Beenden ab (Segfault in
`simulation_app.close()`, `python.sh` endet mit Exit-Code 1), auch ohne Zuschauer und erst nachdem
alles geschrieben ist. `demo_setup.close` schaltet die Livestream-Erweiterungen deshalb vorher ab;
damit endet es mit 0. Falls Kit trotzdem einmal beim Beenden abstürzt: Eine Aufnahme, die
„finished“ gemeldet hat, gilt als fertig, mit einem Hinweis in der Ausgabe (`api/demo_job.py`);
fehlgeschlagen ist sie nur mit Traceback oder ohne dieses Ende.

Der Dienst läuft in einem eigenen Container (`graspit_demo_recorder`) mit graspsims Image. Wie
graspsim braucht er das Host-Netz für den Livestream. **Es kann nur eins von beiden streamen**: Die
Ports 8211 und 49100 sind fest. Wer starten will, während das andere streamt, bekommt eine Meldung.
`/share` ist dort beschreibbar eingehängt: Die Aufnahmen landen in `/share/demos`.

## Ohne Webseite

```
omni_python demo_setup.py --scene_paths /share/scenes_3 --setup ur5e_ecke --livestream webrtc   # erste Szene aufbauen
omni_python demo_setup.py --scene /share/scenes_3/scene_2 --robot ur5e                            # eine bestimmte
omni_python demo_setup.py --scene_paths /share/scenes_3 --setup ur5e_ecke --record --resolution 640x360
omni_python demo_setup.py --scene_paths /share/real_scenes --setup ur5_real_scene_with_cams --record --resolution cam94=224x224,cam96=224x224   # je Kamera
```

Mit `DEMO_PREVIEW_DIR=<ordner>` schreibt es dort laufend `rgb.png`, `depth.png` (eingefärbt) und
`camera.json` (Auflösung, Intrinsik K, Kamerapose, Tiefenbereich, die echte Kamera) – auch während
einer Aufnahme. Beim Start aus der Shell `PYTHONUNBUFFERED=1` setzen (die API tut es): Isaac Sim
beendet den Prozess beim Schließen, ohne gepufferte Ausgaben noch zu schreiben.

## Die echte Kamera

`cameras/realsense_1280x720.json` hält die Intrinsics der echten Kamera, wie pyrealsense2 sie
liefert (`rs.intrinsics`), ergänzt um `width` und `height`: Sie gelten nur für 1280×720. Eine
andere Kamera ist eine weitere Datei dort (Intrinsics, `hand_eye` und `collision` wie unten; die
Seite **Robot Config** listet sie nach ↻ und sagt, was einer fehlt). Eine Aufstellung nennt
ihre Kameras an der Hand (eine als `"camera"`, mehrere – bis zu vier – als `"cameras"`), jede nimmt
mit ihrer eigenen Datei auf. Der Dateiname ist der Name der Kamera, auch in den Episoden. Eine
Kamera neben dem Roboter kann ihre kalibrierte Pose unter `fixed_pose` mitbringen (siehe „Feste
Kameras“ unten).

Isaac Sim 2023.1 rendert eine Lochkamera mit quadratischen Pixeln, ohne Verzeichnung. Die
Szenenkamera übernimmt Auflösung, **fx** (bei Brennweite 2,4: horizontale Apertur = 1280 · 2,4 / fx
≈ 4,708, also ≈ 89° × 58° Sichtfeld) und den **Hauptpunkt**: Ihr Objektiv ist verschoben (USD
`horizontalApertureOffset`/`verticalApertureOffset`), bis die optische Achse das Bild dort trifft, wo
sie es bei der echten Kamera trifft. Getestet am 2026-11-13 mit `cam45.json` (448×448-Ausschnitt,
Hauptpunkt 65 bzw. 79 px neben der Mitte): Würfel an bekannten Stellen landen auf 0,4 px dort, wo das
echte K sie hinsetzt; ohne Verschiebung lägen sie 6–7° daneben. Was bleibt, gleichen die **echten
Bilder** aus – ein Remap pro Bild auf das K der Szenenkamera:

| | echte Kamera | Szenenkamera | Unterschied |
|---|---|---|---|
| fx / fy | 652,51 / 650,64 | 652,51 / 652,51 | 0,29 % (≤ 1 px am Rand) |
| Hauptpunkt | 631,13 / 358,95 | 631,13 / 358,95 | keiner |
| Verzeichnung | k1, k2, p1, p2, k3 | keine | bis ≈ 8 px am Rand (cam01/cam45 bei 448×448: ≤ 4 px) |

```python
import cv2, json, numpy as np
cam = json.load(open("camera.json"))           # aus DEMO_PREVIEW_DIR
real = cam["real_camera"]
K_real, dist = np.array(real["intrinsics"]), np.array(real["coeffs"])   # k1, k2, p1, p2, k3
K_sim = np.array(cam["intrinsics"])
width, height = cam["resolution"]
map1, map2 = cv2.initUndistortRectifyMap(K_real, dist, None, K_sim, (width, height), cv2.CV_32FC1)
rgb = cv2.remap(rgb, map1, map2, cv2.INTER_LINEAR)
depth = cv2.remap(depth, map1, map2, cv2.INTER_NEAREST)  # Tiefe nicht interpolieren
```

Die Tiefe der echten Kamera vorher auf das Farbbild ausrichten (`rs.align(rs.stream.color)`),
dann gelten dieselben Intrinsics für sie. `--resolution` kleiner, z. B. 640x360, behält Bildwinkel
und Seitenverhältnis (K halbiert sich, der Hauptpunkt mit); der Remap oben skaliert die echten Bilder
gleich mit. Ein anderes Seitenverhältnis, z. B. quadratisch 224x224, nimmt die Mitte des Bilds der
echten Kamera (aus 1280×720 die mittleren 720×720, fx = 652,51 · 224/720 ≈ 203,0; Sichtfeld ≈ 58° ×
58° statt 89° × 58°; der Hauptpunkt rückt mit diesem Ausschnitt). Der Remap oben schneidet aus den
echten Bildern denselben Teil aus. Hat die echte Kamera schon das Seitenverhältnis (cam01/cam45:
448×448 → 224×224), genügt es, ihr Bild zu verkleinern; das Entzerren ist dann der ganze Remap.
Ob die Koeffizienten stimmen, zeigt eine gerade Kante am Bildrand: Nach dem Remap ist sie gerade.

### Hand-Eye-Kalibrierung

Unter `topic` steht, wo die echte Kamera veröffentlicht (`/flange_camera/cam_419122270994`); die
Episoden haben ihre Bilder unter denselben Topics.

Unter `hand_eye` steht in derselben Datei, wo die echte Kamera an der Hand sitzt: `position`
[m] und `orientation_xyzw` ihres **optischen Rahmens** (OpenCV: x rechts, y unten, z
Blickrichtung) im **Flansch-Rahmen** des Roboters (z aus dem Flansch heraus) – beim UR5e `tool0`
mit TCP 0, beim Franka `panda_link8`. Eine Kamera an der Hand der Aufstellung hängt als
Kind-Prim genau dort am Flansch-Link (Isaacs Kameraachsen `ros`) und fährt mit dem Arm mit.

Beim UR5e sitzt sie damit 9 cm neben der Flanschachse und 8 cm unter dem Flansch, seitlich am
Gehäuse des Hand-E (es reicht bis 0,105 m unter `tool0`, die Finger bis 0,152 m), um 10° zur
Greiferachse geneigt. In der Startpose hängt sie 0,33 m über dem Tisch. Die Finger liegen knapp
über dem oberen Bildrand; sie öffnen in der Simulation entlang `tool0`-y, also auf die Kamera zu.
Ob die Drehung des Greifers um die Flanschachse der echten entspricht, zeigt das echte Bild.

Die Kalibrierung gilt für den echten Roboter; beim Franka sitzt die Kamera nur relativ zum Flansch
genauso.

### Feste Kameras

Eine Aufstellung kann außerdem bis zu vier **feste Kameras** haben – Kameras, die neben dem Roboter
stehen, auch solche, die es am echten Roboter (noch) nicht gibt (`graspsim/setups.py`:
`fixed_cameras`, auf der Seite „Robot Config“ → „Feste Kameras“):

```json
"fixed_cameras": [{"name": "uebersicht", "file": "realsense_1280x720.json",
                   "position": [1.1, 0.0, 0.7], "orientation_xyzw": [-0.658, -0.658, 0.258, 0.258],
                   "scatter": {"position": 0.02, "angle": 3.0}}]
```

- `name`: ihr Name in den Episoden, unter allen Kameras der
  Aufstellung nur einmal. `file`: eine Datei in `cameras/`, deren Intrinsics sie hat (`hand_eye` und
  `collision` zählen hier nicht). Hat die Datei eine kalibrierte Pose neben dem Roboter, übernimmt die
  Seite sie beim Auswählen der Datei (und mit „Pose aus Datei“ noch einmal, etwa nach einer anderen
  Roboterdrehung) – in der Datei so:

  ```json
  "fixed_pose": {"frame": "ur_base", "position": [0.877, 0.453, 0.657],
                 "orientation_xyzw": [-0.466, -0.782, 0.365, 0.198]}
  ```

  `frame`: `ur_base` (die „base“ der UR-Steuerung), `base_link` oder `world` (der Rahmen der
  Aufstellung, siehe unten). Die Aufnahme selbst liest die Pose nur aus der Aufstellung, nicht aus
  der Datei: Eine neue Kalibrierung in der Datei gilt erst, wenn die Seite sie übernimmt und die
  Aufstellung gespeichert wird.
- `position`, `orientation_xyzw`: ihr optischer Rahmen (OpenCV: x rechts, y unten, z Blick) **vom
  Roboterursprung aus in Weltachsen** – Ursprung `base_link` auf der Tischplatte, Achsen x, y, z die
  der Welt (des Tischs), nicht mit `robot_yaw` gedreht. Die Kamera wandert also mit dem Roboter, auf
  welchem Tisch er in einer Szene auch steht, dreht sich aber nicht mit, wenn er anders schaut. Eine
  kalibrierte Pose kommt nur über die Kameradatei (`fixed_pose` oben): eine in `base_link` (URDF)
  oder in der „base“ der UR-Steuerung (`base_link` um 180° um z gedreht, wie die Posen in den Episoden) dreht die Seite mit der eingestellten Roboterdrehung in Weltachsen. Ohne eine
  stellen die Regler der Seite die Kamera hin.
- `scatter`: je Szene wird die Kamera zufällig um bis zu `position` [m] verschoben (gleichverteilt in
  der Kugel) und um bis zu `angle` [°] um eine zufällige Achse gedreht – gegen Kalibrierfehler oder
  eine neu aufgestellte Kamera (`fixed_camera.py`). Gleich für denselben `--seed`, dieselbe Szene
  (nach ihrem Namen) und dieselbe Kamera, auch beim bloßen Ansehen. Die `grasp.json` jeder Episode hat unter
  `sim.cameras[i].fixed` die Pose wie angegeben, wie gestreut und den Versatz (`frame`:
  `robot_origin_world_axes`); `/tf_static` hat sie in `base`, also mit dem Roboter gedreht.

Die Demo-Aufnahme nimmt mit ihnen auf (`--cameras`: `all` oder ihre Namen), nach den Kameras an der
Hand – die erste Kamera bleibt die Hauptkamera. **GraspSim kennt sie nicht:** Es plant
nicht um sie herum, und sie gehören nicht zu dem, wofür seine Ausgabe gemacht ist (`Setup.to_dict()`
lässt sie weg, `Setup.describe()` hat sie). Eine feste Kamera hinzufügen oder ändern lässt GraspSim
also nicht neu planen; die Demo-Aufnahme nimmt die Szenen aber neu auf (ihre Einstellungen haben die
festen Kameras). Steht eine Kamera im Arbeitsraum, kann der Arm durch sie hindurch fahren.

### Kollision: Gehäuse und Halterung

Damit GraspSims Trajektorien die Kamera nicht durch Objekte fahren, nennt die Aufstellung sie
(`"camera": "realsense_1280x720.json"` oder mehrere als `"cameras": [...]`, auf der Seite
„Robot Config“ → „Kameras an der Hand“), und jede Datei sagt unter `collision`, was der Planer
freihalten muss (`graspsim/camera_mount.py`, alle Kameras als ein Glied am Flansch):

```json
"collision": {
  "body_size": [0.042, 0.042, 0.023],
  "body_center": [0.0, 0.0, -0.0078],
  "mount_width": 0.04,
  "margin": 0.01
}
```

Alles in Metern: `body_size` ist das Gehäuse entlang der Achsen des optischen Rahmens,
`body_center` seine Mitte in diesem Rahmen, `mount_width` die Breite der Halterung und `margin` der
Rand, den der Planer um beides zusätzlich freihält. Die Sphären folgen daraus und aus `hand_eye`;
von Hand ist nichts zu pflegen.

Die Werte in `realsense_1280x720.json` sind die einer RealSense D405 (42 × 42 × 23 mm laut Händlern;
die Scheibe 3,7 mm vor dem optischen Ursprung laut einem Forumsbeitrag, das Datenblatt selbst lag
nicht vor). Der Ursprung liegt beim D405 im linken Sensor, 9 mm neben der Gehäusemitte; zu welcher
Seite, ist nicht geprüft. Deshalb steht `body_center` in x auf 0 und `margin` auf 10 mm, das deckt
beide Seiten ab. Am echten Aufbau nachgemessen darf der Rand kleiner werden, das lässt mehr Griffe
zu. Die Halterung ist eine Annahme von etwa 40 mm Breite, die gerade Linie von der Kamera zum
Greifer ebenfalls: Läuft die echte Halterung anders, deckt die Reihe sie nicht ganz ab.

## Aufbau

| Datei | Inhalt |
|---|---|
| `demo_setup.py` | Optionen (argparse), Isaac Sim starten, Szene aufbauen; ohne `--record` stillhalten mit Kamera-Vorschau, mit `--record` die Szenen nacheinander aufnehmen |
| `demo_plan.py` | Welche Objekte und Griffe eine Aufnahme nimmt, wohin sie schreibt, ob eine Szene schon aufgenommen ist – ohne Isaac |
| `recording.py` | Eine Episode in Isaac Sim: zurücksetzen, anfahren, schließen, heben, aufnehmen |
| `demo_dataset.py` | Eine Episode als ROS-Bag schreiben und lesen – ohne Isaac, ohne ROS |
| `ros_bag.py` | rosbag2-Ordner (sqlite3) und CDR-Nachrichten lesen und schreiben – nur Standardbibliothek |
| `demo_hdf5.py` | Episoden von vor dem 2026-12-16 (HDF5) lesen |
| `real_episode.py` | Bags der Demo-Aufnahme (Real) für die Episoden-Ansicht lesen |
| `../graspsim/scene_list.py`, `../graspsim/grasp_results.py` | Szenen in graspsims Reihenfolge, GraspSims Ergebnisse lesen – mit graspsim geteilt, ohne Isaac |
| `../graspsim/setups.py`, `../graspsim/placement.py` | Aufstellungen und wo der Roboter am Tisch steht – mit graspsim geteilt, ohne Isaac |
| `scene_setup.py` | Tisch und Objekte aus der `scene.yaml`, Physik wie graspsim |
| `robot_specs.py` | Franka und UR5e + Hand-E als Daten: Startpose (Gelenknamen), Abstand zu den Tischkanten, Kollisions-Prims, Lula-Dateien (Original) – ohne Isaac |
| `robots.py` | Aufbau der Roboter in Isaac Sim |
| `scene_camera.py` | Szenenkamera, Ansichten, Farb- und Tiefenbild mit Zielmaske, Export der Vorschau |
| `fixed_camera.py` | Pose einer festen Kamera der Aufstellung in einer Szene, mit ihrer Streuung – ohne Isaac |
| `real_camera.py`, `cameras/` | Intrinsics der echten Kamera, Auflösung der Szenenkamera – ohne Isaac |
| `api/` | HTTP-API für die Webseite (Standardbibliothek, auf Isaacs Python), wie `graspsim/api/` |

Zwei Dinge, die nicht offensichtlich sind:

- **UR5e-Startpose:** In graspsims Pose hängt der Hand-E nur etwa 8 cm über dem Tisch. Hier sitzt
  tool0 0,42 m vor und 0,42 m über der Basis, der Greifer zeigt senkrecht nach unten (nachgerechnet
  mit der UR-DH-Kinematik). Das Schultergelenk ist so gedreht, dass das wie beim Franka auf der
  +x-Achse der Basis liegt.
- **Intrinsik:** `Camera.get_intrinsics_matrix()` rechnet in Isaac Sim 2023.1 ein falsches fy (die
  vertikale Apertur mit Breite/Höhe statt Höhe/Breite). `camera.json` berechnet K deshalb selbst,
  mit fx = fy.

Der Tisch aus `/share/assets/table` erscheint grau-spiegelnd: Seine Texturen fehlen
(`[UsdToMdl] … can not be found` im Log).
