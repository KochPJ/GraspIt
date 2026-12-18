# GraspIt – Weboberfläche für Grasp Sampler, GraspSim, Demo-Aufnahme (Sim und Real) und Registrierung

Eine Webseite mit diesen Reitern:

- **Grasp Sampler** – die Optionen von `main.py` als Formular, Sampling im Browser starten und
  stoppen, jede Szene in 3D mit ihren Griffen, die schon erscheinen, während der Sampler sie findet.
- **GraspSim** – die Optionen von `graspsim.py` als Formular, die Simulation in Isaac Sim starten
  und stoppen und live im Browser verfolgen (WebRTC-Livestream, wie in Isaac Sims
  `standalone_examples/api/omni.isaac.kit/livestream.py`).
- **Robot Config** – die **Aufstellungen** (`setups/<name>.json`): welcher Roboter, wohin er blickt,
  wo am Tisch er steht, seine Startpose, Greifer, Anfahrt und die Kameras an der Hand – in 3D im Browser eingestellt,
  mit dem Bild jeder Kamera (die Kamera-Configs aus `demo_recorder/cameras/` zum Anhaken), und die Karte
  **Kollisionssphären (cuRobo)** öffnet den Sphären-Editor. GraspSim und Demo-Aufnahme wählen die
  Aufstellung über ihre Option „Aufstellung“ (siehe [Aufstellungen](#aufstellungen-demo-aufnahme--graspsim)).
- **Demo-Aufnahme (Sim)** – Greif-Demonstrationen (Policy Learning) in Isaac Sim: Franka oder UR5e fest
  auf dem Tisch, die Kameras der Aufstellung mit Farb- und Tiefenbild (alle oder die gewählten), im
  Livestream und als Kamerabilder auf der Seite. **Aufnehmen** fährt in jeder Szene des
  Szenen-Verzeichnisses GraspSims beste Griffe ab – anfahren, greifen, heben als ein Skill – und
  speichert jede Episode als ROS-Bag, in derselben Form wie die Demo-Aufnahme (Real). GraspSim plant
  und testet die Griffe mit derselben Aufstellung.
- **Demo-Aufnahme (Real)** – Demonstrationen am echten UR5e als ROS-Bags, wie im Reiter „Data
  acquisition“ der data_acquisition-GUI aus `~/cali_demo`: Aufgabe (Topics, Phasen, Wegpunkte),
  Aufnahme starten/beenden, Phasen während der Aufnahme. Mit Greifposen aus GraspSims
  Pendant-Export einer registrierten Szene fährt „Aufnahme starten“ jedes Objekt an und nimmt je
  Objekt einen Bag auf (siehe [Demo-Aufnahme (Real)](#demo-aufnahme-real)).
- **Registrierung** – am echten UR5e: Live-Kamera, Freedrive, Trajektorie aufnehmen und mit einem
  Foto je Pose abfahren, Greifposen anfahren und eine Aufnahme an die RegistrationPipeline
  (SAM-6D, dann Isaac Sim) geben. Das ist der frühere Reiter „Kalibrierung“ aus `~/cali_demo`
  (siehe [Registrierung](#registrierung)).

Wie beim Grasp Sampler stehen auch bei GraspSim und Demo-Aufnahme oben die Szenen des
Szenen-Verzeichnisses, mit ihrem Stand je Szene.

Welche Tests GraspSim nach dem Schließen mit jedem Griff macht – Heben, dann z. B. Linear, Pendel,
Halten, Drehen am TCP, Sinus-Schütteln –, ist ein **Testsatz** (`test_sets/<name>.json`): Die Karte
**Tests nach dem Schließen** stellt ihn ein, mit 3D-Vorschau der Bahnen und Probelauf in Isaac Sim
(siehe [Testsätze](#testsätze-tests-nach-dem-schließen)).

In GraspSim und Demo-Aufnahme öffnet die Karte **Kollisionssphären (cuRobo)** den Sphären-Editor:
der Roboter der Seite aus seinem URDF mit den Kollisionssphären seiner cuRobo-Config – im Browser,
ohne Isaac Sim. Sphären verschieben, hinzufügen, Radius ändern, löschen und zurück in die Config
schreiben (siehe [Kollisionssphären](#kollisionssphären-curobo)).

Fünf Dienste, dazu im Profil `registrierung` der Roboter-Stack, eine `docker-compose.yml`:

```
GraspIt_web/
├── docker-compose.yml   # web + grasp_sampler + graspsim + demo_recorder + robot_spheres (+ Profil registrierung)
├── .env.example         # Vorlage für .env: Pfade, Ports, GPU
├── web/                 # die Seite (React/MUI/three.js) hinter nginx – der einzige Port nach außen
├── grasp_sampler/       # der Grasp Sampler (sampler/) und seine HTTP-API (api/)
├── graspsim/            # graspsim (Kopie von ~/git/OptiSim/graspsim) und seine HTTP-API (api/)
├── demo_recorder/       # das Demo-Setup (demo_setup.py) und seine HTTP-API (api/)
├── setups/              # die Aufstellungen, geschrieben von der Seite Robot Config
├── test_sets/           # GraspSims Testsätze (Tests nach dem Schließen), geschrieben von der GraspSim-Seite
├── robot_spheres/       # die Robot-Configs von cuRobo und graspsim für den Sphären-Editor (api/), Sicherungen (backups/)
├── registrierung/       # Backend von Registrierung und Demo-Aufnahme (Real), Roboter-Stack (einst Kopie von ~/cali_demo/modules), calib_data/, labels/
└── registration_pipeline/ # die RegistrationPipeline (SAM-6D + Isaac-Sim-Check), Kopie von ~/RegistrationPipeline, ~/Registration und den eigenen Dateien aus ~/OptiSim/isaacsim
```

```
 Browser ──:8080──▶ web (nginx) ─┬─ /api/sampler/*  ─▶ grasp_sampler:5050  (Compose-Netz)
                                 ├─ /api/spheres/*  ─▶ robot_spheres:5070  (Compose-Netz)
                                 ├─ /api/graspsim/* ─▶ host:8300 ─▶ graspsim (Host-Netz, GPU)
                                 ├─ /api/demo/*     ─▶ host:8301 ─▶ demo_recorder (Host-Netz, GPU)
                                 ├─ /api/registrierung/* ─▶ host:8302 ─▶ registrierung (Host-Netz, ROS 2)
                                 └─ /streaming/*, /livestream/js/* ─▶ host:8211 (Kit, Stream-Client)
 Browser ──:49100, Medien-Ports──────────────▶ graspsim oder demo_recorder (WebRTC-Stream)
```

## Starten

```bash
cd GraspIt_web
cp .env.example .env                 # einmalig: SCENES_DIR, ASSETS_DIR, DEMOS_DIR, ISAAC_CACHE_DIR, CUROBO_CONTENT_DIR, ...
docker compose up -d --build
```

Dann im Browser <http://localhost:8080> öffnen (bzw. `http://<rechner>:8080`, Port: `WEB_PORT`).

```bash
docker compose ps                    # alle vier Container
docker compose logs -f graspsim      # Log eines Dienstes
docker compose down                  # stoppen (eine laufende Simulation bekommt vorher Ctrl+C)
docker compose up -d --build web     # nach Änderungen in web/
docker compose up -d --build grasp_sampler   # nach Änderungen in grasp_sampler/sampler oder api/
docker compose up -d --build robot_spheres   # nach Änderungen in robot_spheres/api/
docker compose restart graspsim      # nach Änderungen in graspsim/api/ (graspsim/ ist gemountet)
docker compose restart demo_recorder # nach Änderungen in demo_recorder/api/ (ebenfalls gemountet)
```

Das graspsim-Image (`graspsim:latest`, Isaac Sim 2023.1.0-hotfix.1 + cuRobo) baut Compose aus
`graspsim/docker/dockerfile` – dasselbe Image wie `graspsim/docker/build_docker.sh`. Ist es schon
da, kommt der Build komplett aus dem Cache; der allererste Build dauert lange. demo_recorder
nutzt dasselbe Image.

### Auf einem anderen Rechner (ohne Roboter)

Was mit dem Roboter und der Registrierung zu tun hat (Profil `registrierung`,
`registration_pipeline/`), läuft nur auf dem Roboter-PC. Alles andere – Grasp Sampler, GraspSim,
Demo-Aufnahme (Sim), Robot Config, Sphären-Editor – läuft auf jedem Rechner mit NVIDIA-GPU, Treiber
und NVIDIA Container Toolkit:

1. **Share** – Szenen, Modelle, Texturen, Demos (`SCENES_DIR`, `ASSETS_DIR`, `TEXTURES_DIR`,
   `DEMOS_DIR`).
2. **graspsim-Image** – `graspsim:latest` muss schon da sein: Sein Basis-Image
   `nvcr.io/nvidia/isaac-sim:2023.1.0-hotfix.1` liefert NVIDIA nicht mehr aus (geprüft 2026-12-18,
   alle 2023.1-Versionen fehlen), `graspsim/docker/dockerfile` lässt sich also nicht neu bauen.
   Übertragen: `docker save graspsim:latest | gzip > graspsim.tar.gz`, dort
   `docker load < graspsim.tar.gz`. Das Image des Roboter-PCs ist vom 2026-06-11, ID
   `sha256:a7f9c42ed30b…` (`docker image inspect graspsim:latest --format '{{.Id}}'`). **Auf dem
   Roboter-PC weder `graspsim:latest` noch `nvcr.io/nvidia/isaac-sim:2023.1.0-hotfix.1` löschen**
   (auch kein `docker image prune -a`) – es gibt sie sonst nirgends mehr.
3. **cuRobo** für den Sphären-Editor (seine URDFs) –
   `git clone --branch v0.7.6 https://github.com/NVlabs/curobo.git`, dieselbe Version wie im
   graspsim-Image, und `CUROBO_CONTENT_DIR=<klon>/src/curobo/content`.
4. **`.env`** – `cp .env.example .env`: die Share-Pfade, `ISAAC_CACHE_DIR` (ein beliebiger Ordner),
   `CUROBO_CONTENT_DIR`; ohne lokalen Nucleus `OMNI_SERVER` auf NVIDIAs Cloud (siehe Tabelle).
   `COMPOSE_PROFILES` nicht setzen.
5. **Starten ohne `--build`** – `docker compose up -d` baut web, grasp_sampler und robot_spheres und
   nimmt für graspsim und demo_recorder das vorhandene Image. `docker compose up -d --build` ohne
   Dienstnamen würde graspsim neu bauen wollen und abbrechen; nach Änderungen also nur den Dienst
   bauen (`docker compose up -d --build web` usw., siehe oben).

### Einstellungen (`.env`)

| Variable | Standard | Wofür |
|---|---|---|
| `SCENES_DIR` | – (Pflicht) | Die Szenen-Verzeichnisse (`scenes_3/scene_0/scene.yaml` …), in allen drei Containern `/share`. Die Seiten bieten sie zur Auswahl an. Hier: `/mnt/data/share` mit `scenes`, `scenes_3`, `scenes_4`, `scenes_5`, `scenes_test` |
| `ASSETS_DIR` | – (Pflicht) | Die Modelle, die die `scene.yaml` nennen (`/share/assets/<id>/<id>.usd`), in allen drei Containern `/share/assets` |
| `DEMOS_DIR` | – (Pflicht) | Die Demo-Aufnahmen, in demo_recorder `/share/demos` (Standard von „Ausgabe-Verzeichnis“) |
| `ISAAC_CACHE_DIR` | – (Pflicht) | Isaac Sims Caches/Logs/Config auf dem Host, wie `~/docker/isaac-sim` der graspsim-Docker-Skripte (geteilte Shader-Caches: Start in unter einer Minute statt 3–5 Minuten). Der Shader-Cache des NVIDIA-Treibers gilt nur für eine Treiberversion: Nach einem Treiber-Update (auch einem automatischen) kompiliert der erste Lauf neu. Die Compose hebt das Größenlimit des Treibers auf (`__GL_SHADER_DISK_CACHE_SIZE`), sonst speichert er bei vollem Ordner nichts mehr |
| `WEB_PORT` | `8080` | Port der Webseite |
| `SAMPLER_UID` / `SAMPLER_GID` | `1000` | User, als der der Sampler schreibt |
| `GRASPSIM_GPU` | `0` | Vorgabe-GPU für Isaac Sim (Index aus `nvidia-smi`), bei graspsim und demo_recorder. Beide Container bekommen alle GPUs des Hosts; hat er mehrere, wählt man auf der GraspSim- und der Demo-Seite unter „GPU“ eine je Lauf (`--gpu`) |
| `GRASPSIM_API_PORT` | `8300` | Port der graspsim-API auf dem Host |
| `GRASPSIM_STREAM_HOST` | leer | Adresse, unter der Browser den Stream erreichen (graspsim und demo_recorder); leer = Adresse der Seite (wenn IP) bzw. die des Standard-Interfaces |
| `TEXTURES_DIR` | leer | Bilder für zufällige Texturen auf den Objekten einer Demo-Aufnahme, in den Containern nur lesend als `/share/textures`; die Seite trägt es dann unter „Texturen“ ein. Leer: `demo_recorder/textures/` (ohne Bilder: die Objekte behalten ihre Materialien) |
| `DEMO_API_PORT` | `8301` | Port der demo_recorder-API auf dem Host (demo_recorder nutzt außerdem `GRASPSIM_GPU` und `ISAAC_CACHE_DIR`) |
| `CUROBO_CONTENT_DIR` | – (Pflicht) | `content/` des cuRobo, dessen Kollisionssphären der Editor zeigt und schreibt – hier das der lokalen Isaac-Sim-Installation, `…/isaac-sim-2023.1.0-hotfix.1/curobo/src/curobo/content`. robot_spheres liest `configs/robot/` und `assets/` (nur lesend) und schreibt als `SAMPLER_UID`/`SAMPLER_GID` |
| `OMNI_SERVER` | leer | Woher Isaac Sim die Roboter-USDs (Franka, UR5e-Arm) nimmt (`graspsim/assets_root.py`, wie Isaacs `runapp.sh`). Leer: vom lokalen Nucleus (`omniverse://localhost/NVIDIA/Assets/Isaac/2023.1.0`), wo einer läuft, sonst aus NVIDIAs Cloud – dieselben Dateien. Auf einem Rechner ohne Nucleus auf die Cloud setzen (`http://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/2023.1.0`), sonst sucht Isaac bei jedem Roboteraufbau erst etwa 2 Minuten den Nucleus. Den Hand-E bringt graspsim selbst mit (`graspsim/assets/robotiq_hand_e/`) |
| `OMNI_USER` / `OMNI_PASS`, `ACCEPT_EULA`, `PRIVACY_*` | wie in den Docker-Skripten | Isaac Sim; der Login gilt nur einem lokalen Nucleus, nötig ist keiner |

## web

`web/` ist die Seite: React + MUI, three.js für die 3D-Ansichten des Samplers und des
Sphären-Editors. Das Dockerfile baut sie mit Node und liefert sie mit nginx aus; nginx leitet
`/api/sampler/*` an den Sampler, `/api/spheres/*` an robot_spheres, `/api/graspsim/*` an graspsim,
`/api/demo/*` an demo_recorder und die Anfragen des Livestream-Players an Kit weiter
(`web/nginx/default.conf.template`). Welcher Reiter offen ist,
steht im URL-Hash (`#/sampler`, `#/graspsim`, `#/demo`); jeder Reiter zeigt den Zustand seines
Dienstes (läuft / fertig / fehlgeschlagen / nicht erreichbar), auch wenn gerade ein anderer offen
ist.

GraspSim und Demo-Aufnahme teilen sich, was für jedes Isaac-Sim-Skript gleich ist: das Formular aus
den argparse-Optionen des Skripts, Status-Abfrage und Start/Stopp (`hooks/useIsaacJob.js`), den
Livestream und die Ausgabe (`components/isaac/`).

```
web/src/
├── App.jsx                       # Kopfzeile mit den drei Reitern
├── pages/SamplerPage.jsx         # Grasp Sampler
├── pages/GraspsimPage.jsx        # GraspSim
├── pages/DemoPage.jsx            # Demo-Aufnahme (Sim)
├── pages/DemoRealPage.jsx        # Demo-Aufnahme (Real); Bedienteile in components/demoReal/
├── api/                          # client.js, sampler.js, graspsim.js, demo.js, spheres.js
├── hooks/useIsaacJob.js          # Optionen, Status, Start/Stopp eines Isaac-Sim-Dienstes
├── hooks/useSphereEdits.js       # die bearbeiteten Sphären mit Rückgängig/Wiederholen
├── components/                   # Sampler: OptionsPanel, RunPanel, SceneViewer, ...; LogText (alle)
├── components/isaac/             # ArgparseOptionsPanel, LivestreamPanel, OutputCard, SceneBar
├── components/graspsim/          # GraspsimRunPanel, GraspsimOptionsPanel, EnvGridCard, ObjectStatusCard
├── components/demo/              # DemoRunPanel, DemoOptionsPanel, CameraPanel, PlacementCard/-Dialog,
│                                 # EpisodeDialog + EpisodePlot (aufgenommene Episoden ansehen)
├── hooks/                        # useIsaacJob (Formular + Status), useSceneList (Szenenleiste)
├── components/spheres/           # SphereEditorCard, SphereEditorDialog, SpherePanels
└── lib/                          # viewport.js, sceneRenderer.js, previewRenderer.js, storage.js,
                                  # robotRenderer.js, urdf.js, spheres.js (Sphären-Editor),
                                  # sceneStatus.js (Chips der Szenenleisten),
                                  # episodes.js + episodeRenderer.js + episodeSources.js (Episodenansicht, Sim und Real)
web/public/livestream/index.html  # der Livestream-Player (Kits kit-player.js in eigener Seite)
web/public/models/hand_e.json     # der Robotiq Hand-E für die 3D-Ansichten (web/scripts/export_hand_e.py)
```

## GraspSim

### Oberfläche

- **Optionen (graspsim.py)** – alle argparse-Optionen von `graspsim.py` mit Standardwerten und
  Hilfetexten, beim Start der API aus dessen Parser gelesen: eine neue Option in `graspsim.py`
  erscheint ohne Änderung an der Seite. `--robot` und `--livestream` als Auswahl, `-r` mit den
  Configs aus `graspsim/robot_configs/` (oder ein eigener Pfad). Pfade gelten im Container:
  `/share` ist `SCENES_DIR` (die Szenen-Verzeichnisse stehen zur Auswahl), relative Pfade beginnen in `graspsim/`. Szenen-Verzeichnis und
  Robot-Config werden vor dem Start geprüft – besser als nach Isaac Sims Startzeit, ebenso jeder
  Zahlenwert (z. B. `--max_env` ab 1).
  Darunter `--max_env` (Umgebungen nebeneinander, `MAX_ENV`) und `--controller_batch_size`
  (Griffe pro cuRobo-Batch, `CONTROLLER_BATCH_SIZE`), „Bild alle N Physikschritte“
  (`--render_every`: leer = jeder Schritt mit Livestream oder Fenster, sonst jeder 10. – die Tests
  brauchen keine Bilder, ohne sie testet GraspSim etwa 1,5- bis 2-mal so schnell; dazu schreibt
  PhysX keine Körpergeschwindigkeiten mehr ins USD, noch einmal 15–19 % mehr Griffe pro Minute,
  und der Observer liest alle Umgebungen gebündelt und setzt die TCP-Markierungen nur für ein
  Bild, noch einmal rund 40 %, siehe `graspsim/README.md`) und zwei aufklappbare Abschnitte mit cuRobos
  Planer-Einstellungen unter ihren cuRobo-Namen: **MotionGenConfig** (`load_from_robot_config`)
  und **MotionGenPlanConfig**. Der Kopf jedes Abschnitts zählt, wie viele Werte vom Standard
  abweichen. Standard ist überall, was im Code fest stand (siehe unten).
- **Szenenleiste** (oben, wie beim Grasp Sampler) – die Szenen von Szenen-Verzeichnis und
  -Indizes in der Reihenfolge, in der graspsim sie abarbeitet (`graspsim/scene_list.py`, auch
  `get_scene_paths` nutzt es). Der Chip je Szene: während eines Laufs wartet / läuft / fertig,
  sonst **fertig** (ein Lauf mit diesen Optionen überspringt sie – dieselbe Prüfung wie
  `graspsim.py`, `scene_done`), **getestet, andere Optionen**, **nur geplant** oder **offen** –
  mit „Fertige Szenen neu planen“ jede Szene mit Trajektorien oder Ergebnissen **wird neu geplant**,
  mit „Fertige Szenen neu testen“ jede fertige **wird neu getestet**. Zur
  gewählten Szene: wie viele Griffe getestet wurden und wie viele die Tests des gewählten
  Testsatzes bestanden (`graspsim/grasp_results.py`), aus welchen Dateien, für die gewählte
  Aufstellung.
  Die API dafür: `POST /api/graspsim/scenes` mit den Formularwerten.
- **Pendant-Export** (in der Szenenleiste, neben der Szenenauswahl) – die besten Griffe der
  gewählten Szene in den Koordinaten der UR-Steuerung („Base“ am Pendant), für Setup und Testsatz
  des Formulars (`graspsim/pendant_export.py`, `POST /api/graspsim/pendant_export`). Die Rangfolge
  ist wie in der Demo-Aufnahme: alle Tests bestanden (abschaltbar), dann wenig Schlupf.
  Einstellbar ist, wie viele Griffe je Objekt.
  - **Umrechnung:** Sie läuft über die Registrierung der echten Objekte, nicht über den simulierten
    Roboter: T_base = Trans(−T_center) · T_pre · T_sim⁻¹ · T_Griff. T_sim ist die Pose in der
    `scene.yaml`, T_pre und T_center kommen aus `registration_poses.yaml` neben ihr. Ohne diese
    Datei gibt es keinen Export.
  - **Griffpose:** Es ist die des Samplers, also der TCP mit y als Schließrichtung und z als
    Anfahrt.
  - **Ausgabe:** Jeder Griff kommt als `p[x, y, z, rx, ry, rz]` (m, Rotationsvektor in rad), einmal
    für den TCP und einmal für den Flansch. Die TCP-Posen sind die Griffpunkte selbst (mit „Höhe
    aus der Sim“ in z aus der Simulation, siehe unten). Den
    Pendant-TCP dafür auf die Fingermitte setzen: Flansch bis Fingerspitze minus 6,75 mm
    (Standardfinger).
  - **Pendant-TCP:** Die Flansch-Posen (für TCP 0) hängen davon ab, wie weit der TCP vom Flansch
    entfernt ist. Standard ist der `tcp_offset` des Setups (Hand-E 0,145 m). Ein anderer Wert lässt
    sich im Dialog unter „Pendant-TCP z (mm)“ eintragen, etwa für eine Kupplung, die die Simulation
    nicht hat. Am echten UR5e (nachgemessen am 2026-12-14) liegt die Fingermitte 151,8 mm hinter
    dem Flansch, 6,8 mm weiter als in der Simulation (`tcp_offset` 145 mm): dort 151,8 mm
    eintragen. Der Browser merkt sich den Wert je Setup.
  - **Höhe aus der Sim** (an, Zuschlag 2 mm): Die Registrierung legt die Objekte einige Millimeter
    zu tief. Die Tiefe der Flanschkamera misst 3,5 bis 5,5 mm zu weit, der Tisch liegt in ihren
    Punktwolken 5 bis 6 mm unter der Basisebene (geprüft am 2026-12-15). Mit dem Schalter bekommt
    jeder Griff seine Höhe über dem Tisch aus der Simulation, wo das Objekt auf dem Tisch liegt,
    plus den Zuschlag. Der echte Tisch gilt als Basisebene des Roboters. x, y und Drehung bleiben die
    der Registrierung. Die 2 mm sind für die echten Fingerspitzen: Greifer senkrecht, Spitzen auf
    dem Tisch, zeigt das Pendant bei TCP 151,8 mm z = 8,8 mm, die Simulation hätte 6,75 mm. Die
    Spalte „Angehoben“ und `lifted_mm` / `registered_z_mm` im JSON zeigen, wie weit jeder Griff
    gegenüber der Registrierung hochgeht. Aus, sind die Höhen die der Registrierung wie bisher.
  - **Prüfwerte:** Die Abweichung der Szenenpose vom `T_sim` der Registrierung führt zu einer
    Warnung. Dazu kommen je Objekt die Korrektur durch die Registrierung und je Griff, wie genau
    die Simulation ihn erreicht hat.
  - **Dateien:** `pendant_<dataset>.json` und `.csv` landen neben dem Dataset und lassen sich im
    Dialog herunterladen.
- **Tests nach dem Schließen** – der Testsatz (`--tests`), seine Tests der Reihe nach, und
  **Ansehen & einstellen**: der Editor (siehe [Testsätze](#testsätze-tests-nach-dem-schließen)).
- **Simulation** – Start/Stopp, Phase (Isaac Sim startet → Szenen werden geladen → simuliert
  `scene_N`), Fortschritt über die Szenen, Roboter, Laufzeit. Stopp ist Ctrl+C: SIGINT, graspsim
  schließt Isaac Sim in seinem `finally`; hängt Kit dabei, nach 20 s SIGKILL. Darunter
  **Fertige Szenen neu planen** (`--rerun`): auch Szenen, die mit diesen Optionen schon fertig sind,
  und keine geplanten Trajektorien übernommen – jede Szene wird neu geplant und getestet, ihre
  Trajektorien und Ergebnisse ersetzt. Für neu gesampelte Griffe unter demselben Dateinamen, die
  GraspSim nicht bemerkt (siehe [Anfahrt von oben](#anfahrt-von-oben)); welche Szenen, sagen die
  Szenen-Indizes. Darüber **Fertige Szenen neu testen** (`--retest`): fertige Szenen nicht
  übersprungen, aber mit ihren geplanten Trajektorien neu getestet – nur ihre Ergebnisse werden
  ersetzt, etwa nachdem GraspSim den Schlupf anders misst (Datasets vor dem 22.10.2026 haben einen
  Positionsschlupf, der vor allem die Geschwindigkeit des Tests ist, siehe `graspsim/README.md`);
  Szenen ohne Trajektorien werden wie sonst geplant. Mit „neu planen“ ist es mit eingeschlossen.
  Der Probelauf im Testsatz-Editor nimmt weiter, was geplant ist, und schreibt nichts.
- **Livestream** – das ganze Isaac-Sim-Fenster im Feld, sobald Kit den Stream anbietet; Maus und
  Tastatur gehen an Isaac Sim. Isaac Sim rendert sein Fenster in genau der Größe des Felds (siehe
  unten), wird das Feld größer oder kleiner, verbindet der Stream mit der neuen Größe neu.
  Daneben: neu verbinden, Vollbild, in neuem Tab öffnen.
- **graspsim-Ausgabe** – die Konsolenausgabe des Laufs (die letzten 5000 Zeilen), ohne die
  Zustände von Envs, Szene und Objekt – die stehen daneben:
- **Envs** – ein Block je Umgebung: welchen Test sie gerade fährt (Anfahren, Schließen, dann die
  Tests des Testsatzes in ihrer Farbe, fertig, verloren = Griff verloren; frei/wartet, wenn sie für das Objekt nicht
  mehr gebraucht wird) und auf welcher Trajektorie (`#18`). Darüber das Objekt im Test.
- **Objekte** – eine Kachel je Objekt der aktuellen Szene mit Balken: während der
  Trajektoriensuche geplante von allen Greifposen (`Suche 80/374`), danach getestete von allen
  Trajektorien (`Test 20/100`). Mit der Maus darüber ein Info-Fenster: Greifposen, Stand der Suche
  (geplant, übrig, Trajektorien gefunden – oder aus Datei geladen), Trajektorien, Test (getestet,
  übrig) und wie viele jeden Test des Testsatzes bestanden haben.

  Beides meldet graspsim selbst als `GRASPSIM_STATUS {json}`-Zeilen (`graspsim/run_status.py`,
  nur mit `GRASPSIM_STATUS=1`, das die API setzt); die API nimmt sie aus der Ausgabe und gibt sie
  im Status als `sim` weiter. Auf der Kommandozeile gibt graspsim die Zustände nicht mehr aus.

Auf der Seite ist `--livestream webrtc` voreingestellt (auf der Kommandozeile bleibt `none` der
Standard). Mit Livestream läuft Isaac Sim immer headless.

### Änderungen gegenüber ~/git/OptiSim/graspsim

Die Kopie in `graspsim/` weicht vom Original an diesen Stellen ab.

**Browser-Modus** (`graspsim.py`):

- `--livestream {none,webrtc,native}`: legt die Einstellungen aus `livestream.py` an
  (1280×720, `drawMouse`, `ngx` aus, ...) plus `/app/livestream/allowResize` (das Fenster folgt
  der Größe, die der Stream-Client verlangt) und aktiviert `omni.services.streamclient.webrtc`
  bzw. `omni.kit.livestream.native`. Geht auch ohne Webseite:
  `omni_python graspsim.py --livestream webrtc ...`, dann
  `http://<rechner>:8211/streaming/webrtc-client/`.
- Der Extension-Ordner kommt aus `ISAAC_PATH` (setzt `python.sh`; im Container `/isaac-sim`)
  statt des fest eingetragenen `~/.local/share/ov/pkg/...`-Pfads.

**Vereinfachte Meshes** – `--mesh_detail {full,simplified}` (`mesh_detail.py`, `scene.py`): die
Objekte aus ihrer vereinfachten Kopie, wo sie eine haben (siehe
[Vereinfachte Meshes](#vereinfachte-meshes)).

**Einstellbare Umgebungen und Planer** – was bisher fest im Code stand, sind Optionen von
`graspsim.py` mit den alten Werten als Standard:

- `--max_env` und `--controller_batch_size`: Standard `MAX_ENV` und `CONTROLLER_BATCH_SIZE` aus
  `constants.py` (beide 25); `viewer.py` nimmt die Werte statt der Konstanten.
- `--motion_gen_<name>` und `--plan_<name>`: cuRobos `MotionGenConfig.load_from_robot_config` und
  `MotionGenPlanConfig` aus `controller.py` (dort „TODO: put in config file"). Name, Standard und
  Hilfetext jeder Einstellung stehen in `motion_gen_settings.py`, das auch die Optionen anlegt;
  `controller.py` baut aus den Werten dieselben Aufrufe wie vorher (`collision_cache` aus
  `collision_cache_obb`/`_mesh`, `PoseCostMetric(reach_full_pose=...)`) und gibt sie beim Start
  aus. Die Aufwärmphase (`warmup`) folgt jetzt `enable_graph` und `parallel_finetune` des Plans,
  damit cuRobos CUDA-Graphen zu den Plänen passen – mit den Standardwerten wie bisher.
  Aufgewärmt wird erst vor dem ersten Planen (`controller.plan`), nicht beim Start: Ein Lauf,
  der nur geladene Trajektorien testet, wärmt cuRobo gar nicht auf und braucht dafür keinen
  Grafikspeicher, egal bei welcher Batchgröße (Franka mit Batch 100 und Livestream lief beim
  Aufwärmen aus dem Grafikspeicher).
  `collision_checker_type` bietet `MESH`, `PRIMITIVE` und `ESDF` an (siehe unten): `BLOX` braucht
  nvblox, das im Image fehlt.
- `collision_checker_type` `ESDF` (graspsims eigene Wahl, `esdf.py`): Statt cuRobo bei jeder
  Kugel in jedem Optimierungsschritt das nächste Dreieck jedes Objekts suchen zu lassen, rechnet
  `controller.update_world` die Objekt-Meshes einmal je Szene in ein Gitter von Abständen um (ESDF,
  Voxelgröße `esdf_voxel_size`, Standard 5 mm), das cuRobos `VOXEL`-Prüfer nur nachschlägt; der
  Kollisionstisch bleibt ein Quader. Gemessen (UR5e, scenes_test, Batch 50): Planung eines Batches
  ~6–10 s statt ~100–130 s, das Gitter 0,3–0,6 s je Szene; alle Trajektorien gegen die vollen
  Meshes geprüft kollisionsfrei, das Gitter weicht im Median ~1 mm von den Meshes ab. Die
  Trajektorien werden etwas länger (~1,2 statt ~0,95 s). Der Speicher des Gitters ist beim Start
  fest (33 Mio. Voxel, 134 MB), weil cuRobo seine CUDA-Graphen darauf aufzeichnet; braucht eine
  Szene mehr, bekommt sie gröbere Voxel (die Ausgabe sagt es). Standard bleibt `MESH`; mit `ESDF`
  geplante Szenen gelten wie bisher als fertig, die Wahl ändert nur neue Planungen.
- Neue Planer-Einstellungen kommen in `motion_gen_settings.py` dazu und erscheinen ohne Änderung
  an der Seite im Formular.

Beispiel ohne Webseite: `omni_python graspsim.py --max_env 10 --plan_max_attempts 100
--no-plan_enable_graph`.

**Höchstens N Trajektorien je Objekt** (`--max_trajectories N`, auf der Seite
„Max. Trajektorien je Objekt“; Standard 0 = alle): Die Griffe eines Objekts kommen dann in zufälliger
Reihenfolge dran, in jedem Lauf in einer anderen (bis 11.12.2026 in der der Griffdatei, in der die
Griffe eines Kontaktpaars hintereinander stehen). Sobald ein Planungs-Batch für ein Objekt
N Trajektorien gefunden hat, plant `controller.py` dessen restliche Griffe nicht mehr und geht zum
nächsten Objekt; getestet werden nur diese N. Die Ergebnisse bekommen `_maxN` im Namen
(`trajectorys_max5.json`, `dataset_max5.json`, beim UR5e ohne Aufstellung
`dataset_max5_ur5e.json`), damit ein vollständiger Lauf sie weder für seine eigenen hält noch von
ihnen überschrieben wird. Liegt schon ein vollständiger Plan (`trajectorys.json`), nimmt ein Lauf mit
`--max_trajectories` daraus N zufällige statt neu zu planen und speichert sie als
`trajectorys_maxN.json`. Gibt es diese Datei schon, nehmen weitere Läufe mit demselben N ihre Griffe;
„Fertige Szenen neu planen“ wählt neu. Eine Szene mit vollständigem
`dataset.json` gilt auch für ihn als fertig.

**Abgebrochene Läufe gehen je Objekt weiter** (`graspsim/partial_output.py`): `trajectorys.json`
und `dataset.json` entstehen erst am Ende einer Szene, bei großen Szenen nach Stunden. Deshalb
speichert GraspSim jedes Objekt einzeln, sobald es geplant und sobald es getestet ist, in
`trajectorys.json.partial/` bzw. `dataset.json.partial/` neben der Ausgabe. Bricht ein Lauf ab (Absturz,
OOM-Killer, Stopp), plant und testet der nächste gleiche Lauf nur die übrigen Objekte; die Starts der
Startvarianz bleiben dieselben. Gleich heißt: dieselben Roboter, Aufstellung, Griffdatei,
Startvarianz, Planer-Einstellungen, `--max_trajectories` und `--objects`, für die Ergebnisse auch
derselbe Testsatz und dieselben Trajektorien – sonst beginnt die Szene neu. Ist die Ausgabe
geschrieben, verschwindet der Ordner; die Ausgabedateien selbst werden ganz oder gar nicht
geschrieben. Ein abgebrochenes „Fertige Szenen neu testen“ testet beim nächsten Mal auch die schon
neu getesteten Szenen wieder – mit den Szenen-Indizes dort weitermachen. Ganz wie ein Durchlauf ist
das Weitermachen nicht: cuRobo plant ohnehin nie zweimal genau gleich, und die nach dem Weitermachen
getesteten Objekte bekommen bitgleich die Werte eines Laufs nur mit ihnen (`--objects`), gegenüber
einem Durchlauf im Median 0,1–0,3 mm und 0,5° anders, knappe Griffe auch mehr.

Alles andere ist unverändert kopiert, auch `graspsim/docker/`. Änderungen am Original kommen hier
nicht automatisch an (und umgekehrt).

### Wie graspsim hier läuft

Der graspsim-Container startet nicht die Simulation, sondern `graspsim/api/server.py` – eine kleine
HTTP-API nur mit der Standardbibliothek, auf Isaac Sims Python. Sie startet jeden Lauf so wie die
Docker-Skripte: `/isaac-sim/python.sh graspsim.py <optionen>`, in eigener Prozessgruppe, immer nur
einen (Isaac Sim belegt die GPU). Fortschritt und Fehler liest sie aus graspsims Ausgabe
(`Szenenpfade`, `Scene <i> Finished!`, `All Scenes Finished!`, Python-Tracebacks – Kit beendet
sich auch nach einer Exception mit Exit-Code 0). Umgekehrt gilt ein Lauf, der `All Scenes Finished!`
oder `All scenes done already.` ausgegeben hat, als fertig, auch wenn Isaac Sim danach beim Beenden
abstürzt (Segfault in `SimulationApp.close`, Exit-Code 1 – mit Livestream gemessen etwa jedes
vierte Mal, wenn alle Szenen schon fertig waren); die Ausgabe sagt dann, dass es beim Beenden war.

Der Container bekommt **alle GPUs** des Hosts (`count: all`); jeder Lauf nutzt genau eine
(`graspsim.py --gpu`, Index wie in `nvidia-smi`, Standard `GRASPSIM_GPU`) für Renderer, Physik und
cuRobo. Hat der Host mehrere, bietet die GraspSim-Seite sie unter „GPU“ an, mit Name, Speicher und
wie viel davon beim Laden der Seite belegt war; mit nur einer steht sie dort ausgegraut („Nur eine
GPU vorhanden“). demo_recorder macht es genauso (`demo_setup.py --gpu`, Renderer und Physik); beide
nehmen dafür `graspsim/gpu.py`.

Der Container nutzt das **Host-Netz** (`network_mode: host`, wie `--network=host` der Skripte):
der WebRTC-Stream nennt dem Browser die Adressen des Rechners und schickt seine Medien über eine
Reihe von Ports. Vom Browser aus erreichbar sein müssen daher:

| Port | Wofür |
|---|---|
| 49100/tcp | Signalisierung des Streams |
| 47995–48012, 49000–49007 (tcp+udp) | Medien |

Kits HTTP-Server (8211) braucht der Browser nicht direkt, den erreicht er über nginx.

### Der Livestream-Player

Kits eigene Client-Seite (`/streaming/webrtc-client/`) zeigt immer ein 1280×720-Video. Die Seite
nimmt deshalb nur Kits Player-Skript (`kit-player.js`) und bettet es in eine eigene, randlose Seite
ein (`web/public/livestream/index.html`), die mit ihrer eigenen Größe verbindet: Kit stellt sein
Fenster auf diese Größe und streamt genau so groß – ungeskaliert, die Maus trifft, wo sie hinzeigt.

- `kit-player.js` schreibt in jede Antwort an Kit fest 1280×720 als Größe des Clients; der Player
  nimmt diese Stelle beim Laden heraus. Findet er sie nach einem Isaac-Sim-Update nicht mehr,
  läuft der Stream weiter in 1280×720, ins Feld skaliert (Hinweis in der Browser-Konsole).
- Das Skript lädt seinen Worker relativ zur Seite und spricht Kit unter `/streaming/*` an – beides
  muss vom Ursprung der Seite kommen, deshalb leitet nginx es an Kit weiter.
- Kit streamt an **einen** Client zugleich. Wer zuerst verbindet, bekommt das Bild; ein zweiter Tab
  bleibt schwarz, bis der erste geht. Eine Sitzung, deren Seite weg ist, gibt Kit erst einen
  Moment später frei; der Player beendet seine Sitzung deshalb beim Verlassen, wartet beim
  Neuladen kurz und versucht es ohne Bild nach 8 s erneut.
- Der Ton ist stumm geschaltet (Isaac Sim hat im Container kein Audiogerät), damit der Browser
  ohne Klick abspielt.
- Kit stürzt ab, wenn ein Stream ein Fenster verlangt, das für Isaac Sims angedockte Fenster zu
  klein ist (beobachtet bei 1172×536 und 640×600, nicht bei 1172×540 oder 800×600). Ist das Feld
  kleiner als 1024×600, verlangt der Player deshalb mindestens diese Größe im Seitenverhältnis
  des Felds und zeigt das Bild verkleinert; die Maus rechnet Kits Player selbst um.
- Den Player nutzen GraspSim und Demo-Aufnahme. Weil Kits Ports fest sind, kann immer nur einer
  der beiden Dienste streamen; der andere lehnt einen Start mit Livestream dann ab.

Im selben LAN ist das ohne weiteres so; über NAT/VPN `GRASPSIM_STREAM_HOST` setzen. Der Client
lehnt `127.0.0.1` ab – wird die Seite über `localhost` geöffnet, nimmt sie deshalb die
Netzwerkadresse des Rechners.

`graspsim/` ist in den Container gemountet (`/graspsim`): Änderungen an der Simulation gelten ab
dem nächsten Lauf, Änderungen an `graspsim/api/` nach `docker compose restart graspsim`. graspsim
schreibt als root (wie mit den Docker-Skripten) `dataset*.json` und `trajectorys.json` neben jede
`scene.yaml` unter `/share`.

`--no-headless` ohne Livestream öffnet ein Fenster auf dem X-Server des Hosts (`DISPLAY`,
`/tmp/.X11-unix`); dafür einmal `xhost +local:` auf dem Host.

## Grasp Sampler

`grasp_sampler/` ist eigenständig: der Sampler-Code (`sampler/`), seine API (`api/`), Gripper,
Assets, Szenen und Logs.

| Ordner | Inhalt |
|---|---|
| `sampler/` | Der Sampler-Code: `main.py`, `sampler.py`, `scene.py`, `object.py`, `gripper.py`, `utlis.py`, `requirements.txt` – kopiert aus `../grasp_sampler` (Stand Commit `3668d9f`); Abweichungen: `print_options()` in `utlis.py` listet die Visualisierungsoptionen nicht mehr, `--gripper` wählt den Greifer (siehe „Greifer“), `--max_tilt` begrenzt die Anfahrrichtung (siehe „Anfahrt von oben“), `--mesh_detail` nimmt vereinfachte Kopien der Objekt-Meshes (`mesh_detail.py`, siehe „Vereinfachte Meshes“), `--num_contacts` und `--max_grasps` trennen probierte Kontaktpunkte und die Obergrenze der Griffe (siehe „Kontaktpunkte und Max. Griffe“), `--contact_search` und `--max_misses` suchen gezielt und geben aussichtslose Objekte auf (siehe „Gezielte Suche und Aufgeben“), `clearance.py` prüft den Greifer schneller, die Tischhöhe kommt vom Tisch-Mesh (siehe „Tisch und Fingerspitzengriffe“) |
| `api/` | FastAPI: `/api/*` (über web als `/api/sampler/*`) |
| `gripper/` | Die Kollisionsmodelle: `franka_gripper_conv.stl` (dazu `franka_gripper.stl`) und `hand_e_conv.stl` |
| `tools/` | `hand_e_collision.py`: macht `gripper/hand_e_conv.stl` aus dem Hand-E der Seite |
| `assets/` | Meshes für relative `file_path` in den YAMLs, z. B. `assets/banana.usd` |
| `scenes/` | Szenen, Startwert des Felds „Szenen-Verzeichnis“ |
| `logs/` | `<szene>.log` jedes Laufs (nicht im Repo) |

Der Sampler löst alles relativ zu seinem Arbeitsverzeichnis auf (`gripper/franka_gripper_conv.stl`,
`assets/...`, `logs/`). Dieses Arbeitsverzeichnis ist `grasp_sampler/` – im Container `/work`,
dorthin sind `gripper/`, `assets/` und `logs/` eingebunden. Der Code in `sampler/` und `api/` ist
ins Image gebaut; Änderungen daran brauchen `docker compose up -d --build grasp_sampler`.

Die Daten-Ordner werden gemountet, nicht kopiert: was der Sampler schreibt, liegt sofort auf dem
Host. Der Container läuft als Host-User (`SAMPLER_UID`/`SAMPLER_GID`), damit diese Dateien nicht
`root` gehören. Er hat keinen eigenen Port nach außen – erreichbar ist er über web.

### Szenen-Verzeichnis

Das Feld „Szenen-Verzeichnis“ bietet die Szenen-Verzeichnisse unter `/share` (= `SCENES_DIR`)
zur Auswahl an und beginnt mit `/share/scenes`, wenn es das gibt. Ein anderer absoluter Pfad lässt
sich eintippen, auch als Host-Pfad: unter `SCENES_DIR` oder `ASSETS_DIR` nimmt ihn die API als
denselben Pfad unter `/share`. Die drei Dienste sehen dieselben Verzeichnisse:

| im Container | `.env` | Inhalt |
|---|---|---|
| `/share` | `SCENES_DIR` | die Szenen-Verzeichnisse, je Szene ein Ordner mit `scene.yaml` |
| `/share/assets` | `ASSETS_DIR` | die Modelle; für den Sampler zusätzlich als `assets/` seines Arbeitsverzeichnisses |
| `/share/textures` | `TEXTURES_DIR` | Bilder für die zufälligen Texturen der Demo-Aufnahme |
| `/share/demos` | `DEMOS_DIR` | die Demo-Aufnahmen (nur demo_recorder) |

Die `scene.yaml` des scene_samplers nennen alles unter `/share`
(`file_path: /share/assets/108270/108270.usd`, `grasp_path: /share/scenes_4/scene_0/grasps.hdf5`)
und funktionieren damit unverändert; der `grasp_path`, den der Sampler zurückschreibt, ist ebenfalls
ein `/share`-Pfad. Zeigt ein `grasp_path` auf keine Datei (eine Szene aus einem anderen Verzeichnis
kopiert), nimmt graspsim die `grasps.hdf5` neben der `scene.yaml`, wo der Sampler sie immer ablegt.
Die Griffe des Hand-E (`grasps_hand_e.hdf5`) stehen in keinem `grasp_path`: Sie liegen immer neben
der `scene.yaml` (siehe „Greifer“).

### Greifer

„Greifer“ (`--gripper`) wählt, für welchen Greifer gesampelt wird – jeder mit eigenem
Kollisionsmodell, eigener Öffnung und eigener Datei neben der `scene.yaml`:

| `--gripper` | Greifer | offen | Griffpunkt | Kollisionsmodell | Griffe |
|---|---|---|---|---|---|
| `franka` (Standard) | Franka Hand | 80 mm | 0,1035 m vor der Hand | `franka_gripper_conv.stl` | `grasps.hdf5` (und `grasp_path` der `scene.yaml`) |
| `hand_e` | Robotiq Hand-E am UR5e | 50 mm | der TCP des UR5e, 0,145 m vor `tool0` | `hand_e_conv.stl` | `grasps_hand_e.hdf5` |

Für eine Aufstellung mit längeren Fingern („Robot Config“, siehe [Aufstellungen](#aufstellungen-demo-aufnahme--graspsim))
sampelt **Fingerverlängerung Hand-E** (`--finger_extension 20`, nur mit `--gripper hand_e`) für
dieselbe Variante: das Kollisionsmodell gestreckt wie in GraspSim, der Griffpunkt mit den Fingern
(bei +20 mm 0,1621 m vor `tool0`), die Griffe in `grasps_hand_e_finger20mm.hdf5` (Attribut
`finger_extension`). Liste, Chips und Ansicht zeigen dann die Griffe und den Greifer der Variante.

Die Griffposen haben bei beiden dasselbe Format: Ursprung in der Mitte zwischen den Kontakten, z
die Anfahrrichtung, entlang y schließen die Finger – GraspSim und die Demo-Aufnahme nehmen sie als
TCP-Pose, ohne Umrechnung. Kontakte weiter auseinander als die Öffnung sind kein Griff; die Datei
vermerkt den Greifer (Attribute `gripper`, `gripper_width`). Beide Dateien bestehen nebeneinander,
ein Lauf mit dem einen Greifer lässt die des anderen unberührt.

### Kontaktpunkte und Max. Griffe

**Kontaktpunkte pro Objekt** (`--num_contacts`, Standard 2500, höchstens „Punkte pro Mesh“) sind
die Oberflächenpunkte, die der Sampler als ersten Kontakt probiert: Zu jedem sucht er den
gegenüberliegenden, und ein Paar, das hält, bekommt bis zu „Max. Rotationen pro Griff“ Drehungen des
Greifers – jede ein eigener Griff. Ein Objekt kann also bis zu Kontaktpunkte × Rotationen Griffe
haben. Mehr Kontaktpunkte decken das Objekt dichter ab und dauern länger. **Max. Griffe pro Objekt**
(`--max_grasps`, Standard 0 = alle) begrenzt die Griffe: Hat ein Objekt so viele, hört der Sampler
dort auf, die übrigen Kontaktpunkte bleiben unprobiert (von einem Paar nimmt er nur so viele
Drehungen, wie noch Platz ist). Die Kontaktpunkte kommen in zufälliger Reihenfolge, die ersten
streuen also ebenso über das ganze Objekt; die Live-Ansicht zeigt nie mehr als die Grenze, und mit
vielen Kontaktpunkten ist ein Objekt viel früher fertig. Jeder Griff hat dabei seine um eine halbe
Drehung um die Anfahrrichtung gedrehte Kopie (die zweite Pose je Eintrag), die nicht extra zählt.
Bis zum 03.12.2026 hieß die Zahl der Kontaktpunkte `--max_grasps`, daher hatten Objekte mehr
Griffe als „Max. Griffe“. Die Datei vermerkt `num_contacts`, `max_rotations` und `max_grasps`;
das Log nennt, nach wie vielen Kontaktpunkten die Grenze erreicht war.

### Gezielte Suche und Aufgeben

„Kontaktsuche“ (`--contact_search`) legt fest, wo der Sampler erste Kontaktpunkte sucht:

- **gezielt** (`focused`, Standard seit 17.12.2026) – nur auf den Flächen, an denen ein Griff
  innerhalb von „Max. Neigung“ möglich ist; bei 7° also an den Seiten und nicht oben und unten. Wo
  die Normale für die Grenze zu steil steht, schließt der Greifer trotzdem fast waagerecht, solange
  die Reibung hält (`--friction`; Achse im Reibkegel, `_closing_axes` in `sampler.py`). Bei 7° und
  Reibung 0,4 zählen damit Flächen bis etwa 25° aus der Senkrechten, bisher nur bis 7°. Der zweite
  Kontakt ist immer der genaue, „Zweiter Kontaktpunkt“ gilt hier nicht. „Punkte pro Mesh“ zählt nur
  mit „Normalen glätten“.
- **ganze Oberfläche** (`surface`) – wie bisher: Punkte überall, geschlossen wird entlang der
  Normalen.

„Aufgeben nach Kontaktpaaren ohne Griff“ (`--max_misses`, Standard 300, 0 = nie): Hat ein Objekt
nach so vielen Paaren, die der Greifer fassen könnte, aber nicht erreicht, noch keinen einzigen
Griff, hört der Sampler bei ihm auf. Mit dem ersten Griff probiert er alle Kontaktpunkte. Auf 171
Objekten aus scenes_4 kam der späteste erste Griff nach 276 Paaren; wer sichergehen will, stellt den
Wert höher. Objekte, deren Oberkante für jeden Griff zu niedrig liegt, überspringt er sofort. Das Log
nennt bei jedem Objekt ohne Griffe den Grund.

Die Prüfung, ob der Greifer frei steht (`clearance.py`), baut sein Kollisionsmodell einmal und
verschiebt es nur noch, und sie misst den Abstand erst, wenn nichts Billigeres entscheidet. Sie
entscheidet genauso wie vorher (am 17.12.2026 an 86 Objekten mit gleichen Zufallszahlen: dieselben
10 094 Griffe, auch bei 45°, mit dem Franka und mit verlängerten Fingern) und macht das Sampeln 6-
bis 19-mal schneller.

12 Szenen aus scenes_4, 171 Objekte (Hand-E, max. Neigung 7°, höchstens 500 Griffe pro Objekt), und 6
echte Szenen, 16 Objekte (höchstens 1000), alle mit der neuen Prüfung und Tischhöhe:

| | scenes_4: Griffe | Objekte mit Griffen | Zeit | real_scenes: Griffe | Zeit |
|---|---|---|---|---|---|
| ganze Oberfläche, nie aufgeben | 26 226 | 83 | 142 s | 6 432 | 29 s |
| gezielt, nie aufgeben | 34 918 | 89 | 236 s | 15 163 | 35 s |
| gezielt, aufgeben nach 300 | 34 918 | 89 | 188 s | 15 163 | 36 s |

Der bisherige Sampler brauchte für die 12 Szenen rund 46 Minuten (hochgerechnet). In GraspSim
(`test-config`, real_scenes/scene_5 und scene_13, bis zu 25 Griffe je Objekt) halten die Griffe an
schrägen Flächen ebenso oft wie die bisherigen, rutschen aber etwas mehr: 156 von 170 bestehen alle
Tests (bisherige 146 von 160), der Schlupf liegt im Median bei 3,3 statt 2,2 mm. Mit „ganze Oberfläche“
verliert das Aufgeben nach 300 eher einmal ein Objekt (hier eines mit 4 Griffen).

Die Datei vermerkt `contact_search`, `max_misses` und `table_height`, die Ansicht nennt „gezielt
gesucht“ unter der Szene. Die Vorschau „Punkte & Reibung“ zeigt weiter Punkte der ganzen Oberfläche.

### Tisch und Fingerspitzengriffe

Jeder Teil des Greifers muss mindestens 2,66 mm über der Tischhöhe bleiben (`MIN_CLEARANCE`); der
Sampler prüft das zuerst und billig am tiefsten Punkt des Greifers und erst danach die teure
Abstands- und Kollisionsprüfung – eine Szene mit flachen Objekten ist damit etwa doppelt so schnell
(object105684 aus scenes_5/scene_8: 39 statt 85 s). Der Tisch gilt dabei als unbegrenzte Fläche:
Bis zum 03.12.2026 stand im Sampler nur eine 1,5 mm dünne Platte von 1,5-facher Szenengröße, und ein
Greifer, der über ihren Rand hinausreicht, durfte darunter tauchen – bis 85 mm unter die
Tischoberfläche, am echten Tisch (und in GraspSim) unmöglich; an object105684 waren das 24 von 339
Griffen.

Die Tischhöhe ist die Oberkante des Tisch-Meshes aus der `scene.yaml` (`find_table_height` in
`utlis.py`). Bis zum 17.12.2026 war es der tiefste Punkt irgendeines Objekts: Ein leicht eingesunkenes
Objekt setzte den Tisch für alle zu tief an, in scenes_4 im Median um 1,9 mm, und Fingerspitzen konnten
den echten Tisch berühren. Steht kein Objekt auf dem Tisch-Mesh (näher als 5 mm) oder fehlt es, gilt
weiter der tiefste Punkt. Das Log nennt die Höhe („Table at …“).

Die Fingerspitzen ragen über den Griffpunkt hinaus (Hand-E 6,75 mm, Franka 9,81 mm), so dass ein
Griff in halber Höhe eines flachen Objekts sonst die Spitzen in den Tisch setzt: Unter etwa 19 mm
(Hand-E) bzw. 25 mm (Franka) Dicke gab es von oben keinen Griff. **Fingerspitzengriffe**
(`--fingertip_grip`, „Mindest-Greiftiefe“ in mm, Standard 2, 0 = aus): Kommt ein Griff dem Tisch zu
nah, rückt der Sampler den Greifer entlang der Anfahrrichtung genau so weit zurück, dass er die
2,66 mm hält – nicht schrittweise: der Greifer ist starr, sein tiefster Punkt steigt um cos(Neigung)
des Wegs, der Weg ergibt sich also direkt aus dem, was fehlt. Die Kontakte liegen dann näher an den
Spitzen; der Griff bleibt nur, wenn sie noch mindestens die Mindest-Greiftiefe zwischen den Fingern
liegen, die Finger also das Objekt fassen und nicht die Luft darunter. Seitliche Anfahrten (ohne
Abwärtsanteil) rücken nicht. Der Griffpunkt (die gespeicherte TCP-Pose) rückt mit. Ein Objekt braucht
so Kontakte ab 2,66 mm + Mindest-Greiftiefe über dem Tisch – bei 2 mm also ab etwa 5 mm Dicke. Getestet
an einer Platte 60 × 40 × 6 mm: ohne 0 Griffe, mit 2 mm 5 (Hand-E) bzw. 31 (Franka), alle mit dem
Objekt 2,6–4,3 mm zwischen den Fingerspitzen. Das Log nennt, wie viele Fingerspitzengriffe ein
Objekt hat, die Datei vermerkt `fingertip_grip`. Ob sie in GraspSim halten, zeigt erst dessen Test –
die Greiffläche ist klein.

Die **Max. Rotationen pro Griff** (`--max_rotations`) eines Kontaktpaars sind über die erlaubten
Drehungen um seine Achse verteilt (bei 90° Neigung ein Halbkreis von schräg links über senkrecht bis
schräg rechts): je eine zufällige aus so vielen gleichen Abschnitten. Bis zum 03.12.2026 waren es
zufällige aus dem ganzen Bogen, und von 4 lagen oft zwei weniger als 10° auseinander (bei 40–80 %
der Paare; jetzt bei 0–11 %, die ähnlichsten zwei im Mittel 35–70° auseinander). Mit einer Rotation
sehen die Griffe eines Objekts trotzdem oft gleich aus: Die Schließrichtung legt das Kontaktpaar
fest (ein längliches Objekt passt nur quer in den Greifer), und von den schrägen Anfahrten stoßen
mehr an Tisch und Nachbarn – die übrigen liegen meist nahe senkrecht.

### Anfahrt von oben

„Max. Neigung zur Senkrechten“ (`--max_tilt`, in Grad, Standard 180 = jede Richtung) lässt nur
Griffe zu, deren Anfahrrichtung (z der Griffpose) höchstens so weit von senkrecht nach unten (−z der
Szene, in den Tisch) abweicht – etwa 30 für Griffe von oben, wie die Demo-Aufnahme sie braucht; 90
erlaubt alles von oben bis zur Seite. Der Sampler probiert dann nur die Drehungen um die
Kontaktachse, die in diesem Kegel liegen: Kontaktpaare, deren Verbindungslinie zu steil steht (oben
und unten am Objekt), fallen ganz weg, die übrigen bekommen ihre „Max. Rotationen pro Griff“ alle
innerhalb der Grenze. Schräge Griffe scheitern meist am Tisch – ohne sie gibt es eher mehr Griffe
als weniger (scene_0, Hand-E, 4000 Punkte, 400 Kontaktpunkte: 1111 statt 377 Griffe bei 30°, 44 statt 57 s).
Die Datei vermerkt die Grenze (Attribut `max_tilt`), die Ansicht nennt sie unter der Szene.

Ein neuer Lauf überschreibt die Griffdatei des Greifers. GraspSim bemerkt das nicht: seine
Trajektorien einer Szene, aus der alten Datei geplant, gelten weiter, obwohl ihre Griffnummern jetzt
andere Griffe meinen. Nach dem Neu-Sampeln GraspSim deshalb mit **Fertige Szenen neu planen**
starten (unter Start, siehe [GraspSim](#graspsim)), Szenen-Indizes auf die neu gesampelten Szenen.

Das Hand-E-Modell ist das Isaac-Sim-Asset, das GraspSim einbaut, so montiert wie dort (`tool0`, die
Finger offen auf 50 mm entlang y): `tools/hand_e_collision.py` schneidet Gehäuse und Finger aus
`web/public/models/hand_e.json` in Scheiben und ersetzt jede durch ihr umschriebenes Prisma – rund
2 400 Dreiecke wie beim Franka-Modell, der Spalt zwischen den Fingern bleibt genau 50 mm breit
(Aufruf im Kopf der Datei).

GraspSim nimmt für den UR5e `grasps_hand_e.hdf5`, wo eine Szene sie hat, sonst wie bisher
`grasps.hdf5`; der Franka immer `grasps.hdf5` (`graspsim/grasp_files.py`). Jede Planungs- und
Ergebnisdatei vermerkt ihre Griffdatei als erstes Feld (`grasps` in `trajectorys*.json` und
`dataset*.json`; ohne Vermerk: `grasps.hdf5`) und wird für sich geprüft – ein Ordner
`setups/<name>/` hält die Dateien mehrerer Läufe. Kommt für eine Szene die Hand-E-Datei dazu,
gelten ihre UR5e-Ergebnisse aus `grasps.hdf5` als veraltet: GraspSim plant und testet sie neu, die
Demo-Aufnahme nimmt erst dann wieder auf („GraspSim-Ergebnis aus grasps.hdf5 – die Szene hat jetzt
grasps_hand_e.hdf5“). Neu gesampelt unter demselben Namen bemerkt das nicht – wie bisher.

Ein Verzeichnis auf einer externen Platte muss beim Start der Container eingehängt sein; ist die
Platte später neu eingehängt worden: `docker compose restart grasp_sampler graspsim demo_recorder`. Die HDD hier
ist per `/etc/fstab` fest unter `/mnt/data` eingehängt (`nofail`), unabhängig davon, wer angemeldet
ist. Ein Desktop-Automount landete unter `/media/<user>/…` des gerade angemeldeten Users, nur für
diesen lesbar.

Gelesen werden alle Unterordner mit einer Datei `scene.yaml`, sortiert nach der Zahl am Ende des
Ordnernamens und gefiltert über „Szenen-Indizes“ – mit `get_scene_paths` des Samplers, also
genau die Szenen, die `main.py` verarbeitet. Relative `file_path`-Einträge in den YAMLs (z. B.
`assets/banana.usd`) gelten ab `grasp_sampler/`, absolute so, wie sie dastehen.

Logs schreibt `main.py` nach `logs/<ordnername>.log` – `scene_0` aus zwei verschiedenen
Datensätzen teilt sich also eine Log-Datei; der jeweils letzte Lauf gewinnt.

### Große Meshes

Die Assets reichen bis zu 1 GB großen OBJ-Dateien. Der Browser bekommt deshalb leichtere
Meshes (`_display_mesh` in `api/scene_data.py`): Eckpunkte zusammengeführt, auf etwa 60.000
Dreiecke pro Objekt vereinfacht – nur wo die Ausdehnung des Objekts dabei erhalten bleibt – und
über 400.000 auf ein feines Raster gelegt. Die 3D-Ansicht zeigt an, wenn vereinfacht wurde. Der
Sampler und die Vorschau für Punkte & Reibung arbeiten mit den Meshes der Option „Objekt-Meshes“
(siehe unten). Das erste Laden einer großen Szene von der HDD dauert einige Sekunden.

### Gewinde und Scans: Normalen glätten

Der Sampler stellt die Schließrichtung des Greifers auf die Flächennormale am ersten Kontaktpunkt
und sucht den zweiten Punkt entlang dieser Normalen. Auf einem Gewinde liegt der Punkt aber auf
einer Flanke, deren Normale schräg zur Achse steht. Das Paar ist dann zwar antipodisch, aber der
Greifer schließt schräg zur Schraube, nicht senkrecht zu ihr. Bei `Schraube_1` waren es am Schaft
im Median 40°, und 96 % der Paare waren über 10° gekippt. Dasselbe passiert bei Rändelungen und beim
Rauschen eines Scans.

„Normalen glätten über Radius (mm)“ (`--normal_radius`) mittelt die Normale über die Flächen im
Umkreis, so wie eine flache Fingerbacke dieser Größe die Oberfläche berührt (`smooth_normals` in
`sampler.py`). Abgewandte Flächen, etwa die Rückseite einer dünnen Wand, zählen nicht mit.

`Schraube_1` allein gesampelt (Hand-E +33 mm, vereinfachtes Mesh, 4000 Punkte, 1500 Versuche):

| Radius | Griffe | davon am Schaft | Kippung Median | unter 5° | über 10° |
|---|---|---|---|---|---|
| 0 (bisher) | 16 | 0 | 6,4° | 44 % | 12 % |
| 3 mm | 39 | 29 | 6,2° | 38 % | 26 % |
| 5 mm | 42 | 30 | 3,7° | 76 % | 5 % |
| 8 mm | 27 | 9 | 11,6° | 7 % | 70 % |

Ohne Glättung gibt es am Schaft gar keine Griffe: Die schrägen Paare scheitern an der Kollision,
es bleiben Kopf und Spitze. Der Radius sollte etwa die Steigung des Gewindes haben. Viel mehr
glättet die Form des Objekts selbst weg (bei 8 mm die Kegelform des Schafts). 0 (Standard)
nimmt die Flächennormalen wie bisher.

Die Griffdatei vermerkt den Wert (Attribut `normal_radius`), die Vorschau „Punkte & Reibung“
rechnet mit demselben Radius.

### Dünne Wände: genauer zweiter Kontakt

Den zweiten Kontaktpunkt sucht der Sampler entlang der nach innen gerichteten Normalen des ersten:
dort, wo der Strahl das Objekt zuletzt verlässt. Bisher nimmt er aber nicht diesen Punkt selbst,
sondern den nächstgelegenen der vorab gestreuten Oberflächenpunkte („Punkte pro Mesh“) samt
dessen Normale. Diese Punkte liegen einige Millimeter auseinander. Über eine dünne Wand hinweg ist
der nächste Punkt deshalb meist der erste Kontakt selbst (Breite 0) oder ein Punkt auf der falschen
Seite.

`Plastik_6` ist ein offener Behälter, 110 × 110 × 60 mm, mit etwa 1,2 mm dicken Wänden. Von 2000
Versuchen (Hand-E, max. Neigung 7°, Glättung 5 mm) scheitern 847 an Breite 0 und 668 an „nicht
antipodisch“. Es bleiben 5 Griffe.

„Zweiter Kontaktpunkt“ (`--contact_point`):

- **nächster gestreuter Punkt** (`sampled`, Standard) – wie bisher.
- **genau, wo der Strahl austritt** (`exact`; mit der gezielten Suche immer) – der Austrittspunkt selbst mit seiner (geglätteten)
  Normale. Paare unter 0,5 mm Breite werden übersprungen.

Der Grund für die 0,5 mm: Die Scans in `realassets_scaled` haben fast jede Fläche doppelt, im
Abstand von etwa 0,2 mm, mit entgegengesetzten Normalen. Ein Paar über diese beiden Lagen fasst
nichts. Ausnahmen sind Flasche_1–3, Metal_17/18 und Schere_1.

Griffe pro 2000 Versuche (Hand-E, max. Neigung 7°, Glättung 5 mm, scene_2):

| Objekt | sampled | exact |
|---|---|---|
| Plastik_6 | 5 | 46 |
| Tasse_1 | 43 | 96 |
| Charger_1 | 83 | 178 |
| Metall_1 | 124 | 254 |

Die Griffdatei vermerkt die Wahl (Attribut `contact_point`), die Vorschau „Punkte & Reibung“
rechnet ebenso.

### Vereinfachte Meshes

Eingescannte Objekte (`/share/realassets_scaled`) haben rund eine Million Dreiecke, 90–160 MB pro
OBJ. Das Sampeln darauf ist langsam, und GraspSims konvexe Zerlegung und cuRobos Mesh-Kollision
kommen damit schlecht zurecht. Deshalb gibt es bei Sampler und GraspSim die Option
**„Objekt-Meshes“** (`--mesh_detail`): **vollständig** (Standard) oder **vereinfacht**.

Vereinfacht nimmt jedes Objekt seine Kopie neben dem Mesh, `<stem>_simplified.usd` und
`<stem>_simplified.obj` (z. B. `realassets_scaled/Charger_1/scaled_mesh_simplified.usd`), mit etwa
50.000 Dreiecken. Objekte ohne Kopie behalten ihr volles Mesh. Eine Kopie, die älter ist als ihr
Mesh, gilt nicht.

`grasp_sampler/sampler/mesh_detail.py` macht die Kopien. Die Geometrie wird mit
`fast_simplification` (quadric decimation) verschweißt und dezimiert. Einheiten, Rahmen und
Materialien bleiben, also passen Skalierung und Pose aus der `scene.yaml` unverändert. Die
Texturkoordinaten werden von der nächsten Stelle des Originals übernommen. Dreiecke, die über
eine Texturnaht reichen, nehmen alle drei Ecken aus derselben Texturinsel. Die OBJ enthält nur
die Geometrie für den Sampler, die USD ist die Original-USD mit neuer Geometrie.

Bei den 87 Scans liegt die Form im Median 0,003–0,03 mm vom Original, höchstens 0,3 mm. Die
Texturfarbe stimmt an denselben Stellen überein. Eine USD schrumpft von rund 33 MB auf etwa 2 MB.
Pro Objekt dauert das rund 10 s.

- Ein **Sampler-Lauf** mit „vereinfacht“ legt fehlende Kopien selbst an, aber nur für Meshes mit
  mehr als 50.000 Dreiecken. Die Griffdatei vermerkt das (Attribute `mesh_detail` und
  `simplified_objects`), die Ansicht nennt es unter der Szene.
- **GraspSim** nimmt nur vorhandene Kopien und legt selbst keine an. Es vermerkt sie in
  `setup.json` (`simplified_meshes`), und abgebrochene Läufe werden nur mit denselben Meshes
  fortgesetzt. Eine Szene, die mit den anderen Meshes fertig ist, gilt trotzdem als fertig. Für
  einen Wechsel braucht es „Fertige Szenen neu planen“ bzw. „neu testen“.
- Die **Demo-Aufnahme** lädt immer die vollen Meshes.
- Die **Vorschauen** von Robot Config und Episoden zeigen die Kopien, wo es welche gibt. Sie
  zeigen nur an, und die Anzeige ist ohnehin vereinfacht.

Kopien im Voraus anlegen, etwa für einen neuen Ordner mit Scans:

```bash
docker exec graspit_grasp_sampler python /app/sampler/mesh_detail.py --workers 6 /share/realassets_scaled
# --target 30000: andere Dreieckszahl · --force: auch vorhandene Kopien neu
```

### Oberfläche

- **Optionen (main.py)** – die argparse-Optionen von `sampler/main.py`, mit deren
  Standardwerten und Hilfetexten. Sie werden beim Start der API aus dem Parser von `main.py`
  gelesen; eine neue Option dort erscheint also ohne Änderung hier. Das Szenen-Verzeichnis
  nimmt nur absolute Pfade (siehe oben). Nicht im Formular: `--visualize_single` und
  `--visualize_all` – das zeigt die 3D-Ansicht.
- **Vorschau: Punkte pro Mesh & Reibung** – Hilfsfenster (Button unter den Optionen oder das
  Würfel-Symbol in den beiden Feldern). Zeigt ein wählbares Objekt der angezeigten Szene als die
  Punktwolke, die `sample_surface` bei diesem `num_points` darauf zieht, und ein Kontaktpaar, so
  gefunden wie im Sampler (`GraspSampler._find_second_contact_point`). An beiden Kontakten ein
  Reibungskegel mit Halbwinkel arctan(μ) entlang der Normalen, dazu die Verbindungslinie durch
  beide Punkte: grün, solange die Linie im Kegel liegt, sonst rot – dieselbe Bedingung wie
  `GraspSampler._is_antipodal`. Die Felder dort sind die des Formulars.
- **Sampling** – Start/Stopp, Fortschritt pro Szene (wartet / läuft / fertig / übersprungen /
  Fehler), tqdm-Balken. Stopp entspricht Ctrl+C im Terminal: `main.py` beendet seine ganze
  Prozessgruppe.
- **3D-Ansicht** – die Szenen, die mit `-s` / `-i` ausgewählt sind; Wechsel per Dropdown oder ‹ ›.
  Linke Maustaste dreht, rechte Maustaste (oder Shift) verschiebt, das Mausrad zoomt. Feste
  Ansichten Iso / Oben / Vorne / Seite, perspektivisch oder orthografisch. Griffe des gewählten
  Greifers (Liste, Chips und Ansicht folgen dem Feld „Greifer“) als vereinfachter Greifer (wie
  `--visualize_all`) oder als sein Kollisionsmodell, Anzahl pro Objekt per Schieberegler, Objekte
  einzeln ein- und ausblendbar. Der Chip einer Szene sagt im Tooltip, für welche Greifer sie
  gesampelt ist.
- **Start** leert die Anzeige: alle Greifer verschwinden. Danach erscheint jeder Griff, sobald der
  Sampler ihn akzeptiert hat (sekündlich nachgeladen); ist die Szene fertig, kommen ihre Griffe
  aus der neuen Griffdatei des Greifers.
- **Sampler-Ausgabe / Log** – die Konsolenausgabe von `main.py` und `logs/<szene>.log` der
  angezeigten Szene.

### Wie der Sampler hier läuft

`api/run_sampler.py` startet `sampler/main.py` unverändert, wie `python main.py <optionen>`, mit
zwei Ergänzungen von außen – der Sampler-Code bleibt so, wie er kopiert wurde:

- **Keine trimesh-Fenster.** `main.py` ruft in `process_scene()` für jede Szene `scene.show()`
  auf. Im Container gibt es kein Display, jede Szene würde damit fehlschlagen; `Scene.show` tut
  hier deshalb nichts.
- **Live-Griffe.** `GraspSampler._evaluate_grasp_candidate` wird umhüllt: jeder akzeptierte Griff
  wird sofort an eine Datei pro Szene angehängt (`/tmp/grasp_sampler_live/`, beim nächsten
  Start geleert), aus der die Ansicht nachlädt. Heißt die Methode in `sampler.py` einmal anders,
  läuft das Sampling trotzdem; die Griffe erscheinen dann erst, wenn eine Szene fertig ist.

```
grasp_sampler/api/
├── server.py            # FastAPI: /api/*
├── sampler_options.py   # das Formular aus dem argparse-Parser von main.py
├── sampler_job.py       # ein Lauf: main.py als Kindprozess, Fortschritt aus seiner Ausgabe
├── run_sampler.py       # startet main.py (ohne Fenster, mit Live-Griffen, siehe oben)
├── scene_data.py        # Szenenliste, Meshes, Tisch, Griffe, Vorschau - mit dem Code des Samplers
└── sampler_env.py       # Code (GRASP_SAMPLER_DIR) und Arbeitsverzeichnis (GSW_WORK_DIR), Live-Dateien
```

Die Szenen werden mit dem Code des Samplers geladen (`get_scene_paths`, `Object`, `create_plane`,
`Gripper`), die Ansicht zeigt also dieselben Meshes, Posen, Tischebene und Greifer-Offsets, mit
denen der Sampler rechnet.

## Demo-Aufnahme

`demo_recorder/demo_setup.py` läuft in einem eigenen Container (`graspit_demo_recorder`, graspsims
Image, Host-Netz für den Livestream). Was es aufbaut, wo der Roboter steht, wie die Kamera arbeitet,
wie aufgenommen wird und was eine Episode enthält, steht in
[demo_recorder/README.md](demo_recorder/README.md).

Oben steht die **Szenenleiste**: die Szenen des Szenen-Verzeichnisses (und der Indizes) in der
Reihenfolge der Aufnahme. Der Chip je Szene sagt, was eine Aufnahme mit diesen Optionen dort täte –
**bereit · N Griffe**, **nichts aufzunehmen** (kein GraspSim-Ergebnis für die Aufstellung, kein
Griff mit dem Mindesttest), **N Episoden** (schon so aufgenommen, wird übersprungen) oder **wird neu
aufgenommen** (mit anderen Einstellungen, unvollständig oder mit **Fertige Szenen neu aufnehmen**)
– und während einer Aufnahme wartet / nimmt auf / fertig / übersprungen. Darunter für die gewählte
Szene: welche Objekte aufgenommen werden, GraspSims Testergebnis, was schon da ist.

Hat die gewählte Szene schon Episoden, öffnet ein Klick auf ihren Chip (▶) das Fenster **Episoden**:
je Episode Farbbild mit Zielmaske und Tiefe, die Wiedergabe in 3D (Roboter in den aufgenommenen
Gelenkstellungen, das gegriffene Objekt nach seiner Pose bewegt, TCP- und Objektbahn, Kamera,
auf Wunsch die Punktwolke) und Kurven von Gelenken, Soll − Ist, Greifer und Höhen – alles im selben
Schritt, mit Abspielen (eine Episode oder alle nacheinander), Schrittweise und Sprung per Klick in
eine Kurve. Einzelheiten in
[demo_recorder/README.md](demo_recorder/README.md#auf-der-webseite).

Links: **Aufbauen** baut die oben gewählte Szene auf und hält still (Kamera und Aufstellung
prüfen), **Aufnehmen** nimmt alle Szenen nacheinander auf (nur mit Aufstellung; fertige überspringt
es, außer mit dem Häkchen **Fertige Szenen neu aufnehmen** darunter), **Stopp** bricht
ab – die Episode, die gerade läuft, wird verworfen, die Szene beim nächsten Mal neu aufgenommen.
Während der Aufnahme: Szenen, gespeicherte und gescheiterte Episoden, Szene, Objekt und Griff. Darunter
die Karte **Aufstellung** (welche, und welche ihrer Kameras aufnehmen) und die Optionen von
`demo_setup.py`, die der Aufnahme im Abschnitt **Aufnahme**: Ausgabe-Verzeichnis (`/share/demos`),
GraspSim-Testsatz (aus wessen Ergebnissen aufgenommen wird), mindestens bestandener Test (einer
seiner Tests; im Standard Heben, Linear, Pendel – Greifen gehört immer dazu), zu wenige Griffe: je
einen Test tiefer (Standard an: reichen die Griffe eines Objekts nicht oder scheitern ihre Demos,
die mit einem Test weniger, bis zum ersten), Objekte
je Szene (0 = alle), Episoden je Objekt, größte Drehung von Basis, Ellbogen und Hand (Standard 90°:
nur Griffe, zu denen der Arm direkt fährt), größter Bogen der TCP-Bahn (Standard 10 cm: wie weit der
TCP von der geraden Linie zum Griff abweichen darf – cuRobo plant im Gelenkraum, viele Bahnen
schwingen im Bogen), Aufnahmerate und Hubhöhe. Rechts zeigen der Livestream,
Farb- und Tiefenbild der Szenenkamera (mit Auflösung, Brennweite und Tiefenbereich, auch während
der Aufnahme; bei mehreren Kameras umschaltbar) und die Ausgabe.

Der Reiter **Robot Config** zeigt eine Aufstellung in 3D wie der Sphären-Editor, ohne Isaac Sim: der Roboter (sein URDF aus der cuRobo-Config, in der Startpose der Aufstellung) im
Ursprung auf Tischhöhe, Tisch und Objekte der Szene (vom grasp_sampler geladen,
`/api/sampler/scene/table` und `/scene/geometry`), die Achsen der Welt (±x, ±y, ±z beschriftet) und
der Boden als 10-cm-Raster. Eingestellt werden die Blickrichtung des Roboters (acht Richtungen oder
ein Winkel, auch per Drehring), der Standpunkt am Tisch (Ecke, Kantenmitte oder Mitte; automatisch
die Ecke bzw. Kante hinter dem Roboter) und ein Versatz davon (auch durch Ziehen des Tisches).
Die Karte **Startpose** stellt die Gelenke des Arms ein (`home` der Aufstellung, in Grad, je Gelenk
Schieber und Zahl innerhalb der Grenzen des URDF; die Finger bleiben, wie der Roboter sie mitbringt):
Aus ihr starten alle Bahnen von GraspSim und alle Demos. Der Roboter und die Bilder der Kameras an
der Hand folgen sofort – so lässt sich eine Startpose suchen, aus der die Kameras die Objekte schon
am Anfang sehen. Darunter steht, wo der Flansch dann ist (in der Basis, Höhe über der Tischplatte)
und wie weit seine Anfahrachse gegen senkrecht kippt; unter 0,2 m über dem Tisch warnt die Karte.
Ob die Stellung kollisionsfrei ist, prüft die Seite nicht. **Standard** setzt die Startpose des
Roboters (`robot_specs.py: home`) zurück.
Oben wählt **Aufstellung öffnen** eine gespeicherte (oder **+** eine neue), **Speichern als**
schreibt sie nach `setups/<name>.json`; was nicht gespeichert ist, bleibt beim Wechsel des Reiters
erhalten (in diesem Browser). Der Roboter steht immer bei x = 0, y = 0, verschoben wird die Szene.

**Kameras an der Hand** listet alle Kamera-Configs in `demo_recorder/cameras/`; angehakt sitzen sie an
der Hand der Aufstellung (bis zu vier, die erste ist die Hauptkamera, ☆ macht eine andere dazu).
Eine neue Kamera ist eine JSON-Datei wie `realsense_1280x720.json` in diesem Ordner (Intrinsics,
`hand_eye`, `collision`); ↻ durchsucht ihn neu. Unter der 3D-Ansicht steht,
was jede in der Startpose sieht – mit ihrer Hand-Eye-Kalibrierung und Brennweite, so wie
`scene_camera.py` sie an der Hand rendert (quadratische Pixel, der Hauptpunkt der echten Kamera),
bei der Auflösung, die die Demo-Aufnahme in diesem Browser für sie eingestellt hat; jede lässt sich
vergrößern. Ihre Blickfelder sind im 3D-Fenster violett eingezeichnet (Dreieck = oberer Bildrand).
Die Finger erscheinen so lang, wie sie eingestellt sind – so lässt sich sehen, ab welcher
Verlängerung sie ins Bild ragen.

## Testsätze (Tests nach dem Schließen)

Nach dem Schließen durchläuft jeder Griff in GraspSim die Tests eines **Testsatzes** von oben nach
unten; wo er das Objekt verliert, endet er, und seine Stufe ist die Zahl der bestandenen Tests. Der
eingebaute Testsatz `standard` sind die Tests, die GraspSim immer hatte: Heben (0,2 m hoch, dann
0,2 m entlang Welt-+x), Linear (±0,2 m entlang Welt-y), Pendel. Eigene Testsätze liegen in
`test_sets/<name>.json` (im Container `/test_sets`; Format in `graspsim/test_sets.py`).

| Test | Was er tut | Einstellbar |
|---|---|---|
| **Heben** | immer der erste, nur einmal: TCP senkrecht hoch, dann ein Stück in eine Richtung – noch mit Tisch und anderen Objekten, danach sind sie weg | Hubhöhe, Richtung und Strecke danach, Tempo |
| **Linear** | bis zum Ausschlag, dann zum Gegenausschlag und zurück | Richtung, Ausschlag, Wiederholungen, Tempo |
| **Pendel** | ein Gelenk schwingt zwischen zwei Umkehrpunkten | Gelenk und Mitte je Roboter, Schwenkweite, Winkelgeschwindigkeit, Perioden |
| **Halten** | still in der Luft | Dauer |
| **Drehen am TCP** | Greifer dreht um eine TCP-Achse hin und her (Sinus), TCP bleibt stehen | Achse, Winkel, Frequenz, Perioden |
| **Sinus-Schütteln** | schnelles Hin und Her als Sinus | Richtung, Ausschlag, Frequenz, Perioden |

Richtungen gelten im Bezug **Welt** (die Achsen des Tischs) oder **Roboter**: „vom Roboter weg“ ist
waagrecht von der Basis zum Griff, „nach links“ quer dazu, „hoch“ – bei jeder Aufstellung gleich
gemeint. Heben „zum Roboter hin“ statt Welt-+x hält zum Beispiel den UR5e in seiner Reichweite: Im
Probelauf mit `scenes_test/scene_0` scheiterte die Hebebahn so 2-mal statt 4-mal (von 35).
Heben und Linear sind Lulas zeitoptimale Bahnen, „Tempo“ verlangsamt sie (1 = wie bisher); Drehen und
Sinus-Schütteln folgen ihrem Sinus genau (Lulas IK je Physikschritt), sanft ein- und ausgeblendet.

**Auf der GraspSim-Seite:** Die Karte **Tests nach dem Schließen** wählt den Testsatz und listet
seine Tests. **Ansehen & einstellen** öffnet den Editor:

- links die Tests mit ihren Werten – hinzufügen (alle Arten außer Heben, beliebig oft), verschieben,
  löschen; Heben bleibt oben;
- in der Mitte eine 3D-Vorschau ohne Isaac Sim: Roboter und Szene wie in einer Aufstellung, die Bahn
  des TCP ab der Oberseite eines gewählten Objekts, jeder Test in seiner Farbe; abspielbar, mit der
  Reichweite des Arms als Hülle – rot, wo die Bahn darüber hinaus führt; beim Pendel schwingt das
  Gelenk des Roboters (an der Startpose);
- rechts der **Probelauf**: GraspSim testet zufällige Griffe des Objekts (je Szene immer dieselben) mit dem Entwurf in Isaac Sim
  (`--trial --objects <i> --max_trajectories <n>`), zu sehen im Livestream; gespeichert wird nichts,
  geplante Trajektorien werden genommen – hat die Planung für das Objekt keine, plant der Probelauf
  sie neu. Die Objektauswahl zeigt je Objekt Greifposen und Trajektorien und beginnt bei einem mit
  Trajektorien; ein Objekt ohne Greifposen (der Sampler fand keine) lehnt die API gleich ab, und ein
  Probelauf, der nichts testen konnte (cuRobo fand keinen Weg), endet als Fehler mit diesem Grund.
  Der Entwurf bleibt erhalten, bis die Seite neu lädt;
- **Speichern & verwenden** schreibt `test_sets/<name>.json` und stellt GraspSim darauf ein. Der
  Standard selbst ist fest – geändert wird er unter neuem Namen gespeichert.

**Ergebnisse je Testsatz:** Der Standard schreibt wie bisher `dataset.json`, jeder andere
`dataset.<name>.json`, daneben `dataset.<name>.tests.json` mit dem Testsatz, mit dem sie entstanden.
Eine Szene ist nur für genau diesen Testsatz fertig – wird er geändert, testet GraspSim neu. Die
Trajektorien teilen sich alle Testsätze. Die **Demo-Aufnahme** wählt unter „GraspSim-Testsatz“, aus
wessen Ergebnissen sie aufnimmt, und unter „Mindestens bestandener Test“ alle seine Tests (der
Standard) oder einen davon. Je Objekt nimmt sie davon den sichereren Anteil nach Schlupf (Positions-
und Drehschlupf, Standard die Hälfte) und davon den kürzesten Weg der Gelenke zuerst – reicht das
nicht für die Episoden je Objekt, dieselbe Auswahl unter den Griffen mit einem Test weniger, bis
zum ersten (siehe [demo_recorder/README.md](demo_recorder/README.md)).

## Aufstellungen (Demo-Aufnahme + GraspSim)

Eine Aufstellung (`setups/<name>.json`, im Container `/setups`) ist der Vertrag zwischen
Demo-Aufnahme und GraspSim: Roboter, Blickrichtung, Standpunkt am Tisch samt Versatz und die
Start-Gelenkstellung (Format: [demo_recorder/README.md](demo_recorder/README.md#wo-der-roboter-steht-aufstellungen)).
Gespeichert wird sie auf der Seite der Demo-Aufnahme; demo_recorder schreibt sie, graspsim liest sie
nur.

- **GraspSim** mit Option **Aufstellung** (`--setup <name>`): Der Roboter steht aufrecht auf der
  Tischplatte wie in der Demo – für alle Objekte dieselbe Basis, die Tischhöhe aus der Szene – und
  startet aus der Startstellung der Aufstellung. Geplant (cuRobo) wird wie bisher, getestet mit den
  Tests des Testsatzes (Standard: Anheben, Schütteln, Pendel wie bisher). Die Ergebnisse landen je Szene in `setups/<name>/` neben der
  `scene.yaml`: `trajectorys.json`, `dataset.json` und `setup.json` (für welche Aufstellung, wo
  Basis und Tischplatte waren). Fertige Szenen werden übersprungen – aber nur, wenn `setup.json` zur
  Aufstellung passt; wurde sie unter demselben Namen geändert, rechnet GraspSim neu.

  Bevor GraspSim dabei Neues schreibt, verschiebt es die Ergebnisse der früheren Fassung
  (oder einer anderen Startvarianz) samt ihrer `setup.json` nach `setups/<name>/earlier/<Zeitpunkt>/`.
  Der Grund: Es gibt nur eine `setup.json` pro Ordner, und sie gilt für alle Dateien darin. Blieben
  die alten Dateien liegen, gälten sie mit der neuen `setup.json` als Ergebnisse der neuen Fassung.
  Die Demo nähme dann etwa ein altes vollständiges Ergebnis statt des neuen `_maxN`.
- **Greifer gedreht** (UR5e, „Robot Config“ → „Greifer“, `"finger_axis": "x"` in der
  Aufstellung): Der Hand-E sitzt um 90° um seine Anfahrachse gedreht am Flansch, die Finger schließen
  entlang `tool0`-x. Die gesampelten Greifposen bleiben, wie sie sind. GraspSim plant den Flansch um
  90° zurückgedreht, dreht die Hand-E-Sphären der `ur5e.yml` beim Laden mit, und der TCP dreht mit
  dem Greifer: Seine y-Achse bleibt die Schließrichtung, in den Griffposen, beim Schlupf, in den
  Tests und in der Demo-Aufnahme (`tcp_pose`, `tcp_yaw` in den Metadaten). Die Kollisionsansicht
  (Sphären-Editor) zeigt Hand-E und Sphären gedreht wie die Aufstellung der Seite; gespeichert werden
  die Sphären weiter für den ungedrehten Greifer. Fehlt das Feld, gilt y – bestehende Aufstellungen
  und ihre Ergebnisse bleiben gültig.
- **Längere Finger** (UR5e, „Robot Config“ → „Greifer“ → „Fingerverlängerung [mm]“,
  `"finger_extension": 20` in der Aufstellung, −20 bis 100 mm): eine Greifer-Variante des Hand-E.
  Gestreckt wird, was von den Fingern aus dem Gehäuse ragt (ab 0,10475 m vor `tool0`, 47 mm lang),
  entlang der Anfahrachse, sodass die Fingerspitzen um die Verlängerung weiter vorn liegen – überall
  mit derselben Abbildung (`graspsim/fingers.py`): in Isaac Sim die Finger-Meshes samt Kollidern
  (GraspSim und Demo-Aufnahme, `robot.py: stretch_finger_prims`), der TCP zwischen den Fingerbacken
  (`RobotSpec.with_fingers`; bei +20 mm 0,1621 statt 0,145 m), die Finger-Sphären der `ur5e.yml`
  beim Laden (`controller.py: _stretch_finger_spheres`, ab etwa +30 mm mit zusätzlichen Sphären,
  damit die Abstände bleiben), der Hand-E der 3D-Ansichten und der Grasp Sampler (siehe „Greifer“).
  GraspSim plant mit den Griffen der Variante (`grasps_hand_e_finger20mm.hdf5`), wo eine Szene sie
  hat, sonst mit `grasps_hand_e.hdf5`: Bei längeren Fingern bleibt deren Gehäuse weiter weg vom Objekt
  als beim Sampeln, die Finger liegen in seinem Umriss – es fehlen nur die tieferen Griffe. Kommt die
  Datei der Variante dazu, plant GraspSim die Szenen neu. Die Episoden vermerken die Verlängerung
  (`finger_extension`, ihr TCP in `tcp_offset`). Der Sphären-Editor zeigt und speichert die Sphären
  für die normalen Finger. Fehlt das Feld, gilt 0.
- **Kameras an der Hand** („Robot Config“ → „Kameras an der Hand“, `"camera":
  "realsense_1280x720.json"` in der Aufstellung, mehrere als `"cameras": [...]`): cuRobo plant nur mit den Kollisionssphären von
  Roboter und Greifer – eine Kamera am Flansch fährt für ihn nicht mit und damit durch Objekte
  hindurch. Mit einer Kamera in der Aufstellung bekommt der Planer Sphären für ihr Gehäuse und für
  die Halterung bis zum Greifer, berechnet aus der Kameradatei in `demo_recorder/cameras/`
  (`graspsim/camera_mount.py`): `hand_eye` sagt, wo sie sitzt, `collision`, was sie ist. Wird die
  Kamera versetzt, reicht die neue Zahl in der Datei; die Sphären folgen von selbst. Das Gehäuse wird
  lückenlos überdeckt, die Reihe der Halterung läuft bis zur nächsten Greifer-Sphäre. Sie sitzen auf
  einem eigenen Glied (`camera_mount`) am Flansch, drehen und strecken sich also nicht mit dem
  Greifer, und gelten auch gegen das Zielobjekt: Griffe, bei denen die Kamera anstößt, finden keine
  Trajektorie mehr. Rosa zeigt sie die Ansicht „Robot Config“, im Sphären-Editor erscheinen sie
  nicht (sie stehen in keiner Robot-Config). Eine neue Kamera oder Kalibrierung gilt als neue
  Fassung der Aufstellung: GraspSim plant ihre Szenen neu („Fertige Szenen neu testen“ übernimmt die
  alten Trajektorien dann nicht), die alten wandern nach `earlier/`. Die Demo-Aufnahme nimmt mit
  den Kameras der Aufstellung auf, jede mit ihrer eigenen Datei (`--cameras`: alle oder die
  genannten), dazu mit ihren festen Kameras; eine Aufstellung ganz ohne Kamera nimmt nicht auf.
  Gegen die Kamera schützt das Planen nur auf dem Weg zum Griff: Das
  Anheben der Demo und die Tests danach prüfen keine Kollisionen. Ohne Aufstellung gibt es keine
  Kamera.
  Mit Kamera `--controller_batch_size` 60 statt 200 nehmen: Gemessen (UR5e, scenes_6/scene_2, ein
  Objekt) fand Batch 200 von 1772 Griffposen keine einzige, Batch 60 aus denselben Griffen 90 % –
  so viel wie ohne Kamera. cuRobo meldet dabei keinen Fehler; die Ursache ist nicht geklärt.
- **Nur planen** (`--plan_only`): nur die Trajektorien je Szene, ohne Greiftest und ohne
  `dataset.json` – deutlich schneller.
- **Startvarianz** (Abschnitt „Startvarianz“ im Formular): Damit die Demos nicht alle gleich
  beginnen, startet jede Trajektorie in einer eigenen Stellung nahe der Startstellung. Ihr TCP ist
  zufällig gleichverteilt um bis zu ±`--start_variance_xy` in x/y und ±`--start_variance_z` in z
  verschoben (Welt-Achsen) und um bis zu ±`--start_variance_rot` Grad je TCP-Achse gedreht
  (Standard 0,05 m, 0,03 m, 10°). Die Gelenke findet cuRobos IK ausgehend von der Startstellung:
  kollisionsfrei, der Arm in derselben Konfiguration. Der Bereich ist für alle Objekte derselbe,
  nicht über dem jeweiligen Objekt, damit die Startpose das Ziel nicht verrät. Der erste Wegpunkt
  jeder Trajektorie ist ihr Start; der Greiftest setzt den Arm vor jedem Griff dorthin, die
  Demo-Aufnahme beginnt jede Episode dort. `--start_seed` macht die Starts wiederholbar (je Szene
  aus Seed und Ordnername). Die Varianz steht in `trajectorys.json` und `setup.json`; Ausgaben mit
  anderer Varianz zählen nicht und werden neu geplant. Alle drei Werte 0 = immer die Startstellung.
- **Ohne Aufstellung** bleibt GraspSim beim Alten: der Franka um 90° geneigt, je Objekt versetzt,
  die Ausgabe neben der `scene.yaml` (`trajectorys.json`, `dataset.json`, beim UR5e `*_ur5e.json`).

Der UR5e ist in beiden derselbe: UR5e + Robotiq Hand-E ohne Anbauteile, die Finger schließen entlang
`tool0`-y (wie die Finger des Franka in den Greifposen), der TCP liegt 0,145 m hinter `tool0`. cuRobo
plant dafür `wrist_3_link` – in jedem `ur5e.urdf` gleich, ob `tool0` darin verschoben ist oder nicht
– auf die um den TCP zurückversetzte Greifpose; die Kollisionssphären sind graspsims eigene
`robot_configs/curobo/ur5e.yml` (die des lokalen cuRobo mit dem Hand-E). Der Hand-E ist das
Isaac-Sim-Asset (`Isaac/Robots/Robotiq/Hand-E/` des 6.0-Asset-Pakets, ohne `.thumbs/`), das graspsim
in `graspsim/assets/robotiq_hand_e/` mitbringt – ohne Nucleus-Server; der Arm kommt aus Isaacs
Assets (`OMNI_SERVER`).

Die Finger des Hand-E (in Isaac Sim gemessen): Slider 0 ist offen (50 mm zwischen den Fingerspitzen,
so stehen Startstellung und Kollisionssphären), geschlossen wird Richtung −0,025 – nicht wie in
`pl/pl.py` Richtung +0,025, das öffnet auf 100 mm. In graspsim treibt sie ein Antrieb wie beim
Franka an (Beschleunigung, Steifigkeit 6000, Dämpfung 1000, höchstens 40 N). Mit dem Kraftantrieb
aus `pl/pl.py` (100 N) schlug der zuerst ankommende Finger die 20-g-Objekte weg oder drückte durch
sie hindurch: graspsims Objekte nehmen je Physikschritt höchstens 1 N·s Kontaktimpuls auf, bei
1/60 s also 60 N. Mit den Franka-Griffen aus `scene_0` hielten so 10 von 15 statt 0–1.

## Kollisionssphären (cuRobo)

cuRobo plant mit Kugeln statt mit Meshes: Eine Robot-Config legt unter `collision_spheres` für jedes
Glied Sphären fest – Mittelpunkt im Koordinatensystem des Glieds, Radius –, entweder direkt
(`ur5e.yml`) oder in einer eigenen Datei, die sie nennt (`franka.yml` → `spheres/franka_mesh.yml`).
Der Sphären-Editor zeigt sie auf dem Roboter selbst, ohne Isaac Sim: Gerüst und Gelenke kommen aus
dem `urdf_path` der Config, die Meshes (Collada, STL, OBJ) aus deren `asset_root_path`, beides unter
cuRobos `assets/`.

Bearbeiten lassen sich die Robot-Configs aus zwei Ordnern (Auswahl oben im Editor, nach Ordner
gruppiert):

- **cuRobo** – `<CUROBO_CONTENT_DIR>/configs/robot/*.yml`, die Configs des cuRobo der lokalen
  Isaac-Sim-Installation (dort editierbar installiert: was hier gespeichert wird, nutzt cuRobo auf
  dem Host).
- **graspsim** – `graspsim/robot_configs/curobo/*.yml`, graspsims eigene `franka.yml` und
  `ur5e.yml`. Die Sphärendatei der Franka findet cuRobo über `external_robot_configs_path` in
  `graspsim/robot_configs/curobo/franka_mesh.yml`; die UR5e hat ihre Sphären (mit dem Hand-E) in der
  Config selbst – angelegt als Kopie der `ur5e.yml` des lokalen cuRobo.

### Welche Config die Karte öffnet

- **GraspSim** – die, mit der ein Lauf rechnet, so gewählt wie graspsims `load_robot_spec`: der
  Roboter der Aufstellung, sonst aus `--robot`, sonst aus der Robot-Config (TOML, ohne Angabe
  franka); die Config aus deren `robot_cfg_path`, sonst die eigene des Roboters aus `robot.py` (die
  graspsim-API liest sie mit `ast` heraus). Also `graspsim:franka.yml` bzw. `graspsim:ur5e.yml`.
- **Demo-Aufnahme** – dieselbe wie GraspSim für den Roboter der Aufstellung bzw. aus `--robot`:
  die eigene Config des Roboters aus graspsims `robot.py`, also ebenfalls `graspsim:franka.yml`
  bzw. `graspsim:ur5e.yml`. Die demo_recorder-API liest sie genauso heraus; dafür hängt der
  Container `./graspsim` nur lesend als `/graspsim` ein.

graspsim im Container nimmt für beide Roboter graspsims eigene Config – gespeicherte Änderungen
gelten ab dem nächsten Lauf. Die `ur5e.yml` des lokalen cuRobo (`CUROBO_CONTENT_DIR`) nutzt es
nicht; Änderungen dort erreichen graspsim nicht mehr.

### Oberfläche

- **3D-Ansicht** – der Roboter in cuRobos Retract-Pose (`cspace.retract_config`, `lock_joints`),
  mit den visuellen oder den Kollisions-Meshes des URDF oder ohne, halb durchsichtig; die Sphären in
  der Farbe ihres Glieds. Klick auf eine Sphäre wählt sie, ihre Pfeile verschieben sie entlang der
  Achsen ihres Glieds (oder der Welt). Doppelklick auf den Roboter setzt eine neue Sphäre an die
  Stelle, so tief wie ihr Radius unter die Oberfläche – mit dem Radius der gewählten bzw. dem
  typischen ihres Glieds.
- **Glieder** – alle mit Sphären oder in `collision_link_names`, mit Anzahl, ein- und ausblendbar,
  markiert: *ignoriert* (nicht in `collision_link_names`, cuRobo lässt sie weg), *fehlt* (in
  `collision_link_names` ohne Sphären – cuRobo bricht dann beim Laden ab), *extra* (von
  `extra_collision_spheres` ersetzt). Darunter die Sphären des gewählten Glieds; „Neu" setzt eine in
  die Mitte seiner Meshes.
- **Ausgewählte Sphäre** – Mittelpunkt und Radius in Metern, Radius auch per Schieberegler
  (logarithmisch, 2 mm bis 25 cm), Duplizieren, Löschen.
- **Gelenke** – ein Schieberegler je Gelenk (Mimic-Gelenke folgen), zurück auf Retract oder Null:
  die Sphären in anderen Posen prüfen.
- **Eigenkollision (wie cuRobo)** – die Sphärenpaare, die sich in der gezeigten Pose überschneiden,
  tiefste zuerst, im Bild rot. Gerechnet wie in cuRobos `_build_collision_model`: nur Sphären aus
  `collision_link_names`, keine Paare innerhalb eines Glieds oder aus `self_collision_ignore`;
  Kontakt ab beiden Radien plus `self_collision_buffer` beider Glieder (`collision_sphere_buffer`
  zählt nur gegen die Welt). Dazu die Zahl der Paare, die cuRobo prüft. Gegen cuRobo selbst
  nachgerechnet (12 Configs, je 4 Posen): Sphärenmittelpunkte auf unter 0,001 mm gleich, die tiefste
  Überschneidung exakt gleich.
- **Speichern** (Strg+S) – dorthin, woher die Sphären kamen. Nutzen weitere Configs dieselbe
  Sphärendatei (`franka.yml` und `franka_mobile.yml`), steht das oben im Editor.

Tasten: Entf löschen, Strg+D duplizieren, +/− Radius ± 1 mm, Strg+Z / Strg+Y rückgängig /
wiederholen, Esc Auswahl aufheben bzw. schließen. Ungespeicherte Änderungen fragen beim Schließen und
beim Wechsel der Config nach. Die Anzeige-Einstellungen merkt sich der Browser.

### Wie gespeichert wird

`robot_spheres/` ist ein kleiner Dienst (FastAPI, eigenes Image, Port 5070 nur im Compose-Netz). Er
bindet `<CUROBO_CONTENT_DIR>/configs/robot` und `graspsim/robot_configs/curobo` schreibend ein,
`<CUROBO_CONTENT_DIR>/assets` nur lesend, und läuft als Host-User: Gespeichertes behält Besitzer und
Rechte.

- Ersetzt wird nur der Block `collision_spheres`, und darin nur, was sich geändert hat: Eine
  unveränderte Sphäre behält ihre Zeilen samt Kommentar und Zahlenformat, eine neue oder geänderte
  wird im Stil ihres Glieds geschrieben. Alles außerhalb des Blocks bleibt Zeichen für Zeichen.
  Kommentare an gelöschten oder geänderten Sphären gehen mit ihnen.
- Vor dem Schreiben wird die neue Datei geladen und mit der alten verglichen: Sie muss sich genauso
  lesen, nur mit den neuen Sphären – sonst wird nichts geschrieben.
- Die Fassung davor kommt nach `robot_spheres/backups/curobo/…` bzw. `…/graspsim/…`, mit Uhrzeit im
  Namen (`ur5e.20261009-143012.yml`).
- Hat sich die Datei seit dem Laden geändert (von Hand, in einem zweiten Tab), lehnt der Dienst das
  Speichern ab; der Editor bietet dann „Neu laden" an.

### Grenzen

- Gezeigt wird, was im URDF steht – und an jedem UR der Robotiq Hand-E, den graspsim und demo_recorder
  in Isaac Sim anbauen (siehe „Hand-E auf der Seite“): Er gehört zu den visuellen Meshes des Glieds
  `flange` (in der Ansicht Kollision fehlt er), seine Sphären stehen an `wrist_3_link`.

### Hand-E auf der Seite

Die URDFs der cuRobo-Configs haben keinen Greifer. Den Hand-E zeigen alle 3D-Ansichten mit UR (Sphären-
Editor, Robot Config, Testsatz-Vorschau, Episoden) aus `web/public/models/hand_e.json`: die Meshes
und Fingergelenke des Isaac-Sim-Assets, das graspsim einbaut (`graspsim/robot.py`: `gripper_usd`),
je Körper und Farbe. Montiert wie dort (`gripper_offset`, `gripper_orientation`): `base_link` 0,09165 m
vor URs `tool0`, um 90° um x gedreht – die Finger schließen entlang `tool0`-y; bei einer Aufstellung
mit „Finger entlang x“ zusätzlich um 90° um `tool0`-z (`gripperYaw`, `handEMatrix`), im Sphären-Editor
mitsamt den Sphären von `wrist_3_link` (umschaltbar „Finger y/x“, anfangs wie die Aufstellung der
Seite; die Zahlen bleiben die der Config, für den ungedrehten Greifer). Die Finger stehen auf
`Slider_1`/`Slider_2` (0 = 50 mm offen; in den Episoden die aufgezeichneten Werte), sonst offen
(`web/src/lib/handE.js`, eingehängt in `urdfRobot.js`). Neu erzeugen aus dem Asset
(`graspsim/assets/robotiq_hand_e/`) mit Isaacs USD-Bibliotheken im graspsim-Image:
`web/scripts/export_hand_e.py` (Aufruf im Kopf der Datei).
- Mesh-Pfade gelten relativ zu `asset_root_path` (wie in cuRobo), `package://<paket>/` als
  `asset_root_path` selbst. Fehlende Meshes nennt der Editor; der Roboter steht dann nur als Gerüst
  mit Sphären da (z. B. `ur3.urdf`: dessen Meshes fehlen in cuRobos `assets/`).
- Collada-Dateien werden ohne ihre `up_axis` gelesen – die Eckpunkte gelten im Koordinatensystem des
  Glieds, wie bei ROS-Werkzeugen und cuRobo.

## Registrierung

Der Reiter **Registrierung** ist der frühere Reiter „Kalibrierung“ der data_acquisition-GUI aus
`~/cali_demo` (dort `http://<rechner>:5000`), mit denselben Bedienelementen: Live-Kamera,
Freedrive, Trajektorie aufnehmen und speichern, einen Bereich davon mit einem Foto je Pose abfahren
(„Start + Fotos“) oder nur anfahren, Foto überlagern, Greifposen aus einem `pendant_dataset*.json`
anfahren bzw. alle greifen und ablegen, die Aufricht-Grenze des Teleop-Controllers und – als
Abschnitt **Registrierung** – eine Aufnahme an die RegistrationPipeline geben. Die Bedienung im
Einzelnen steht in `registrierung/KALIBRIERUNG.md` (aus `~/cali_demo/README.md` übernommen). Oben auf der Seite
liegt der Software-**Stopp** (mit „Weiter“/„Abbrechen“), der in der GUI in der Titelleiste lag –
keine Sicherheitsfunktion, die ist der Not-Halt am Pendant.

**Dienste** (`docker-compose.yml`, alle im Host-Netz, eine ROS-Domain, Cyclone DDS mit
`registrierung/data_acquisition/cyclonedds.xml`, das die Adresse dieses PCs im Roboternetz festlegt):

| Dienst | Was |
|---|---|
| `registrierung` | Backend der Seite und der Demo-Aufnahme (Real): `api_server` von data_acquisition auf `REGISTRIERUNG_API_PORT` (8302), mit seinen Kalibrier-Routen (`/api/calib/*`, `calib_api.py`), der Registrierung (`registration_api.py`) und den Aufnahme-Routen (Aufgaben, Topics, Phasen); Annotation und Policy-Demo aus. Quelltext gemountet, colcon baut bei jedem Start |
| `recorder` | `recorder_node` von data_acquisition, das `ros2 bag record` der Demo-Aufnahme (Real): Bags nach `REAL_DEMOS_DIR/<Aufgabe>/bag_<Zeit>/` (als root). Gleiches Image wie `registrierung` |
| `camera_tf` | `registrierung/realsense/camera_tf.py`: die kalibrierten Kameraposen aus `calib_data/camera_calibration.json` auf `/tf_static`, damit sie in jedem Bag stehen. Gleiches Image wie `registrierung` |
| `realsense` | die RealSense-Kameras: Streams, ungeschnittene Vorschau, Snapshot-Dienst für die Fotos (`CAMERA_CONFIGS` in `registrierung/realsense/humble/src/main_multicam.py`). Kameras dürfen im Betrieb an- und abgesteckt werden: Eine fehlende Kamera startet, sobald sie da ist. Eine Kamera, die 5 s lang kein Bild liefert, wird neu gestartet, und hängt sie noch am USB, bekommt sie vorher einen Hardware-Reset. Dafür bindet der Container das ganze `/dev` des Hosts live ein. |
| `ur_driver`, `ur_servo`, `ur_move_group`, `ur_mover` | UR5e-Treiber, MoveIt Servo, move_group (OMPL + Pilz), ur_mover (`/move_joints`, `/move_to_pose`, Freedrive) |
| `gripper` | Robotiq Hand-E über das URCap |
| `spacenav`, `il_controller` | SpaceMouse und Teleop-Controller (dessen `z_alignment_threshold` ist die „Aufricht-Grenze“) |

Die **Registrierung** einer Aufnahme läuft wie in `~/cali_demo` außerhalb dieser Compose: der
`registrierung`-Container startet über den Docker-Socket die eigene `compose.yaml` der
RegistrationPipeline (`REG_PIPELINE_DIR`, Dienste `registration` und `simulation`). Sie kopiert
`captures/<run>` als `scenes/scene_<NNNN>` auf die Platte (`REG_DRIVE`). Die `compose.yaml` der
Pipeline nennt ihre Pfade auf der Platte selbst – sie müssen zu `REG_DRIVE` passen.
Der `simulation`-Dienst (Isaac Sim 6.0) behält seine Shader- und Material-Caches in
`REG_PIPELINE_DIR/isaac-sim-cache` (etwa 3,3 GB). Jeder Lauf startet einen neuen Container, und
ohne diesen Ordner würde er die RTX-Shader jedes Mal neu kompilieren: rund 2 Minuten mehr. Wird
der Ordner gelöscht oder der NVIDIA-Treiber aktualisiert, ist nur der nächste Lauf wieder langsam.

Der Code der Pipeline liegt seit 2026-12-18 als Kopie in
[`registration_pipeline/`](registration_pipeline/README.md) (ohne Gewichte, Templates und Läufe);
dort steht auch, wie sie auf einem neuen Rechner eingerichtet wird. Auf dem Roboter-PC zeigen
`REG_PIPELINE_DIR` und `REG_CODE_DIR` weiter auf die Originale.

**Szene für Sampler und GraspSim:** Ist ein Lauf durch (Registrierung und Simulation mit Exit 0),
schreibt das Backend die gewählten Objekte der Aufnahme (`metadata.json`, „Objekte wählen“) als
Szene in der Form des scene_samplers (wie `scenes_test/scene_1/scene.yaml`) nach
`/share/real_scenes/scene_<k>/` (auf dem Host `SCENES_DIR/real_scenes`, `k` ab 0, in
`registration.json` vermerkt). Sampler und GraspSim lesen sie wie jede andere Szene
(Szenen-Verzeichnis `/share/real_scenes`):

- `scene.yaml`: je Objekt `position` = `T_sim.translation`, `orientation` = `T_sim.quat_xyzw`
  unverändert (die Werte stehen trotz des Namens in der Reihenfolge w, x, y, z, wie die scene.yaml
  sie will), `scale: [0.001, 0.001, 0.001]` (Scans in mm), `file_path`
  `/share/realassets_scaled/<Objekt>/scaled_mesh.usd`, `name` der Objektname – dazu der Tisch wie
  in jeder Szene und `grasp_path` im eigenen Ordner. `T_sim` ist die Lage, in der das Objekt in der
  Simulation ruhig auf dem Tisch liegt. `T_drift` wird nicht verwendet.
- Der Tisch in der `scene.yaml` ist der, den die Simulation zufällig gezogen hat (seit 11.12.2026;
  `scene_sampler/scene.py` in `~/OptiSim` schreibt seinen Namen als `table` unter `T_center`). Die Höhe der
  Objekte gehört zu diesem Tisch; für den echten Roboter zählt nur ihre Lage zu ihm, und die ist bei jedem
  gleich. Nennt die Simulation keinen Tisch, steht `table.usd` da, mit Warnung, wenn die Höhe nicht passt.
- `registration_poses.yaml`: die `synth/scene.yaml` der Simulation unverändert. Daraus nimmt
  GraspSims Pendant-Export `T_pre` und `T_center` (`T_base_grasp = Trans(−T_center) · T_pre ·
  T_sim⁻¹ · T_grasp_sim`, `graspsim/pendant_export.py`) und warnt, wenn die Pose in der scene.yaml
  vom `T_sim` abweicht – **die Posen der scene.yaml also nicht nachträglich ändern**.

Ein gewähltes Objekt ohne registrierte Pose fehlt in der scene.yaml, ein fehlendes Mesh oder ein
`T_center` mit Drehung (bricht den Pendant-Export ab) nennt die Meldung des Laufs. Eine erneute
Registrierung derselben Aufnahme schreibt ihren Ordner neu, außer es liegen dort schon Griffe
(`grasps*.hdf5`) – die gehören zu den alten Posen, dann bekommt sie den nächsten freien Ordner.
Geschrieben wird als `SAMPLER_UID`/`SAMPLER_GID`, damit der Sampler dort seine `grasps.hdf5`
anlegen kann (`registration.py`: `write_real_scene`, `registration_api.py`: `_real_scene`).

Alle diese Dienste sind das **Profil `registrierung`**. `COMPOSE_PROFILES=registrierung` in der
`.env` schaltet es ein: dann startet `docker compose up -d` sie mit, sonst nicht (auf einem Rechner
ohne Roboter die Zeile weglassen – der Reiter zeigt dann „nicht erreichbar“). Die Images heißen
`graspit_*` (`graspit_data_acquisition`, `graspit_realsense`, `graspit_spacenav`,
`graspit_il_controller`, `graspit_gripper`, `graspit_ur_robot`), damit ein Build in `~/cali_demo`
sie nicht ersetzt. Sie sind am 2026-12-09 per `docker tag` aus dessen Images entstanden; gebaut wird
nur mit `--build`, aus `registrierung/` (`graspit_realsense` kompiliert librealsense mit CUDA – lange).

**Unabhängig von `~/cali_demo`:** Quelltext (`registrierung/`), Daten (`registrierung/calib_data`,
`registrierung/labels`, Bags in `REAL_DEMOS_DIR`), Aufgaben (`registrierung/data_acquisition/data/tasks.json`)
und Images gehören GraspIt_web; die Daten sind am 2026-12-09 aus `~/cali_demo` kopiert. `~/cali_demo`
kann gelöscht werden, ohne dass hier etwas fehlt.

**Nur ein Roboter-Stack zugleich**: `~/cali_demo`, `~/demo` und dieser fahren denselben Arm, dieselben
Kameras und denselben Greifer. Vorher die anderen stoppen (`cd ~/cali_demo && docker compose down`).
Der Roboter verbindet sich zu diesem PC zurück: Im External-Control-URCap am Pendant muss dessen
Adresse im Roboternetz als Host IP stehen, und das Roboterprogramm muss laufen.

```bash
docker compose up -d                          # mit COMPOSE_PROFILES=registrierung: alles
docker compose logs -f registrierung recorder # der erste Start baut erst die ROS-Pakete
docker compose restart registrierung          # nach Änderungen in registrierung/data_acquisition/
docker compose up -d --build web              # nach Änderungen an der Seite (web/src/pages/RegistrierungPage.jsx,
                                              # web/src/components/registrierung/)
```

Einstellungen in der `.env` (Vorlage mit Erklärungen: `.env.example`):

| Variable | Wofür |
|---|---|
| `COMPOSE_PROFILES` | `registrierung` startet Backend und Roboter-Stack mit |
| `REGISTRIERUNG_API_PORT` | Port des Backends auf dem Host (Standard 8302) |
| `ROS_DOMAIN_ID` | ROS-Domain des Roboter-Stacks (61) |
| `UR_ROBOT_IP` | UR-Steuerung (auch das Greifer-URCap) |
| `UR_TCP_Z_M` | Flansch → Werkzeugspitze entlang Z in Metern, muss dem aktiven TCP am Pendant entsprechen |
| `DATA_ACQUIS_CAMERAS` | die Streams der Seite (`name=/topic`), passend zu `CAMERA_CONFIGS` |
| `DATA_ACQUIS_CALIB_CAMERA`, `DATA_ACQUIS_CALIB_SNAPSHOT` | Start-Stream der Seite, Snapshot-Dienst der Foto-Kamera |
| `CALIB_DATA_DIR`, `CALIB_LABELS_DIR` | `trajectories/` und `captures/` bzw. der Objektkatalog – leer: `registrierung/calib_data` und `registrierung/labels` |
| `REAL_DEMOS_DIR` | die Bags der Demo-Aufnahme (Real) – hier `/mnt/data/share/demos_real`, auf der Platte neben den Sim-Demos |
| `DATA_ACQUIS_REGISTRATION`, `REG_PIPELINE_DIR`, `REG_CODE_DIR`, `REG_DRIVE`, `REG_MEDIA_DIR` | die Registrierung: an/aus, Pipeline, ihr Code (`Runs/`, `templates/objects/`), Ordner auf der Platte mit `scenes/` und `realassets_scaled/`, und wo die Platte eingehängt ist |

Die Seite selbst: `web/src/pages/RegistrierungPage.jsx` (Status-Abfrage, Stopp) und die Panels aus
der GUI in `web/src/components/registrierung/` (kopiert, nur die Importe angepasst), die API in
`web/src/api/registrierung.js`.

## Demo-Aufnahme (Real)

Der Reiter **Demo-Aufnahme (Real)** ist der Reiter „Data acquisition“ der data_acquisition-GUI aus
`~/cali_demo`, ohne dessen Erkennungs-Werkzeuge (Ablageorte, Greifrechtecke): Kamerabild (alle anderen
Kameras klein darüber, ein Klick holt eine in die große Ansicht; die kleinen holen etwa dreimal je
Sekunde ein Einzelbild über `/api/camera/<name>/frame`, statt je einen Stream zu belegen – der
Browser hält zu einem Host nur sechs Verbindungen), **Aufgabe**
wählen/anlegen/bearbeiten (Topics, Phasen, Wegpunkte, Greifposen – `registrierung/data_acquisition/data/tasks.json`,
anfangs dieselben Aufgaben wie dort; „Standard-Topics“ wählt bei einer neuen Aufgabe Farbe, Tiefe und
Intrinsik der drei Kameras, Arm, TF und Greifer – `DEFAULT_TOPICS` in `TaskEditorDialog.jsx`;
„Aufgabe löschen“ unten links beim Bearbeiten löscht nur die Aufgabe, ihre Bags bleiben),
**Aufnahme starten/beenden**, „Zur Startposition fahren“, „Wegpunkte
abfahren“, die **Phasen** während der Aufnahme und die **Topics** mit ihrer Rate. Backend ist der
`registrierung`-Dienst, die Bags schreibt der `recorder`-Dienst nach
`REAL_DEMOS_DIR/<Aufgabe>/bag_<Zeit>/`. Oben liegt derselbe Software-Stopp wie auf der Registrierung.

**Kameradaten in den Bags:** Neben Farb- und Tiefenbild sendet jede Kamera ihre Werks-Intrinsik,
umgerechnet auf den gesendeten Ausschnitt (`…/color/camera_info`, `…/depth/camera_info` – beide gleich,
weil das Tiefenbild auf das Farbbild ausgerichtet ist). `/tf_static` schreibt der Recorder an den
Anfang jedes Bags, weil es nur einmal beim Start der Sender kommt. Darin stehen auch die
Kameraposen: der Dienst `camera_tf` sendet sie aus `registrierung/calib_data/camera_calibration.json`,
die Flanschkameras in `tool0`, die feste in `base`, mit der `frame_id` ihrer Bilder als Frame. Eine neue
Kalibrierung gilt, sobald sie in dieser Datei steht, ohne Neustart. Beides braucht `/tf` und
`/tf_static` in den Topics der Aufgabe. `tool0 → camera_link` ist ein fester älterer Wert aus
`ur_gripper_launch.py`, keine dieser Kalibrierungen.

**Greifposen aus GraspSim:** In „Aufgabe bearbeiten“ → „Vordefinierte Greifposen“ stehen neben den
`pendant_dataset*.json` unter `calib_data` die Pendant-Exporte von GraspSim (Knopf
„Pendant-Export“ auf der GraspSim-Seite für eine registrierte Szene, liegt dann unter
`real_scenes/scene_<k>/setups/<Aufstellung>/`), angezeigt als „GraspSim: scene_0 · Aufstellung ·
Testsatz“; ältere Stände in `earlier/` nicht. Mit Greifposen fährt „Aufnahme starten“ für jedes Objekt
seinen Griff mit Rang 1 ab, ein Bag je Objekt (`calib_api.py`, `/grasps/record`): über das Objekt
(ohne Aufnahme), Aufnahme an, senkrecht runter, greifen, hoch, Aufnahme aus; dann wartet der Arm, bis
der Greifer geöffnet und das Objekt abgenommen ist. Jeder Bag bekommt eine `grasp.json`, ein
Fehlgriff endet auf `_fehlgriff`. Der TCP kommt aus dem Export (GraspSims `tcp_offset`, beim Hand-E
145 mm und 90° Fingerdrehung); weicht der echte ab, ihn in der Aufgabe eintragen.

**Episoden ansehen:** Der Knopf unter der Aufgabe (mit der Zahl ihrer Bags) öffnet dasselbe Fenster wie bei
der Demo-Aufnahme (Sim): Farbbild und Tiefe jeder Kamera, die Wiedergabe in 3D und die Kurven, alles im
selben Schritt, mit Abspielen einer oder aller Episoden. Neueste zuerst; haben mehrere Aufgaben Bags, steht
oben ihre Auswahl, auch für gelöschte Aufgaben und Bags ohne Aufgabe. Was anders ist als in der Simulation:

- Ein **Schritt** ist ein Farbbild der Hauptkamera (419, sonst die erste an der Hand). Die anderen Bilder,
  Gelenke und Posen sind die zeitlich nächsten nach dem Zeitstempel der Aufnahme, nicht der Ankunft – die
  Bilder kommen 15 bis 70 ms später an. Eine Kamera an der Hand steht, wo der TCP (500 Hz) sie hinstellt.
- **Tisch und Objekte** kommen aus der registrierten Szene: `grasp.json` nennt den Pendant-Export, der die
  Szene und die Aufstellung. Die Objekte liegen, wo sie registriert wurden (x, y, Drehung; die Höhe aus der
  Simulation). Ohne Greifposen aufgenommen, oder fehlt die Datei unter `calib_data` oder die Szene
  inzwischen, zeigt 3D nur den Roboter.
- Die **Objektbahn ist angenommen**, nicht gemessen: Das gegriffene Objekt bewegt sich fest mit dem TCP, solange
  der Greifer meldet, dass er etwas hält.
- **Punktwolke und Sichtpyramide** brauchen die Kalibrierung im Bag (`/tf_static`, `camera_info` – seit
  2026-12-11). Unter der Punktwolke ist der Tisch durchsichtig: Die Kameras messen ihn 5 bis 12 mm zu tief.
- Zielmaske, Soll-Gelenke und „Soll − Ist“ gibt es nicht. Die Öffnung des Greifers ist aus seiner Position
  (0 bis 255) umgerechnet. Geklickte **Phasen** stehen neben dem Schrittzähler.
- **Löschen** verschiebt den Bag nach `REAL_DEMOS_DIR/.trash/<Aufgabe>/`, von wo er sich von Hand
  zurückholen lässt.

Gelesen werden die Bags vom Dienst `demo_recorder` (`demo_recorder/real_episode.py`,
`api/real_episodes.py`), der dafür `REAL_DEMOS_DIR` und `calib_data` eingebunden hat – ohne ROS und auch,
wenn der Roboter-Stack nicht läuft.

Vor jedem Start lädt die Seite die Aufgabe neu, damit der Recorder ihre Topics und ihren Ordner
kennt, auch wenn er seit dem Laden neu gestartet ist. Die Seite: `web/src/pages/DemoRealPage.jsx`,
die Panels der GUI in `web/src/components/demoReal/` (kopiert, deutsch).

## Ohne Docker entwickeln

- **Sampler-API**: Python 3.11 mit `grasp_sampler/sampler/requirements.txt` und
  `grasp_sampler/requirements.txt`, dann `python grasp_sampler/api/server.py` (Port 5050).
  Ohne Docker ist jeder absolute Pfad direkt erreichbar; YAMLs mit `/share/...` brauchen dann
  ein `/share` auf dem Host.
- **graspsim-API**: `/isaac-sim/kit/python/bin/python3 graspsim/api/server.py` im
  graspsim-Container, oder lokal mit `GRASPSIM_PYTHON=~/.local/share/ov/pkg/isaac-sim-2023.1.0-hotfix.1/python.sh`.
- **demo_recorder-API**: `/isaac-sim/kit/python/bin/python3 demo_recorder/api/server.py` im
  demo_recorder-Container (Port 8301), lokal mit `DEMO_PYTHON=.../python.sh`.
- **robot_spheres-API**: Python 3.11 mit `robot_spheres/requirements.txt`, dann
  `CUROBO_CONTENT_DIR=<…/curobo/src/curobo/content> python robot_spheres/api/server.py` (Port 5070);
  graspsims Configs findet sie neben `robot_spheres/`, Sicherungen schreibt sie nach `robot_spheres/backups/`.
- **Seite**: Node ≥ 18, `cd web && npm ci && npm run dev` – Vite auf :5173 leitet `/api/sampler`
  an `localhost:5050`, `/api/spheres` an `localhost:5070`, `/api/graspsim` an `localhost:8300` und
  `/api/demo` an `localhost:8301` und `/api/registrierung` an `localhost:8302` weiter (andere
  Adressen: `SAMPLER_API=... SPHERES_API=... GRASPSIM_API=... DEMO_API=... REGISTRIERUNG_API=...
  npm run dev`).
