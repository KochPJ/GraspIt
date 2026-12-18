# registration_pipeline – die RegistrationPipeline als Teil von GraspIt_web

Die Registrierung einer Aufnahme (Knopf „Registrierung“ auf der Seite Registrierung) läuft nicht in
GraspIt_webs eigener Compose: Das Backend `registrierung` startet über den Docker-Socket die
`compose.yaml` dieses Ordners, Dienst `registration` (SAM-6D), danach `simulation` (Isaac Sim 6.0).

Dieser Ordner ist am 2026-12-18 aus drei Orten außerhalb von GraspIt_web kopiert, damit der Code mit
im Repo liegt:

| Hier | Kopie von | Inhalt |
|---|---|---|
| `compose.yaml` | `~/RegistrationPipeline/compose.yaml` | die beiden Dienste; feste Pfade ersetzt (relativ zu diesem Ordner bzw. aus `.env`) |
| `registration/` | `~/Registration` (nur Code) | SAM-6D mit den eigenen Anpassungen: `main.py`, `run_registration.sh`, `Instance_Segmentation_Model/`, `Pose_Estimation_Model/`, `Render/`, `Dockerfile` |
| `simulation/` | eigene Dateien aus `~/OptiSim/isaacsim` | `main.py`, `run_simulation.sh`, `scene_sampler/` – der Rest dort ist NVIDIAs IsaacSim-Repo |

**Auf dem Roboter-PC läuft die Pipeline weiter aus den Originalen:** GraspIt_webs `.env` setzt
`REG_PIPELINE_DIR=~/RegistrationPipeline` und `REG_CODE_DIR=~/Registration`. Änderungen dort
erreichen diese Kopie nicht von selbst – neu kopieren, oder `.env` auf diesen Ordner umstellen
(unten).

## Nicht im Repo (`.gitignore`)

- `registration/Runs/` – die Läufe, je Szene
- `registration/templates/objects/` – die gerenderten Templates je Objekt (ohne sie bricht ein
  Lauf ab)
- `**/checkpoints/` – die Modellgewichte, ca. 5 GB
- `isaac-sim-cache/` – Isaac Sims Shader-Caches, entstehen beim ersten Lauf
- die Daten auf der Platte: `REG_DRIVE/realassets_scaled`, `REG_DRIVE/scenes`, die Tischmodelle

## Einrichten auf einem neuen Rechner

1. **Images**
   - `custom-sam6d:latest`: `docker build -t custom-sam6d:latest - < registration/Dockerfile` – das
     Dockerfile kopiert nichts, Basis ist `lihualiu/sam-6d:1.0` (Docker Hub, mit `pointnet2`).
   - `isaac-sim-docker:latest`: aus NVIDIAs [IsaacSim](https://github.com/isaac-sim/IsaacSim)
     (hier 6.0.1) nach dessen `tools/docker/README.md` bauen; `build_docker.sh` taggt standardmäßig
     `isaac-sim-docker:latest`.
2. **Modellgewichte** – die Download-Skripte wie in `registration/prepare.sh`:
   `download_sam.py`, `download_fastsam.py`, `download_dinov2.py` (in
   `Instance_Segmentation_Model/`) und `download_sam6d-pem.py` (in `Pose_Estimation_Model/`). Das
   MAE-Gewicht (`mae_pretrain_vit_base.pth`) lädt der Code selbst, wenn es fehlt.
3. **Templates** – `registration/templates/objects/<Objekt>/templates` vom alten Rechner kopieren
   oder mit `registration/render_templates.py` (BlenderProc) aus `realassets_scaled` rendern.
4. **`.env`** – `cp .env.example .env`, dann `REG_DRIVE` und `REG_TABLE_ASSETS_DIR` setzen.
5. **GraspIt_webs `.env`** – absolute Pfade, das Backend hängt sie unter demselben Pfad ein:
   ```
   REG_PIPELINE_DIR=/<pfad>/GraspIt_web/registration_pipeline
   REG_CODE_DIR=/<pfad>/GraspIt_web/registration_pipeline/registration
   ```

Von Hand, ohne die Seite: `INDEX=<NNNN> docker compose up` in diesem Ordner.

In `registration/` liegen noch ältere Hilfsskripte mit festen Pfaden (`run_docker.sh`, `demo.sh`,
`run.sh`); die Pipeline nutzt nur `run_registration.sh` und `main.py`.
