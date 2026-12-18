# Testsätze

GraspSims Testsätze: die Tests, die ein Griff nach dem Schließen durchläuft (Heben, dann Linear,
Pendel, Halten, Drehen am TCP, Sinus-Schütteln in beliebiger Reihenfolge und Anzahl). Je Testsatz
eine Datei `<name>.json`, angelegt und bearbeitet auf der GraspSim-Seite (Karte „Tests nach dem
Schließen“ → „Ansehen & einstellen“). Der eingebaute Testsatz `standard` steht nicht hier – er ist
in `graspsim/test_sets.py` festgelegt: die Tests, die GraspSim immer hatte.

Ein Testsatz gilt wie eine Aufstellung (`setups/`) für alle Szenen: Er wird nur hier gespeichert, die
Szene in der Vorschau des Editors dient nur der Orientierung.

Format und Bedeutung der Angaben: `graspsim/test_sets.py`. GraspSim schreibt die Ergebnisse eines
Testsatzes je Szene nach `dataset.<name>.json` (der Standard weiter nach `dataset.json`), daneben
`dataset.<name>.tests.json` mit dem Testsatz, mit dem sie entstanden sind.

Im Container: `/test_sets` (graspsim schreibt, demo_recorder liest; `docker-compose.yml`).
