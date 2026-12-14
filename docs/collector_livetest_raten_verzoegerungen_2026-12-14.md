# Collector-Livetest: Update-Raten und Verzögerungen

**Datum:** 14.12.2026 · **Skript:** `collector/fm_collect.py --watch` (Commit `3c7f7a7`) · **Ort:** auf dem Roboter `scoutmini`

## Ergebnis in Kürze

Der Collector packt jeden Scan, ohne einen zu verlieren: 7,8 Pakete pro Sekunde, so schnell wie der Lidar.
Scan und Geschwindigkeit liegen im Mittel 5 ms auseinander. Ein Scan ist beim Packen etwa 130 ms alt.
Diese 130 ms kommen fast vollständig vom Lidar, nicht vom Collector.

## Aufbau

- **Roboter:** stand still, `scoutlaunch` frisch gestartet (`scout_base_node`, `rplidar_node`, `slam_toolbox`)
- **Collector:** lief direkt auf dem Roboter, nicht über WLAN
- **Dauer:** 32 s
- **Ziel:** (2,0; 0,0) m. Es hat keinen Einfluss auf die Messung.
- **Befehl:**
  ```bash
  cd ~/fm_ws/src/Flowmatching_Implementation
  python3 collector/fm_collect.py --goal 2.0 0.0 --watch
  ```

## Update-Raten

| Größe | Rate |
|---|---|
| `/scan` (Lidar) | 7,8 Hz |
| `/odom` (Geschwindigkeit) | 50 Hz |
| Pakete vom Collector | 7,8 pro Sekunde, 0 verworfen |

Ein Paket entsteht also etwa alle 128 ms.

## Verzögerungen

| Größe | Ø | max | Bedeutung |
|---|---|---|---|
| Scan ↔ Geschwindigkeit | 5 ms | 10 ms | Abstand der Zeitstempel von Scan und zugeordneter `/odom`-Nachricht |
| Scan-Alter beim Packen | 130 ms | 136 ms | Zeit vom Zeitstempel des Scans bis zum fertigen Paket |

Nur in der ersten Sekunde gab es Ausreißer: Scan ↔ Geschwindigkeit bis 82 ms und Scan-Alter bis 394 ms.
Das liegt am Start, als der Odometrie-Puffer noch leer war. Die Werte über alle 32 s:
Scan ↔ Geschwindigkeit Ø 6 ms, max 82 ms; Scan-Alter Ø 131 ms, max 394 ms.

## Einordnung

- **Lidar und Geschwindigkeit liegen zeitlich gut zusammen.** Mit 50 Hz Odometrie ist immer eine Nachricht
  höchstens etwa 10 ms vom Scan entfernt.
- **Die 130 ms Scan-Alter entstehen im Lidar.** Sie entsprechen genau einer Umdrehung bei 7,8 Hz
  (1 / 7,8 Hz ≈ 128 ms). Der rplidar-Treiber stempelt den Scan offenbar zum Beginn der Umdrehung und schickt ihn erst
  nach dem Ende ab. Die Strahlen in einem Paket sind deshalb zwischen 0 und 130 ms alt. Der Collector selbst braucht
  nur wenige Millisekunden.
- **Folge:** Die Geschwindigkeit wird dem Beginn der Umdrehung zugeordnet. Solange der Roboter steht oder gleichmäßig
  fährt, spielt das keine Rolle. Beim starken Beschleunigen könnte es auffallen.
- **Abweichung von der Doku:** `SYSTEM.md` nennt etwa 9,2 Hz für `/scan`, gemessen wurden 7,8 Hz. Ob die
  rplidar-Konfiguration geändert wurde, ist noch nicht geprüft.

## Offen

- Die Messung zeigt nur den stehenden Roboter. Wie gut die Geschwindigkeit beim Fahren zum Scan passt, zeigt erst
  eine Testfahrt.
- Ursache für 7,8 Hz statt 9,2 Hz beim Lidar klären.

## Rohausgabe (Auszug)

```
    1 s | Pakete  7.9/s (verworfen 0) | /scan  7.9/s  /odom  39.7/s | Scan↔Odom Ø   23 ms, max   82 ms | Scan-Alter Ø  180 ms, max  394 ms
    2 s | Pakete  8.0/s (verworfen 0) | /scan  8.0/s  /odom  49.7/s | Scan↔Odom Ø    5 ms, max    8 ms | Scan-Alter Ø  129 ms, max  131 ms
    3 s | Pakete  6.9/s (verworfen 0) | /scan  6.9/s  /odom  50.3/s | Scan↔Odom Ø    5 ms, max   10 ms | Scan-Alter Ø  130 ms, max  131 ms
  …
   32 s | Pakete  7.8/s (verworfen 0) | /scan  7.8/s  /odom  50.0/s | Scan↔Odom Ø    5 ms, max   10 ms | Scan-Alter Ø  130 ms, max  130 ms

Gesamt über 32 s: Pakete 7.8/s (verworfen 0), /scan 7.8/s, /odom 49.7/s
  Scan↔Odom   Ø    6 ms, max   82 ms
  Scan-Alter  Ø  131 ms, max  394 ms
```
