# WSL: Lokale ROS-Prozesse finden sich nicht (127.0.0.1 verliert große UDP-Pakete)

**Datum:** 14.12.2026 · **Betrifft:** Entwicklungs-PC (Windows + WSL2, `networkingMode=mirrored`, Fast DDS 3.6.2,
ROS 2 lyrical) · **Lösung:** `telemetry/fastdds_no_loopback.xml`, wird von `telemetry/open_rviz.sh` gesetzt

## Ergebnis in Kürze

Auf dem PC fanden sich zwei ROS-Prozesse nicht mehr, zum Beispiel RViz und das Zielfenster oder Dashboard. Klicks
in RViz kamen deshalb nicht an. Ursache: **Über `127.0.0.1` kommen in WSL UDP-Pakete nur bis etwa 1400 Byte an**,
größere verschwinden spurlos. Fast DDS schickt zwischen Prozessen auf demselben Rechner aber größere
Discovery-Pakete über `127.0.0.1`. Die Verbindung zum Roboter war nicht betroffen, sie läuft über die echte
Netzwerkkarte.

Abhilfe: Ein Fast-DDS-Profil erlaubt UDP nur über die Netzwerkkarte (dort kommen alle Größen an) und nutzt lokal
zusätzlich Shared Memory.

## Symptome

- RViz zeigt Karte und Lidar vom Roboter, aber Klicks mit „Publish Point“ kommen beim Zielfenster/Dashboard nicht an.
- `ros2 run demo_nodes_cpp talker` und `listener` in zwei Terminals auf dem PC: Es kommt nichts an.
- Der Roboter sieht Publisher auf dem PC sofort.
- Übersteht `wsl --shutdown` und einen Windows-Neustart. Heute um etwa 10 Uhr ging es noch, ab etwa 11 Uhr nicht
  mehr. Was sich geändert hat, ist unbekannt (keine Paket- oder Konfigurationsänderung auf dem PC gefunden).

## Diagnose

| Test | Ergebnis |
|---|---|
| ROS innerhalb eines Prozesses | ✅ |
| Roboter sieht PC-Publisher | ✅ nach 0,2 s |
| Discovery-Pakete beider lokaler Prozesse auf 239.255.0.1 mitgelesen | ✅ beide senden, verschiedene GUID-Präfixe |
| Zwei ROS-Prozesse lokal (Python, C++, jede Domain, UDP/SHM, Discovery Server) | ❌ |
| UDP zwischen zwei Prozessen über **127.0.0.1**: 100 / 1400 / 1600 / 9000 / 60000 Byte | ✅ ✅ ❌ ❌ ❌ |
| dasselbe über **192.168.2.121** (eigene LAN-IP) | ✅ alle Größen |
| UDP Roboter → PC, 100 / 1400 / 9000 Byte | ✅ alle |

Das MTU des Loopback-Interfaces steht auf 65536. Die Grenze kommt vermutlich aus dem gespiegelten Netzwerk von WSL
(Interface `loopback0` mit MTU 1500).

## Geprüfte Lösungen

| Ansatz | lokal | Roboter |
|---|---|---|
| `FASTDDS_BUILTIN_TRANSPORTS=DEFAULT?max_msg_size=1400B` | ✅ nach 0,1 s (nur mit Bereich SUBNET, nicht LOCALHOST) | ⚠️ langsam: nach 15 s erst 21 von 29 Topics |
| **Profil: UDP nur über die LAN-IP + Shared Memory** | ✅ nach 0,1 s | ✅ alle 29 Topics nach 2 s |

Das Profil (`telemetry/fastdds_no_loopback.xml`) enthält die LAN-IP als Platzhalter `@PC_IP@`. `open_rviz.sh`
ermittelt die IP beim Start über die Route zum Roboter und schreibt das fertige Profil nach
`/tmp/fastdds_no_loopback_$USER.xml` (`FASTDDS_DEFAULT_PROFILES_FILE`). So passt es auch, wenn der Router dem PC
eine andere IP gibt.

## Für eigene Terminals

Das Profil gilt nur für Programme, die über `open_rviz.sh` gestartet werden. Für andere ROS-Befehle auf dem PC
(z. B. `ros2 topic echo` gegen ein lokales Programm) vorher dasselbe setzen:

```bash
PC_IP=$(ip -4 route get 192.168.2.90 | sed -n 's/.* src \([0-9.]*\).*/\1/p')
sed "s/@PC_IP@/$PC_IP/" ~/Flowmatching/src/Flowmatching_Implementation/telemetry/fastdds_no_loopback.xml > /tmp/fastdds_no_loopback_$USER.xml
export FASTDDS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_loopback_$USER.xml
```

## Nebenbefund

Die Sandbox, in der Claude Code Befehle ausführt, blockiert Shared Memory (`/dev/shm`). ROS-Tests von Claude
müssen deshalb ohne Sandbox laufen, sonst sind die Ergebnisse irreführend.

## Offen

- Warum die Grenze seit heute Vormittag gilt, ist ungeklärt. Wenn das Problem wieder verschwindet, schadet das
  Profil nicht.
- Der Roboter wurde zwischendurch neu gestartet (gegen 11:55, nicht von Claude), `scoutlaunch` läuft wieder.
