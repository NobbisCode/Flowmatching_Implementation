# Bedienung: FM-Planer mit Regler starten (Stand 18.12.2026)

1. **Roboter einschalten.** Fernsteuerung an, Schalter **SWB oben** (Befehle vom Rechner). SWB in der Mitte = nur Fernsteuerung.
2. **Auf dem PC (WSL):** `start_fm`
   startet Roboter-Software, Netz, Regler und RViz (rund 30 s).
3. **Ziel setzen:** In RViz `p` drücken, auf die Karte klicken, im Popup **Als Ziel setzen**.
4. **Losfahren:** Oben in der Werkzeugleiste auf **Regler aus (GO)** klicken (oder Taste `g`). Der Knopf wird grün.
5. **Anhalten:** **Regler an (STOP)** klicken. Am Ziel hält der Roboter von selbst, der Knopf wird wieder rot.
6. **Beenden:** RViz schließen, dann `start_fm stop`.

**Notfall:** SWB in die Mitte (Fernsteuerung übernimmt), oder STOP in RViz.
**Karte passt nicht mehr** (Roboter verschoben): Knopf **Karte neu** (Taste `k`), danach Ziel neu setzen.
**Räder drehen nicht:** SWB oben? `ros2 topic echo /scout_status --field control_mode` muss `1` zeigen.
Bleibt es bei `0`: mit SWB oben `start_fm stop` und `start_fm`.

Mehr: [README.md](README.md), [FM_Controller/README.md](FM_Controller/README.md).
