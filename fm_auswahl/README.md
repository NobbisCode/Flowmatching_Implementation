# FM-Auswahl V5 · RViz-Vorschau

Leslies Erweiterung verwendet den vorhandenen PfadeNode und sein Modell. Die Methode step() ruft direkt nach ziehen() die hier überschriebene Methode publish() auf. Ein Prozess, kein separater observer.py, keine Übertragung der Kandidaten zum PC vor der Auswahl. Die originale Datei bleibt erhalten. Der Start erfolgt separat und das Marker-Topic wird auf /fm_preview/paths umgeleitet. Es gibt keine Ausgabe an einen Regler. Die Auswahl erscheint in RViz und im Terminal. Die V4-Topics /fahrbarkeit/status und /fahrbarkeit/markers werden hier nicht benötigt.

## Vorbereitung im eigenen freigegebenen Workspace

ZIP entpacken. Der Ordner fm_auswahl kann neben collector/ im eigenen Projekt liegen oder außerhalb des Repositories. Im zweiten Fall den absoluten Projektpfad über FM_REPO angeben. Auf dem Roboter nur in einer von den Betreuern freigegebenen Umgebung arbeiten. Keine Dateien im bestehenden Robot-Workspace ersetzen. Bei fehlender Freigabe auf einem eigenen ROS-Rechner testen.

Vom Projektordner mit collector/ und FMModell/ aus bei entpacktem Unterordner fm_auswahl:

    python3 fm_auswahl/tests/check.py
    bash fm_auswahl/start.sh --check --k 10

Bei getrennter Ablage aus dem entpackten Ordner fm_auswahl:

    export FM_REPO="/absoluter/Pfad/zum/Flowmatching_Implementation-main"
    python3 tests/check.py
    bash start.sh --check --k 10

Python für den Start wie in fm_paths.sh, Standard ~/fm_ws/venv/bin/python. Bei Bedarf FM_VENV_PY setzen. --check lädt Imports und Modell und prüft Teile der Schnittstelle ohne ROS-Knoten. Die 10 Tests brauchen NumPy, verwenden die vorhandene Methode step(), ein aufgezeichnetes Beispiel und simulierte ROS-Objekte sowie simulierte Netzausgabe. Sie prüfen keine Live-TF und kein PyTorch. Das Beispiel ist der Scan 380 aus der V4-Demo mit vorberechneten Kandidaten und virtuellem Ziel. Kein zweites Netz enthalten.

## Erster Test am stehenden Roboter

1. Fahrbefehle und Regler deaktiviert lassen. Den schrägen LiDAR vor Fahrversuchen korrigieren und die Erfassung der Kisten überprüfen. Eine fehlerhafte Montage ist nicht unbedingt in TF sichtbar.
2. Prüfen, ob der angezeigte Modellpfad zum aktuellen Modell passt. Falls erforderlich, --model /absoluter/Modellordner bei Prüfung und Start ergänzen. Das Verzeichnis muss model.py und die Gewichte enthalten.
3. Den bisherigen reinen FM-Visualisierungsprozess in Absprache mit dem Team beenden, um doppelte Inferenz zu vermeiden. Sensoren, Odometrie, TF und Zielauswahl weiterlaufen lassen. Falls der bestehende Prozess andere Aufgaben erfüllt, zuerst mit dem Team klären.
4. Im Projektordner mit Unterordner fm_auswahl ausführen:

       bash fm_auswahl/start.sh --k 10

   Bei separater Ablage aus fm_auswahl mit gesetztem FM_REPO entsprechend bash start.sh --k 10 ausführen.
5. Ziel über den vorhandenen Zielgeber aktiv halten. In RViz MarkerArray /fm_preview/paths hinzufügen, Fixed Frame base_link. Die Terminalausgabe funktioniert auch ohne RViz auf dem PC. Für RViz auf einem weiteren Rechner muss die ROS-Verbindung weiterhin funktionieren.
6. PREVIEW zeigt selected_id und counts. Blau ist die Auswahl, grün sind weitere Kandidaten, rot bedeutet Kollision mit Messpunkten, orange bedeutet unbekannter Bereich, Sprung oder Stopp. NO_SELECTION gibt keinen blauen Pfad aus. Ziel entfernen und das Verschwinden der Marker prüfen. Ctrl+C beendet die Vorschau. Anschließend kann das Team den ursprünglichen Prozess wieder wie gewohnt starten.

## Grenzen

Kein Fahrbefehl, keine Bremsfunktion, keine Fahrfreigabe. Kein MPC. Die Freiraumschätzung prüft einzelne Konturpunkte und LiDAR-Echos. Sie kann verdeckte oder vom Laser überstrahlte Objekte übersehen. Das Verfahren setzt einen horizontalen Scan und eine passende TF nach base_link voraus. Der Collector liefert einen passenden Odometriezeitpunkt und prüft das Ziel. Der Scan darf höchstens 0,5 s alt und maximal 0,05 s in der Zukunft sein. Prüfung vor der Auswahl und vor Veröffentlichung. Eine im TF-Baum erkannte deutliche Neigung oder fehlende TF blockiert die Vorschau. Kein Überschreiben des Zeitlimits und kein fester Laser-Offset.

Effektiver Radius vorläufig 0,472 m inklusive bisherigem Zuschlag. Einstellbar mit --radius und --margin. Kein Nachweis der realen Abmessungen. Die Auswahl verwendet nacheinander Eingangskontrolle, Abstand über ganze Segmente, Sichtprüfung und Bewertung. Gewichte 45 % Zielfortschritt, 30 % Abstand, 15 % Glattheit, 10 % Anfangsausrichtung. Ein Stoppkandidat innerhalb 0,15 m sperrt die gesamte Auswahl. XY-Pfade in Metern, Start im Ursprung, K Kandidaten je Scan. Keine Geschwindigkeits- oder Beschleunigungsprüfung. Änderungen am Modell oder an der Collector-Schnittstelle müssen am realen System geprüft werden.
