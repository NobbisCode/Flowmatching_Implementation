"""Auswahl „kollisionsfrei“: nimmt den Pfad, der laut Lidar auf den ersten Metern frei ist und dem Ziel am nächsten kommt.

Kollisionsprüfung mit dem Rechteck des Roboters statt mit einem Kreis:
  - Umriss 548 x 480 mm (Datenblatt, mit Rädern), rundum RAND = 5 cm dazu
  - Das Rechteck fährt den Pfad ab (0, 0) ab und zeigt dabei in Fahrtrichtung (Tangente des Pfads). Rückwärts zählt
    wie vorwärts, das Rechteck ist symmetrisch. Je gerades Stück ist die überstrichene Fläche ein verlängertes Rechteck.
  - Pfadpunkte, die weniger als MIN_STUECK = 2 cm vom vorigen entfernt sind, werden übersprungen. Am Pfadende zittert
    das Netz im Millimeterbereich; das wären sonst Drehungen auf der Stelle, die es nicht gibt (Fehler < 2 cm < RAND)
  - Ändert sich die Richtung (am Start gegenüber der jetzigen Ausrichtung oder an einem Knick), wird das Drehen auf der
    Stelle in Schritten von höchstens DREH_SCHRITT = 15° mitgeprüft (Fehler an den Ecken < 4 mm)
  - Kollision: ein Lidar-Punkt liegt in einem der Rechtecke
Geprüft wird nur der Anfang des Pfads: die Prüfstrecke = max(0,5 m, v * 0,3 s + v² / (2 * 3,4 m/s²)), also das Stück
bis zur nächsten Planung plus Bremsweg (bei 1,42 m/s 0,73 m). Beim Fahren plant der Node etwa alle 130 ms neu.
Unter den Pfaden, die auf der Prüfstrecke frei sind, gewinnt der, dessen Endpunkt dem Ziel am nächsten liegt.
Wo der gewählte Pfad später kollidieren würde, steht danach in waehle.frei_bis (Pfadlänge) und waehle.kollision_xy
(Punkt im Fahrzeugframe). Daraus waehle.v_grenze: das höchste Tempo, bei dem der Roboter noch RESERVE = 10 cm vor dieser
Stelle anhalten kann (0,3 s Reaktion, 3,4 m/s² Bremsen). Vorerst nur Anzeige (Log, RViz), wirkt nicht aufs Fahren.

Keine Sichtprüfung, kein Stopp-Veto, keine Gewichte (anders als V5).
Lidar-Punkte im Roboterumriss (548 x 480 mm, ohne Rand) werden vorher entfernt: das sind Treffer am eigenen Aufbau.
Schnittstelle: README.md in diesem Ordner.
"""

import numpy as np

HALB_LAENGE, HALB_BREITE = 0.548 / 2, 0.480 / 2     # m, Scout Mini mit Rädern (Datenblatt)
RAND = 0.05                 # m, Sicherheitsabstand rundum
DREH_SCHRITT = np.radians(15.0)    # Lücke zwischen zwei Drehschritten an den Ecken < 4 mm, weit unter RAND
PRUEF_MIN = 0.5             # m, kürzeste Prüfstrecke
REAKTION = 0.3              # s bis zur nächsten Planung: Scan beim Packen ~130 ms alt, Netz, ein Scan-Takt ~130 ms
BREMSEN = 3.4               # m/s², gemessen im Fahrtest 17.12.2026 (langsame Stufe, Loslassen)
RESERVE = 0.10              # m, so weit vor der Kollisionsstelle soll der Roboter stehen (v_grenze)
MIN_STUECK = 0.02           # m, Pfadpunkte näher am vorigen werden übersprungen (Zittern am Pfadende, < RAND)
LASER = (0.074, 0.0)        # m: Lidar im Fahrzeugframe (wie in v5.py)
MAX_RANGE = 12.0            # m


def lidar_punkte(ranges_grid):
    """Scan auf dem Trainingsraster -> Punkte [N, 2] in m im Fahrzeugframe, ohne Punkte im Roboter."""
    r = np.asarray(ranges_grid, dtype=float)
    a = np.arange(len(r)) * (2 * np.pi / len(r))
    treffer = np.isfinite(r) & (r > 0) & (r <= MAX_RANGE)
    xy = np.column_stack([LASER[0] + r[treffer] * np.cos(a[treffer]), LASER[1] + r[treffer] * np.sin(a[treffer])])
    im_roboter = (np.abs(xy[:, 0]) < HALB_LAENGE) & (np.abs(xy[:, 1]) < HALB_BREITE)
    return xy[~im_roboter]


def pruefstrecke(v):
    """Wie weit ein Pfad frei sein muss, in m Pfadlänge: was der Roboter bis zur nächsten Planung fährt plus Bremsweg,
    mindestens PRUEF_MIN."""
    v = abs(float(v))
    return max(PRUEF_MIN, v * REAKTION + v * v / (2 * BREMSEN))


def v_grenze(frei_bis):
    """Höchstes Tempo in m/s, bei dem der Roboter noch RESERVE vor der Kollisionsstelle anhalten kann:
    v * REAKTION + v² / (2 * BREMSEN) = frei_bis - RESERVE, nach v aufgelöst. frei_bis = inf: keine Grenze (inf)."""
    if frei_bis is None or not np.isfinite(frei_bis):
        return np.inf
    d = max(0.0, float(frei_bis) - RESERVE)
    return BREMSEN * (np.sqrt(REAKTION ** 2 + 2 * d / BREMSEN) - REAKTION)


def punkt_bei(weg, s):
    """Punkt [2] auf dem Pfad (ab (0, 0)) nach s m Pfadlänge; hinter dem Ende der Endpunkt."""
    p = np.vstack(([0.0, 0.0], np.asarray(weg, float)))
    sl = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    return np.array([np.interp(s, sl, p[:, 0]), np.interp(s, sl, p[:, 1])])


def rechtecke(weg):
    """Pfad [20, 2] -> Rechtecke [R, 6] (Mitte x, Mitte y, Richtung, halbe Länge, halbe Breite, Pfadlänge s bis dahin),
    zusammen genau die Fläche, die der Roboter (mit RAND) überstreicht, ab (0, 0) mit Richtung 0.
    Gerades Stück: der Roboter zeigt in Fahrtrichtung, die überstrichene Fläche ist also ein um die Stücklänge
    verlängertes Rechteck; s ist der Anfang des Stücks. Richtungswechsel: Drehen auf der Stelle, Zwischenlagen in
    Schritten von DREH_SCHRITT."""
    hl, hb = HALB_LAENGE + RAND, HALB_BREITE + RAND
    p = [np.zeros(2)]
    for q in np.asarray(weg, float):
        if np.hypot(*(q - p[-1])) >= MIN_STUECK:
            p.append(q)
    p = np.array(p)
    if len(p) < 2:
        return np.array([[0.0, 0.0, 0.0, hl, hb, 0.0]])
    d = np.diff(p, axis=0)
    laenge = np.hypot(d[:, 0], d[:, 1])
    a = p[:-1]
    s0 = np.r_[0.0, np.cumsum(laenge)[:-1]]        # Pfadlänge am Anfang jedes Stücks
    # Richtung je Stück; vorwärts und rückwärts gleich (Periode pi), jeweils die nächste zur vorigen Richtung
    yaw = np.unwrap(np.r_[0.0, np.arctan2(d[:, 1], d[:, 0])], period=np.pi)
    m = a + d / 2
    out = [np.array([[0.0, 0.0, 0.0, hl, hb, 0.0]]),
           np.column_stack([m, yaw[1:], hl + laenge / 2, np.full(len(m), hb), s0])]
    # Zwischenlagen nur bei Drehungen über DREH_SCHRITT (Anfangs- und Endlage sind schon Rechtecke)
    dreh = np.diff(yaw)
    for k in np.flatnonzero(np.abs(dreh) > DREH_SCHRITT):
        n = int(np.ceil(abs(dreh[k]) / DREH_SCHRITT))
        w = yaw[k] + dreh[k] * np.arange(1, n) / n
        out.append(np.column_stack([np.full((n - 1, 2), a[k]), w, np.full(n - 1, hl), np.full(n - 1, hb),
                                    np.full(n - 1, s0[k])]))
    return np.concatenate(out)


def frei_bis(wege, punkte):
    """[K] in m: Pfadlänge, ab der der Roboter (mit RAND) einen Lidar-Punkt berühren würde; inf = ganzer Pfad frei.
    Gezählt wird ab dem Anfang des Stücks, in dem es passiert (also eher zu früh). Alle Pfade in einer Rechnung."""
    if not len(punkte):
        return np.full(len(wege), np.inf)
    r = [rechtecke(w) for w in wege]
    anfang = np.cumsum([0] + [len(x) for x in r[:-1]])
    r = np.concatenate(r).astype(np.float32)
    # nur Punkte, die überhaupt erreichbar sind
    reichweite = np.hypot(HALB_LAENGE + RAND, HALB_BREITE + RAND)
    lo, hi = r[:, :2].min(0) - reichweite, r[:, :2].max(0) + reichweite
    q = punkte[np.all((punkte >= lo) & (punkte <= hi), axis=1)].astype(np.float32)
    if not len(q):
        return np.full(len(wege), np.inf)
    dx = q[None, :, 0] - r[:, None, 0]
    dy = q[None, :, 1] - r[:, None, 1]
    c, s = np.cos(r[:, 2])[:, None], np.sin(r[:, 2])[:, None]
    innen = (np.abs(dx * c + dy * s) < r[:, 3:4]) & (np.abs(dy * c - dx * s) < r[:, 4:5])
    s_treffer = np.where(innen.any(axis=1), r[:, 5].astype(float), np.inf)
    return np.minimum.reduceat(s_treffer, anfang)


def ist_frei(weg, punkte):
    """Ein Pfad: True, wenn der ganze Pfad frei ist (siehe frei_bis)."""
    return bool(np.isinf(frei_bis([weg], punkte)[0]))


def waehle(wege, paket):
    """Nummer des Pfads, der auf der Prüfstrecke frei ist und dessen Endpunkt dem Ziel am nächsten liegt, oder None.
    Danach: waehle.frei_bis = Pfadlänge in m bis zur ersten Kollision auf dem gewählten Pfad (inf = ganz frei), zum
    Abbremsen; waehle.pruefstrecke = geprüfte Länge in m."""
    punkte = lidar_punkte(paket["ranges_grid"])
    fb = frei_bis(wege, punkte)
    waehle.pruefstrecke = pruefstrecke(paket.get("v", 0.0))
    ok = np.flatnonzero(fb >= waehle.pruefstrecke)
    ganz = int(np.isinf(fb).sum())
    if not len(ok):
        waehle.frei_bis, waehle.v_grenze, waehle.kollision_xy = None, None, None
        waehle.info = f"frei 0/{len(wege)} auf {waehle.pruefstrecke:.2f} m"
        return None
    rest = np.linalg.norm(np.asarray(wege)[ok, -1] - np.asarray(paket["goal"], float), axis=1)
    i = int(ok[np.argmin(rest)])
    waehle.frei_bis = float(fb[i])
    waehle.v_grenze = float(v_grenze(fb[i]))
    waehle.kollision_xy = None if np.isinf(fb[i]) else punkt_bei(wege[i], fb[i])
    kollision = ("bis Ende frei" if np.isinf(fb[i])
                 else f"Kollision nach {fb[i]:.2f} m, v_grenze {waehle.v_grenze:.2f} m/s")
    waehle.info = (f"frei {len(ok)}/{len(wege)} auf {waehle.pruefstrecke:.2f} m ({ganz} ganz), "
                   f"Rest zum Ziel {rest.min():.2f} m, {kollision}")
    return i


waehle.info = ""
waehle.frei_bis = None
waehle.v_grenze = None
waehle.kollision_xy = None
waehle.pruefstrecke = PRUEF_MIN
