#!/usr/bin/env python3
"""Testet, ob Collector-Pakete ins Flow-Matching-Netz passen und wie schnell K Wege gezogen werden.

Nimmt laufend Pakete wie collector/fm_collect.py (aus /scan und /odom), gibt jedes ans Netz, zieht K Wege und misst
die Zeiten. Speichert nichts. Nach --n Paketen (oder Ctrl+C) folgt eine Auswertung.

    source /opt/ros/lyrical/setup.bash
    ~/fm_ws/venv/bin/python collector/fm_netz_test.py --k 10 --n 50                 # Ziel von /fm_goal
    ~/fm_ws/venv/bin/python collector/fm_netz_test.py --goal 2.0 0.0 --k 10 --n 50  # festes Ziel

Das Netz kommt aus --model (Standard: FMModell/dummy_untrained, untrainiert, Wege sind Unsinn). Der Ordner braucht
eine model.py mit load_model(ordner) und ziehen(model, cfg, lidar, cond, k, seed) -> [k, 20, 2].
"""

import argparse
import importlib.util
import os
import time

import numpy as np
import rclpy
import torch

from fm_collect import REPO, Collector


def load_model_module(model_dir):
    spec = importlib.util.spec_from_file_location("fm_model", os.path.join(model_dir, "model.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _stats(name, values_s):
    a = np.asarray(values_s) * 1000
    return (f"  {name:<26} Ø {a.mean():6.1f} ms   median {np.median(a):6.1f} ms   "
            f"min {a.min():6.1f} ms   max {a.max():6.1f} ms")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--goal", type=float, nargs=2, default=None, metavar=("X", "Y"),
                   help="festes Ziel in m im Fahrzeugframe (x vorne, y links). Ohne: Ziel von /fm_goal")
    p.add_argument("--model", default=os.path.join(REPO, "FMModell", "dummy_untrained"), help="Modellordner")
    p.add_argument("--k", type=int, default=10, help="Wege pro Paket")
    p.add_argument("--n", type=int, default=50, help="so viele Pakete auswerten")
    p.add_argument("--threads", type=int, default=0, help="Torch-Threads (0 = Standard)")
    args = p.parse_args()

    if args.threads:
        torch.set_num_threads(args.threads)
    mod = load_model_module(args.model)
    model, cfg = mod.load_model(args.model)
    n_par = sum(p.numel() for p in model.parameters())
    print(f"Modell: {args.model} ({n_par:_} Parameter), K = {args.k}, ".replace("_", ".")
          + f"{cfg['ode_steps']} Euler-Schritte, Torch-Threads {torch.get_num_threads()}")

    # Aufwärmen: der erste Aufruf ist in PyTorch langsamer
    t = time.perf_counter()
    mod.ziehen(model, cfg, np.zeros(2 * cfg["lidar_bins"], np.float32), np.zeros(4, np.float32), k=args.k)
    print(f"Erster Aufruf (Aufwärmen): {(time.perf_counter() - t) * 1000:.0f} ms\n")

    rclpy.init()
    node = Collector(fixed_goal=args.goal)
    t_pack, t_net, t_total, ages = [], [], [], []
    shapes_ok, n_skipped, n = True, 0, 0
    t0 = time.time()
    try:
        while n < args.n:
            rclpy.spin_once(node, timeout_sec=0.02)
            if not node.scan_new:
                continue
            ta = time.perf_counter()
            pkg, reason = node.package_for_scan(cfg, args.model)
            if pkg is None:
                node.get_logger().info(f"Kein Paket: {reason}", throttle_duration_sec=5.0)
                continue
            st = pkg["scan_stamp"]
            tb = time.perf_counter()
            wege = mod.ziehen(model, cfg, pkg["lidar"], pkg["cond"], k=args.k, seed=n)
            tc = time.perf_counter()
            ages.append(node.now() - st)
            ok = wege.shape == (args.k, 20, 2) and np.isfinite(wege).all()
            shapes_ok &= ok
            n += 1
            t_pack.append(tb - ta)
            t_net.append(tc - tb)
            t_total.append(tc - ta)
            if node.scan_new:          # während des Rechnens kam schon der nächste Scan
                n_skipped += 1
            print(f"Paket {n:3d}: Netz {(tc - tb) * 1000:6.1f} ms | Wege {wege.shape} "
                  f"{'ok' if ok else 'FEHLER'} | Scan-Alter bei fertigen Wegen {ages[-1] * 1000:5.0f} ms", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        n_scans = node.n_scan
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if not t_net:
        raise SystemExit("Keine Pakete bekommen. Läuft scoutlaunch?")
    span = time.time() - t0
    print(f"\nAuswertung über {n} Pakete ({span:.0f} s), K = {args.k}:")
    print(f"  Ausgabe [K, 20, 2], endlich: {'ja, bei allen Paketen' if shapes_ok else 'NEIN'}")
    print(_stats("Paket bauen", t_pack))
    print(_stats(f"Netz: {args.k} Wege ziehen", t_net))
    print(_stats(f"  davon pro Weg", np.asarray(t_net) / args.k))
    print(_stats("Paket + Netz", t_total))
    print(_stats("Scan-Alter bei fertigen Wegen", ages))
    print(f"  Wege-Pakete pro Sekunde: {n / span:.1f} (Lidar liefert {n_scans / span:.1f} Scans/s, "
          f"{n_skipped} Mal kam der nächste Scan schon während des Rechnens)")


if __name__ == "__main__":
    main()
