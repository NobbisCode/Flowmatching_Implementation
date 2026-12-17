"""Direkte Auswahl im FM-Prozess. Ausschließlich Diagnose und RViz."""
import argparse
from collections import Counter
import inspect
import json
import math
import os
from pathlib import Path
import sys
import time
import numpy as np
from pruefung import Config, scan_cloud, select

ROOT = Path(os.environ.get('FM_REPO',Path(__file__).resolve().parents[1])).resolve()
if not (ROOT/'collector/fm_pfade_node.py').is_file():
    raise SystemExit('FM_REPO muss auf den Projektordner mit collector/ zeigen.')
sys.path.insert(0, str(ROOT / 'collector'))
import rclpy
from rclpy.time import Time
from tf2_ros import TransformException
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from fm_collect import VEHICLE_FRAME, DEFAULT_MODEL, GOAL_TIMEOUT
from fm_netz_test import load_model_module
from fm_pfade_node import PfadeNode

TOPIC = '/fm_preview/paths'

def laser_pose(buffer, scan):
    frame = scan.header.frame_id
    if not frame:
        raise ValueError('EMPTY_SCAN_FRAME')
    if frame == VEHICLE_FRAME:
        return (0., 0., 0.)
    tf = buffer.lookup_transform(VEHICLE_FRAME, frame, Time.from_msg(scan.header.stamp)).transform
    q = tf.rotation
    if not np.isfinite([q.x,q.y,q.z,q.w]).all() or abs(q.x)+abs(q.y) > .01 or abs(math.hypot(q.w,q.z)-1)>.001:
        raise ValueError('NON_PLANAR_OR_INVALID_TF')
    return tf.translation.x, tf.translation.y, 2*math.atan2(q.z,q.w)

def evaluate(scan, paths, goal, pose, cfg, k):
    batch = np.asarray(paths, dtype=float)
    if batch.ndim != 3 or batch.shape[0] != k or batch.shape[1] < 1 or batch.shape[2] != 2:
        raise ValueError('EXPECTED_K_N_XY')
    if not np.isfinite(batch).all():
        raise ValueError('INVALID_XY')
    cloud, view = scan_cloud(scan.ranges, scan.angle_min, scan.angle_increment,
                             scan.range_min, scan.range_max, pose)
    return select(batch, goal, cloud, cfg, view)

def markers(rows, best, goal, stamp):
    clear = Marker()
    clear.action = Marker.DELETEALL
    result = MarkerArray(markers=[clear])
    def add(idx, kind, ns):
        m = Marker()
        m.header.frame_id, m.header.stamp = VEHICLE_FRAME, stamp
        m.ns, m.id, m.type, m.action = ns, idx, kind, Marker.ADD
        m.pose.orientation.w = 1.
        m.lifetime = Duration(nanosec=500000000)
        m.color.a = 1.
        result.markers.append(m)
        return m
    for i, row in enumerate(rows):
        if 'path' not in row:
            continue
        p = row['path']
        single = len(p) == 1
        m = add(i, Marker.SPHERE if single else Marker.LINE_STRIP, 'auswahl')
        rgb = {'OK':(.1,.8,.25),'COLLISION':(.95,.12,.1)}.get(row['status'],(1.,.6,.05))
        m.color.r,m.color.g,m.color.b = (.05,.4,1.) if i == best else rgb
        if single:
            m.scale.x = m.scale.y = m.scale.z = .08
        else:
            m.scale.x = .045 if i == best else .014
            m.points = [Point(x=float(x),y=float(y),z=.09 if i==best else .05) for x,y in p]
    g = add(0, Marker.CYLINDER, 'ziel')
    g.pose.position.x, g.pose.position.y = map(float,goal)
    g.scale.x = g.scale.y = .16
    g.scale.z = .03
    g.color.r,g.color.g,g.color.b = .1,.75,.9
    return result

class Auswahl(PfadeNode):
    # The inherited step() calls publish immediately after ziehen().
    # The original collector owns /scan, /odom, goal heartbeat and TF.
    def report(self, state, **values):
        self.get_logger().info(json.dumps(dict(state=state, **values),allow_nan=False),
                               throttle_duration_sec=1.)
    def clear_preview(self, state):
        clear = Marker()
        clear.action = Marker.DELETEALL
        self.pub.publish(MarkerArray(markers=[clear]))
        self.report(state)
    def check_time(self):
        stamp = self.scan.header.stamp
        ts = stamp.sec + 1e-9*stamp.nanosec
        age = self.now()-ts
        if ts <= 0 or not -.05 <= age <= .5:
            raise ValueError(f'CLOCK_OR_STALE age_s={age:.3f}')
        if self.goal_msg is None or self.goal_recv is None or time.monotonic()-self.goal_recv > GOAL_TIMEOUT:
            raise ValueError('GOAL_EXPIRED')
        return age
    def publish(self, wege, goal):
        try:
            self.check_time()
            start = time.perf_counter()
            pose = laser_pose(self.tf_buffer, self.scan)
            best, rows = evaluate(self.scan, wege, goal, pose, self.policy, self.k)
            ms = (time.perf_counter()-start)*1000
            arr = markers(rows, best, goal, self.scan.header.stamp)
            age = self.check_time()
        except TransformException:
            self.clear_preview('WAIT_TF '+self.scan.header.frame_id)
            return
        except (ValueError,TypeError) as exc:
            self.clear_preview(str(exc))
            return
        self.pub.publish(arr)
        self.report('PREVIEW' if best is not None else 'NO_SELECTION',
                    selected_id=best, counts=Counter(r['status'] for r in rows),
                    age_s=round(age,3),check_ms=round(ms,2),radius_m=self.policy.limit)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model',default=DEFAULT_MODEL)
    parser.add_argument('--k',type=int,default=10)
    parser.add_argument('--seed',type=int,default=0)
    parser.add_argument('--radius',type=float,default=.472)
    parser.add_argument('--margin',type=float,default=0.)
    parser.add_argument('--check',action='store_true')
    a = parser.parse_args()
    if a.k < 1:
        parser.error('K muss positiv sein')
    cfg = Config(a.radius,a.margin)
    # Reject an incompatible checkout before creating a ROS node.
    src = inspect.getsource(PfadeNode)
    for token in ('self.publish(wege, goal)', '"/fm_paths"', 'self.mod.ziehen('):
        if token not in src:
            raise SystemExit('Abweichender PfadeNode, Schnittstelle prüfen: '+token)
    inspect.signature(PfadeNode).bind(None,None,None,a.model,a.k,None,a.seed)
    mod = load_model_module(a.model)
    model, model_cfg = mod.load_model(a.model)
    print(f'Modell: {a.model} | K={a.k} | r={cfg.limit:.3f} m',flush=True)
    if a.check:
        print('CHECK OK: Imports, Modell und Schnittstelle. Kein ROS-Start.')
        return
    rclpy.init(args=['--ros-args','-r','__node:=fm_auswahl','-r','/fm_paths:='+TOPIC])
    node = Auswahl(mod,model,model_cfg,a.model,a.k,None,a.seed)
    try:
        if node.pub.topic_name != TOPIC:
            raise RuntimeError('Preview remapping failed')
        node.policy = cfg
        print('RViz MarkerArray '+TOPIC+' | nur Vorschau',flush=True)
        last = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            if node.scan_new:
                last = time.monotonic()
                node.step()
            elif time.monotonic()-last > .5:
                node.clear_preview('NO_SCAN')
                last = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
