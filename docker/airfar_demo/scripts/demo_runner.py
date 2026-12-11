#!/usr/bin/env python3
"""Headless mission runner for the Air-FAR demo.

Sends a sequence of 3D goals to /goal (what the RViz 'Goalpoint3D' tool does), waits until the
drone reaches each one (or times out) and collects Air-FAR's own timing topics:
  /far_planning_time  - V-graph path search time per planning cycle [ms]
  /far_mapping_time   - 3D V-graph update time per cycle [ms]
  /viz_path_topic     - planned global path (Marker) -> planned path length
plus the flown distance (integrated /state_estimation) and the minimum clearance to the map
(/sim_clearance from map_lidar_sim.py). Prints per-goal lines and a final [demo] RESULT line.
"""
import math
import sys
import time
import numpy as np
import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Bool, Empty
from visualization_msgs.msg import Marker
from sensor_msgs.msg import Joy, PointCloud2
from nav_msgs.msg import Path


class Runner:
    def __init__(self):
        g = rospy.get_param('~goals')  # "x,y,z;x,y,z;..."
        self.goals = [tuple(float(v) for v in s.split(',')) for s in g.split(';') if s.strip()]
        self.tol = rospy.get_param('~goal_tol', 2.5)
        self.timeout = rospy.get_param('~goal_timeout', 600.0)
        self.warmup = rospy.get_param('~warmup', 15.0)
        self.pos = None
        self.dist = 0.0
        self.plan_t, self.map_t, self.path_len = [], [], []
        self.last_path_len = None
        self.clear = []
        self.reached_flag = False
        self.pub = rospy.Publisher('/goal', PointStamped, queue_size=1, latch=True)
        self.pub_joy = rospy.Publisher('/joy', Joy, queue_size=5)
        self.pub_clear = rospy.Publisher('/clear_surr_cloud', Empty, queue_size=1)
        self.stall_time = rospy.get_param('~stall_time', 20.0)
        # stall recovery: 'resend' (clear local cloud + re-send goal) or 'nudge' (additionally a short
        # manual teleop back-off, as with the dev environment's virtual joystick, then autonomy again)
        self.recovery = rospy.get_param('~stall_recovery', 'resend')
        rospy.Subscriber('/state_estimation', Odometry, self.odom_cb, queue_size=50)
        rospy.Subscriber('/far_planning_time', Float32, lambda m: self.plan_t.append(m.data))
        rospy.Subscriber('/far_mapping_time', Float32, lambda m: self.map_t.append(m.data))
        rospy.Subscriber('/far_reach_goal_status', Bool, self.reach_cb)
        rospy.Subscriber('/viz_path_topic', Marker, self.path_cb)
        rospy.Subscriber('/sim_clearance', Float32, lambda m: self.clear.append(m.data))
        # stall diagnostics: Air-FAR waypoint, local planner path, latest registered scan, vehicle yaw
        self.wp, self.lp_n, self.yaw = None, None, 0.0
        rospy.Subscriber('/way_point', PointStamped, lambda m: setattr(self, 'wp', np.array([m.point.x, m.point.y, m.point.z])))
        rospy.Subscriber('/path', Path, lambda m: setattr(self, 'lp_n', len(m.poses)))

    def scan_xyz(self):
        try:
            m = rospy.wait_for_message('/registered_scan', PointCloud2, timeout=3.0)
        except rospy.ROSException:
            return None
        if m is None or m.width * m.height == 0:
            return None
        off = {f.name: f.offset for f in m.fields}
        a = np.frombuffer(m.data, dtype=np.uint8).reshape(-1, m.point_step)
        xyz = np.stack([a[:, off[k]:off[k] + 4].copy().view('<f4')[:, 0] for k in 'xyz'], 1)
        return xyz[np.isfinite(xyz).all(1)]

    def stall_diag(self):
        # why is the drone idle? waypoint geometry vs. the current scan (line of sight to the waypoint)
        if self.wp is None:
            return 'no /way_point yet'
        d = self.wp - self.pos
        L = float(np.linalg.norm(d))
        bearing = math.degrees(math.atan2(d[1], d[0]) - self.yaw)
        bearing = (bearing + 180) % 360 - 180
        txt = 'waypoint (%.1f, %.1f, %.1f) %.1f m away, %+.0f deg off heading, dz %+.1f m, local path poses %s' % (
            self.wp[0], self.wp[1], self.wp[2], L, bearing, d[2], self.lp_n)
        P = self.scan_xyz()
        if P is not None and L > 1e-3:
            u = d / L
            t = np.clip((P - self.pos) @ u, 0, L)
            seg = np.linalg.norm(P - (self.pos + t[:, None] * u), axis=1)
            txt += ', scan pts within 0.5/1.0 m of the line to it: %d/%d, nearest obstacle to vehicle %.2f m, to waypoint %.2f m' % (
                (seg < 0.5).sum(), (seg < 1.0).sum(), np.linalg.norm(P - self.pos, axis=1).min(),
                np.linalg.norm(P - self.wp, axis=1).min())
        return txt

    def odom_cb(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = np.array([p.x, p.y, p.z])
        if self.pos is not None:
            self.dist += float(np.linalg.norm(p - self.pos))
        self.pos = p

    def reach_cb(self, m):
        if m.data:
            self.reached_flag = True

    def path_cb(self, m):
        if len(m.points) < 2:
            return
        P = np.array([[q.x, q.y, q.z] for q in m.points])
        if m.type == Marker.LINE_LIST:
            L = np.linalg.norm(P[1::2] - P[0::2], axis=1).sum()
        else:
            L = np.linalg.norm(np.diff(P, axis=0), axis=1).sum()
        self.last_path_len = float(L)
        self.path_len.append((float(L), P[-1]))

    def nudge(self, secs=1.5, fwd=-0.5):
        # manual mode (axes[5] < -0.1): fly backwards at fwd * manualSpeedXY for `secs`, then stop
        joy = Joy()
        joy.header.frame_id = 'stall_recovery'
        joy.buttons = [0] * 11
        for k in range(int(secs * 10) + 10):
            joy.header.stamp = rospy.Time.now()
            joy.axes = [0, 0, 1.0, 0, fwd if k < secs * 10 else 0.0, -1.0, 0, 0]
            self.pub_joy.publish(joy)
            rospy.sleep(0.1)

    def send_goal(self, g):
        msg = PointStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rospy.Time.now()
        msg.point.x, msg.point.y, msg.point.z = g
        # same /joy message the RViz 'Goalpoint3D' tool sends: switch local planner to autonomy mode
        joy = Joy()
        joy.header.stamp = msg.header.stamp
        joy.header.frame_id = 'waypoint_tool'
        joy.axes = [0, 0, -1.0, 0, 1.0, 1.0, 0, 0]
        joy.buttons = [0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0]
        self.pub_joy.publish(joy)
        self.pub.publish(msg)

    def run(self):
        t0 = time.time()
        while not rospy.is_shutdown() and (self.pos is None or not self.map_t) and time.time() - t0 < 120:
            rospy.sleep(0.5)
        if self.pos is None or not self.map_t:
            print('[demo] ERROR: no odometry / no Air-FAR graph updates after 120 s', flush=True)
            return False
        rospy.sleep(self.warmup)
        results = []
        for i, g in enumerate(self.goals):
            start = self.pos.copy()
            straight = float(np.linalg.norm(np.array(g) - start))
            d0, n_plan0, n_map0, n_path0, n_clear0 = self.dist, len(self.plan_t), len(self.map_t), len(self.path_len), len(self.clear)
            self.reached_flag = False
            self.send_goal(g)
            print('[demo] goal %d/%d -> (%.1f, %.1f, %.1f) from (%.1f, %.1f, %.1f), straight-line %.1f m'
                  % (i + 1, len(self.goals), g[0], g[1], g[2], start[0], start[1], start[2], straight), flush=True)
            ts = time.time()
            ok = False
            last_print = ts
            stall_ref, stall_t, n_stall = self.pos.copy(), ts, 0
            while not rospy.is_shutdown() and time.time() - ts < self.timeout:
                err = np.linalg.norm(self.pos - np.array(g))
                if err < self.tol:
                    ok = True
                    break
                if np.linalg.norm(self.pos - stall_ref) > 1.0:
                    stall_ref, stall_t = self.pos.copy(), time.time()
                elif time.time() - stall_t > self.stall_time:
                    # vehicle idle (local planner found no free path and Air-FAR only replans on motion):
                    # do what an operator would do - clear the local planner's kept cloud and re-click the goal
                    n_stall += 1
                    print('[demo]   stall #%d: %sclearing local cloud and re-sending goal at (%.1f, %.1f, %.1f)'
                          % (n_stall, 'teleop back-off, ' if self.recovery == 'nudge' else '', self.pos[0], self.pos[1], self.pos[2]), flush=True)
                    if n_stall <= 2:
                        print('[demo]     stall diag: ' + self.stall_diag(), flush=True)
                    if self.recovery == 'nudge':
                        self.nudge()
                    self.pub_clear.publish(Empty())
                    self.send_goal(g)
                    stall_ref, stall_t = self.pos.copy(), time.time()
                if time.time() - last_print > 30:
                    last_print = time.time()
                    print('[demo]   t=%4.0fs pos=(%.1f, %.1f, %.1f) to-goal=%.1f m flown=%.1f m'
                          % (time.time() - ts, self.pos[0], self.pos[1], self.pos[2], err, self.dist - d0), flush=True)
                rospy.sleep(0.2)
            el = time.time() - ts
            pt = np.array(self.plan_t[n_plan0:]); mt = np.array(self.map_t[n_map0:])
            # first global path planned to *this* goal (its end within 6 m of the goal)
            pl = [L for L, end in self.path_len[n_path0:] if np.linalg.norm(end - np.array(g)) < 6.0]
            cl = self.clear[n_clear0:]
            r = dict(goal=i + 1, ok=ok, time=el, flown=self.dist - d0, straight=straight,
                     first_path=(pl[0] if pl else float('nan')),
                     plan_mean=(pt.mean() if pt.size else float('nan')),
                     plan_max=(pt.max() if pt.size else float('nan')),
                     plan_n=int(pt.size),
                     map_mean=(mt.mean() if mt.size else float('nan')),
                     min_clear=(min(cl) if cl else float('nan')))
            results.append(r)
            print('[demo] goal %d %s in %.1f s: flown %.1f m (straight %.1f m, first full planned path %.1f m), '
                  'path search mean %.2f ms / max %.2f ms over %d cycles, V-graph update mean %.1f ms, min clearance %.2f m, stall re-sends %d'
                  % (r['goal'], 'REACHED' if ok else 'NOT reached', el, r['flown'], straight, r['first_path'],
                     r['plan_mean'], r['plan_max'], r['plan_n'], r['map_mean'], r['min_clear'], n_stall), flush=True)
        allpt = np.array(self.plan_t); allmt = np.array(self.map_t)
        n_ok = sum(r['ok'] for r in results)
        print('[demo] SUMMARY: %d/%d goals reached; total flown %.1f m; path search mean %.2f ms (p95 %.2f, max %.2f, n=%d); '
              'V-graph update mean %.1f ms (p95 %.1f)'
              % (n_ok, len(results), sum(r['flown'] for r in results), allpt.mean(), np.percentile(allpt, 95), allpt.max(),
                 allpt.size, allmt.mean(), np.percentile(allmt, 95)), flush=True)
        return n_ok == len(results)


if __name__ == '__main__':
    rospy.init_node('airfar_demo_runner')
    ok = Runner().run()
    print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'), flush=True)
    rospy.signal_shutdown('done')
    sys.exit(0 if ok else 1)
