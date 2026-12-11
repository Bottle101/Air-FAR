#!/usr/bin/env python3
"""CPU stand-in for the Unity renderer of the Aerial Autonomy Development Environment.

The Unity binary renders a lidar scan around the drone and publishes it as /registered_scan
(map frame). Here the scan is simulated from the environment's prior point-cloud map (map.ply,
shipped in each Unity environment download): all map points within `range` of the vehicle are
binned on a spherical (azimuth x elevation) grid and only the nearest point per bin is kept
(z-buffer occlusion approximation). Also reports collisions (vehicle closer than
`collision_dist` to any map point), since the kinematic vehicle_simulator does not collide.
"""
import struct
import numpy as np
import rospy
from scipy.spatial import cKDTree
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32

PLY_TYPES = {'float': '<f4', 'float32': '<f4', 'double': '<f8', 'uchar': 'u1', 'uint8': 'u1',
             'char': 'i1', 'int': '<i4', 'uint': '<u4', 'short': '<i2', 'ushort': '<u2'}


def load_ply(path):
    with open(path, 'rb') as f:
        props, n = [], 0
        while True:
            line = f.readline().decode('ascii', 'ignore').strip()
            if line.startswith('element vertex'):
                n = int(line.split()[-1])
            elif line.startswith('property') and 'list' not in line:
                _, t, name = line.split()
                props.append((name, PLY_TYPES[t]))
            elif line == 'end_header':
                break
        data = np.frombuffer(f.read(np.dtype(props).itemsize * n), dtype=np.dtype(props), count=n)
    return np.stack([data['x'], data['y'], data['z']], 1).astype(np.float32)


def voxel_filter(p, leaf):
    k = np.floor(p / leaf).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    return p[idx]


class LidarSim:
    def __init__(self):
        self.range = rospy.get_param('~range', 30.0)
        self.hres = np.deg2rad(rospy.get_param('~h_res_deg', 0.5))
        self.vres = np.deg2rad(rospy.get_param('~v_res_deg', 1.0))
        self.vmin = np.deg2rad(rospy.get_param('~v_min_deg', -60.0))
        self.vmax = np.deg2rad(rospy.get_param('~v_max_deg', 60.0))
        self.coll = rospy.get_param('~collision_dist', 0.3)
        # publish_scan=false: clearance/collision monitor only (Unity renders /registered_scan)
        self.publish_scan = rospy.get_param('~publish_scan', True)
        pts = load_ply(rospy.get_param('~map_file'))
        pts = voxel_filter(pts, rospy.get_param('~map_voxel', 0.1))
        self.pts = pts
        self.tree = cKDTree(pts)
        rospy.loginfo('[lidar_sim] map %d points (voxelized), range %.1f m', len(pts), self.range)
        self.pos = None
        self.min_clear = 1e9
        self.n_coll = 0
        if self.publish_scan:
            self.pub = rospy.Publisher('/registered_scan', PointCloud2, queue_size=2)
        self.pub_clear = rospy.Publisher('/sim_clearance', Float32, queue_size=5)
        rospy.Subscriber('/state_estimation', Odometry, self.odom_cb, queue_size=5)
        rospy.Timer(rospy.Duration(1.0 / rospy.get_param('~rate', 5.0)), self.tick)

    def odom_cb(self, m):
        p = m.pose.pose.position
        self.pos = np.array([p.x, p.y, p.z], dtype=np.float32)

    def tick(self, _):
        if self.pos is None:
            return
        pos = self.pos.copy()
        d0, _ = self.tree.query(pos)
        self.pub_clear.publish(Float32(d0))
        if d0 < self.coll:
            self.n_coll += 1
        if not self.publish_scan:
            return
        idx = np.asarray(self.tree.query_ball_point(pos, self.range), dtype=np.int64)
        if idx.size == 0:
            return
        rel = self.pts[idx] - pos
        r = np.linalg.norm(rel, axis=1)
        az = np.arctan2(rel[:, 1], rel[:, 0])
        el = np.arcsin(np.clip(rel[:, 2] / np.maximum(r, 1e-6), -1, 1))
        ok = (el >= self.vmin) & (el <= self.vmax) & (r > 0.2)
        rel, r, az, el, idx = rel[ok], r[ok], az[ok], el[ok], idx[ok]
        ia = ((az + np.pi) / self.hres).astype(np.int64)
        ie = ((el - self.vmin) / self.vres).astype(np.int64)
        b = ie * (int(2 * np.pi / self.hres) + 2) + ia
        order = np.lexsort((r, b))
        _, first = np.unique(b[order], return_index=True)
        sel = self.pts[idx[order[first]]]
        self.publish(sel)

    def publish(self, pts):
        msg = PointCloud2()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'map'
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
                      PointField('z', 8, PointField.FLOAT32, 1), PointField('intensity', 12, PointField.FLOAT32, 1)]
        msg.is_bigendian, msg.point_step = False, 16
        msg.row_step = 16 * len(pts)
        buf = np.zeros((len(pts), 4), dtype=np.float32)
        buf[:, :3] = pts
        msg.data = buf.tobytes()
        msg.is_dense = True
        self.pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('map_lidar_sim')
    sim = LidarSim()
    rospy.on_shutdown(lambda: rospy.loginfo('[lidar_sim] collisions(ticks<%.2fm)=%d', sim.coll, sim.n_coll))
    rospy.spin()
