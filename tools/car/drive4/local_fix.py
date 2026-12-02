import math, sys, time
import numpy as np, cv2, yaml, rclpy, tf2_ros
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.time import Time

MAP_YAML = '/home/wheeltec/wheeltec_ros2/install/wheeltec_nav2/share/wheeltec_nav2/map/WHEELTEC.yaml'
meta = yaml.safe_load(open(MAP_YAML))
img = meta['image']
pgm = cv2.imread(img if img.startswith('/') else MAP_YAML.rsplit('/', 1)[0] + '/' + img, cv2.IMREAD_GRAYSCALE)
H, W = pgm.shape
res = float(meta['resolution']); ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
dist = cv2.distanceTransform((pgm >= 100).astype(np.uint8), cv2.DIST_L2, 5)

class G(Node):
    def __init__(self):
        super().__init__('local_fix')
        self.scan = None
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.tf = tf2_ros.Buffer()
        self.tl = tf2_ros.TransformListener(self.tf, self)
    def cb(self, m):
        self.scan = m

def pose_of(tf):
    t = tf.transform.translation; q = tf.transform.rotation
    return t.x, t.y, 2 * math.atan2(q.z, q.w)

def main():
    dry = 'dry' in sys.argv
    rclpy.init(); g = G()
    last = 0.0
    dxy = np.arange(-0.30, 0.301, 0.03)
    dyaws = np.arange(-0.20, 0.201, 0.02)
    DX, DY = np.meshgrid(dxy, dxy)
    while rclpy.ok():
        rclpy.spin_once(g, timeout_sec=0.2)
        if g.scan is None: continue
        now = time.time()
        if now - last < 1.5: continue
        msg = g.scan; last = now
        n = len(msg.ranges); idx = np.arange(0, n, 2)
        r = np.asarray(msg.ranges, dtype=np.float32)[idx]
        a = msg.angle_min + idx * msg.angle_increment
        ok = np.isfinite(r) & (r > 0.15) & (r < 8.0)
        r, a = r[ok], a[ok]
        if len(r) < 40: continue
        pts = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
        try:
            tl = g.tf.lookup_transform('base_footprint', msg.header.frame_id, Time())
            dx = tl.transform.translation.x; dy = tl.transform.translation.y
            ly = 2 * math.atan2(tl.transform.rotation.z, tl.transform.rotation.w)
            c, s = math.cos(ly), math.sin(ly)
            pts = pts @ np.array([[c, s], [-s, c]]) + np.array([dx, dy])
            pm = g.tf.lookup_transform('map', 'base_footprint', Time())
            x0, y0, yaw0 = pose_of(pm)
        except Exception as e:
            print('tf fail', e); continue

        def score(x, y, yaw):
            c, s = math.cos(yaw), math.sin(yaw)
            rot = pts @ np.array([[c, s], [-s, c]])
            xw = x + rot[:, 0]; yw = y + rot[:, 1]
            cc = ((xw - ox) / res).astype(np.int32); rr = (H - 1 - (yw - oy) / res).astype(np.int32)
            inb = (cc >= 0) & (cc < W) & (rr >= 0) & (rr < H)
            if inb.mean() < 0.85: return 99.0
            return float(dist[rr[inb], cc[inb]].mean() * res)

        s0 = score(x0, y0, yaw0)
        best = (s0, x0, y0, yaw0)
        for da in dyaws:
            ya = yaw0 + da
            c, s = math.cos(ya), math.sin(ya)
            rot = pts @ np.array([[c, s], [-s, c]])
            X = (x0 + rot[:, 0])[None, None, :] + DX[..., None]
            Y = (y0 + rot[:, 1])[None, None, :] + DY[..., None]
            cc = ((X - ox) / res).astype(np.int32); rr = (H - 1 - (Y - oy) / res).astype(np.int32)
            inb = (cc >= 0) & (cc < W) & (rr >= 0) & (rr < H)
            cc2 = np.clip(cc, 0, W - 1); rr2 = np.clip(rr, 0, H - 1)
            d = dist[rr2, cc2].astype(np.float32); d[~inb] = 99.0
            sc = d.mean(axis=2)
            valid = inb.mean(axis=2) >= 0.85
            sc[~valid] = 99.0
            k = np.unravel_index(int(np.argmin(sc)), sc.shape)
            if sc[k] < best[0]:
                best = (float(sc[k]), float(x0 + DX[k] + 0), float(y0 + DY[k] + 0), float(ya))
        # note: DX[k] already includes the translation offset
        bs, bx, by, byaw = best
        shift = math.hypot(bx - x0, by - y0)
        dyawv = abs(byaw - yaw0)
        need = bs < 0.06 and (s0 > 0.075 or shift > 0.08 or dyawv > 0.10)
        tag = 'PUB' if need else 'ok'
        print('prior (%.2f,%.2f,%.0f) %.3f | best (%.2f,%.2f,%.0f) %.3f shift=%.2f dyaw=%.0f %s' %
              (x0, y0, math.degrees(yaw0), s0, bx, by, math.degrees(byaw), bs, shift,
               math.degrees(dyawv), tag), flush=True)
        if need and not dry:
            p = PoseWithCovarianceStamped()
            p.header.frame_id = 'map'
            p.header.stamp = g.get_clock().now().to_msg()
            p.pose.pose.position.x = bx; p.pose.pose.position.y = by
            p.pose.pose.orientation.z = math.sin(byaw / 2); p.pose.pose.orientation.w = math.cos(byaw / 2)
            p.pose.covariance[0] = 0.02; p.pose.covariance[7] = 0.02; p.pose.covariance[35] = 0.01
            for _ in range(3):
                p.header.stamp = g.get_clock().now().to_msg()
                g.pub.publish(p)
            print('  -> published re-anchor', flush=True)

if __name__ == '__main__':
    main()
