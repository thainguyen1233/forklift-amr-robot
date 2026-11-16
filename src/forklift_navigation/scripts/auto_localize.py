#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Tự đặt 2D Pose: so khớp LiDAR với /map rồi gửi /initialpose cho AMCL.

  ros2 run forklift_navigation auto_localize.py            # quanh pose AMCL hiện tại
  ros2 run forklift_navigation auto_localize.py --global   # khắp bản đồ (bê xe sang chỗ khác)

Chỉ đọc /map, /scan_raw (hoặc --scan) và TF; không ra lệnh bánh. Chạy trên laptop
(cùng máy Nav2), Pi cũng được nhưng chậm hơn và Pi đang bận LiDAR/ESP32/EKF.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
import tf2_ros
from scipy.ndimage import distance_transform_edt


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Matcher:
    """Điểm khớp = trung bình exp(-d²/2σ²) với d là khoảng cách điểm LiDAR tới ô tường gần nhất."""
    def __init__(self, grid, sigma):
        info = grid.info
        self.res, self.ox, self.oy = info.resolution, info.origin.position.x, info.origin.position.y
        data = np.array(grid.data, dtype=np.int16).reshape(info.height, info.width)
        self.free = (data >= 0) & (data < 25)
        self.occupied = data >= 65
        self.dist = distance_transform_edt(data < 65)*self.res
        self.score = np.exp(-self.dist**2/(2*sigma**2)).astype(np.float32)
        self.H, self.W = self.score.shape

    def evaluate(self, poses, pts):
        # poses: (N,3) [x,y,yaw]; pts: (M,2) điểm LiDAR trong base_link. Trả về (N,) điểm khớp.
        c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        gx = poses[:, 0:1] + c*pts[None, :, 0] - s*pts[None, :, 1]
        gy = poses[:, 1:2] + s*pts[None, :, 0] + c*pts[None, :, 1]
        i = ((gx-self.ox)/self.res).astype(np.int32)
        j = ((gy-self.oy)/self.res).astype(np.int32)
        ok = (i >= 0) & (i < self.W) & (j >= 0) & (j < self.H)
        v = np.zeros(i.shape, np.float32)
        v[ok] = self.score[j[ok], i[ok]]
        return v.mean(axis=1)

    def footprint_hits(self, pose, xmin, xmax, halfwidth, shrink=.03, step=.02):
        # Số ô TƯỜNG (static map) nằm trong khung xe đặt tại pose. Khung co vào `shrink` mỗi
        # phía để dung sai bản đồ/AMCL vài cm sát tường không bị tính. Xe thật không thể đứng
        # đè lên tường nên tư thế có nhiều ô tường trong khung là tư thế không thể có.
        c, s = math.cos(pose[2]), math.sin(pose[2]); hits = 0
        for u in np.arange(xmin+shrink, xmax-shrink+1e-9, step):
            for v in np.arange(-halfwidth+shrink, halfwidth-shrink+1e-9, step):
                i = int((pose[0]+u*c-v*s-self.ox)/self.res); j = int((pose[1]+u*s+v*c-self.oy)/self.res)
                if 0 <= i < self.W and 0 <= j < self.H and self.occupied[j, i]:
                    hits += 1
        return hits

    def match_ratio(self, pose, pts, tol):
        # Tỉ lệ điểm LiDAR nằm cách tường <= tol: con số dễ đọc cho người vận hành.
        c, s = math.cos(pose[2]), math.sin(pose[2])
        gx = pose[0]+c*pts[:, 0]-s*pts[:, 1]; gy = pose[1]+s*pts[:, 0]+c*pts[:, 1]
        i = ((gx-self.ox)/self.res).astype(np.int32); j = ((gy-self.oy)/self.res).astype(np.int32)
        ok = (i >= 0) & (i < self.W) & (j >= 0) & (j < self.H)
        d = np.full(len(pts), 9.)
        d[ok] = self.dist[j[ok], i[ok]]
        return float(np.mean(d <= tol))


def search(m, pts, center, radius, angle, step, astep, batch=20000):
    xs = np.arange(-radius, radius+1e-9, step)
    ts = np.arange(-angle, angle+1e-9, astep)
    X, Y, T = np.meshgrid(center[0]+xs, center[1]+xs, center[2]+ts, indexing='ij')
    poses = np.stack([X.ravel(), Y.ravel(), T.ravel()], 1)
    return poses, np.concatenate([m.evaluate(poses[k:k+batch], pts) for k in range(0, len(poses), batch)])


def refine(m, pts_all, pose):
    for radius, angle, step, astep in ((.12, math.radians(6), .02, math.radians(1)),
                                       (.03, math.radians(1.5), .01, math.radians(.5))):
        poses, sc = search(m, pts_all, pose, radius, angle, step, astep)
        pose = poses[int(np.argmax(sc))]
    return pose, float(m.evaluate(np.array([pose]), pts_all)[0])


HINT_FILE = os.path.expanduser('~/.ros/forklift_last_pose.json')


def map_key(grid):
    # Dấu vân bản đồ: chỉ dùng pose nhớ khi đúng bản đồ đang chạy (kích thước, ô, gốc).
    i = grid.info
    return [i.width, i.height, round(i.resolution, 4), round(i.origin.position.x, 3), round(i.origin.position.y, 3)]


def remember(path, period):
    # 12/11/2026 (người dùng yêu cầu): chạy suốt phiên, ghi pose AMCL (TF map -> base_link)
    # mỗi `period` giây vào file. Lần khởi động sau, khi phòng gần đối xứng cho hai tư thế
    # ngang điểm, auto_localize chọn tư thế gần pose đã nhớ thay vì bắt đặt tay.
    rclpy.init()
    node = rclpy.create_node('pose_memory')
    buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, node)
    got = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, '/map', lambda m: got.__setitem__('map', m), latched)
    # 12/11/2026 22:19: chỉ nhớ pose CUỐI là chưa đủ: xe chạy xong đứng giữa phòng, người vận
    # hành bê về chỗ xuất phát quen thuộc rồi mới bật lại -> pose cuối không gần ứng viên nào.
    # Nhớ thêm pose XUẤT PHÁT của tối đa 5 phiên gần nhất: lấy khi đã định vị và xe đứng yên
    # (lệch < 5 cm, < 3°) 10 s đầu tiên, để AMCL kịp hội tụ sau /initialpose.
    last = None; due = 0.; first = None; first_at = 0.; start_saved = False
    try:
        old = json.load(open(path))
    except (OSError, ValueError):
        old = {}
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.2)
            if time.monotonic() < due or 'map' not in got:
                continue
            due = time.monotonic()+period
            try:
                t = buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
            except Exception:
                continue
            pose = [round(t.translation.x, 3), round(t.translation.y, 3), round(yaw(t.rotation), 3)]
            key = map_key(got['map'])
            starts = [q for q in old.get('starts', []) if q.get('map') == key]
            if not start_saved:
                if first is None or math.hypot(pose[0]-first[0], pose[1]-first[1]) > .05 or abs(wrap(pose[2]-first[2])) > math.radians(3):
                    first, first_at = pose, time.monotonic()
                elif time.monotonic()-first_at >= 10.:
                    start_saved = True
                    starts = [q for q in starts if math.hypot(q['x']-pose[0], q['y']-pose[1]) > .2
                              or abs(wrap(q['yaw']-pose[2])) > math.radians(20)]
                    starts = ([dict(x=pose[0], y=pose[1], yaw=pose[2], map=key)]+starts)[:5]
                    old['starts'] = starts; last = None
            if pose == last:
                continue
            last = pose
            old.update(x=pose[0], y=pose[1], yaw=pose[2], map=key, wall_time=time.time(), starts=starts)
            tmp = path+'.tmp'
            with open(tmp, 'w') as f:
                json.dump(old, f)
            os.replace(tmp, path)   # ghi nguyên tử: tắt nguồn giữa chừng không làm hỏng file
    except KeyboardInterrupt:
        pass
    return 0


def load_hint(path, grid, log):
    try:
        with open(path) as f:
            h = json.load(f)
    except (OSError, ValueError):
        return None
    key = map_key(grid)
    hints = [(float(q['x']), float(q['y']), float(q['yaw'])) for q in h.get('starts', []) if q.get('map') == key]
    if h.get('map') == key and 'x' in h:
        hints.insert(0, (float(h['x']), float(h['y']), float(h['yaw'])))
    if not hints:
        log.info('Pose đã nhớ thuộc bản đồ khác hoặc chưa có: bỏ qua')
    return hints


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--global', dest='global_search', action='store_true', help='tìm khắp vùng trống của bản đồ')
    ap.add_argument('--radius', type=float, default=1.0, help='bán kính tìm quanh pose AMCL (m), mặc định 1,0')
    ap.add_argument('--angle', type=float, default=90., help='góc tìm quanh pose AMCL (độ), mặc định ±90')
    ap.add_argument('--scan', default='/scan_raw', help='topic LiDAR (mặc định /scan_raw)')
    ap.add_argument('--dry-run', action='store_true', help='chỉ in kết quả, không gửi /initialpose')
    # Ba cờ dưới cho navigation_real.launch.py tự chạy lúc khởi động (02/11/2026): AMCL
    # set_initial_pose=False nên chưa có frame map tới khi có /initialpose, global costmap
    # chờ mãi "frame does not exist". Scan qua Wi-Fi có thể tới muộn hàng chục giây.
    ap.add_argument('--wait', type=float, default=15., help='chờ /map, scan, TF và AMCL tối đa (s), mặc định 15')
    ap.add_argument('--strict', action='store_true',
                    help='có tư thế khác gần ngang điểm (phòng đối xứng) thì KHÔNG gửi, để người vận hành đặt tay')
    ap.add_argument('--if-unlocalized', action='store_true',
                    help='đã có TF map -> base_link (người vận hành đặt pose rồi) thì bỏ qua')
    ap.add_argument('--hint-file', default=HINT_FILE, help='file pose đã nhớ (mặc định ~/.ros/forklift_last_pose.json)')
    ap.add_argument('--hint-radius', type=float, default=.5, help='tư thế cách pose nhớ trong bán kính này (m) mới dùng')
    ap.add_argument('--hint-angle', type=float, default=35., help='và lệch góc trong khoảng này (độ)')
    ap.add_argument('--remember', action='store_true', help='chạy nền, ghi pose AMCL vào --hint-file mỗi 2 s')
    # Khung xe (robot.yaml: footprint_xmin/xmax/halfwidth, xe không tải) để loại tư thế đè tường.
    ap.add_argument('--footprint', type=float, nargs=3, default=[-.1751, .4513, .225145],
                    metavar=('XMIN', 'XMAX', 'HALFWIDTH'), help='khung xe trong base_link (m)')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if args.remember:
        return remember(args.hint_file, 2.)

    rclpy.init()
    node = rclpy.create_node('auto_localize')
    log = node.get_logger()
    buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, node)
    got = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, '/map', lambda m: got.__setitem__('map', m), latched)
    node.create_subscription(LaserScan, args.scan, lambda m: got.__setitem__('scan', m), qos_profile_sensor_data)
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    started = time.monotonic(); end = started+args.wait; sensor = robot = None
    while time.monotonic() < end and (sensor is None or 'map' not in got or (robot is None and not args.global_search)):
        rclpy.spin_once(node, timeout_sec=.1)
        if 'scan' in got:
            try:
                sensor = buf.lookup_transform('base_link', got['scan'].header.frame_id, rclpy.time.Time()).transform
                robot = buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
            except Exception:
                pass
    if 'map' not in got or sensor is None:
        log.error('Thiếu /map, %s hoặc TF base_link <- laser (navigation/LiDAR đã chạy chưa? cùng ROS_DOMAIN_ID?)' % args.scan)
        return 1
    if robot is None and not args.global_search:
        log.error('Chưa có TF map -> base_link (AMCL chưa chạy); thử --global')
        return 1
    if args.if_unlocalized:
        # Vòng chờ trên thoát ngay khi có /map + scan (chế độ --global), buffer TF có thể
        # chưa kịp nhận map -> odom: nghe thêm tối đa 2 s rồi mới kết luận chưa định vị.
        tf_end = time.monotonic()+2.
        while time.monotonic() < tf_end:
            try:
                buf.lookup_transform('map', 'base_link', rclpy.time.Time())
                log.info('Đã có pose AMCL (TF map -> base_link): không tự định vị lại')
                return 0
            except Exception:
                rclpy.spin_once(node, timeout_sec=.1)

    # Điểm LiDAR trong base_link (LiDAR xe thật lắp xoay +90°: dùng TF thật, không giả định).
    scan = got['scan']; a0 = yaw(sensor.rotation)
    r = np.array(scan.ranges, dtype=np.float64)
    a = scan.angle_min+np.arange(len(r))*scan.angle_increment+a0
    ok = np.isfinite(r) & (r >= max(.12, scan.range_min)) & (r <= scan.range_max)
    pts_all = np.stack([sensor.translation.x+r[ok]*np.cos(a[ok]), sensor.translation.y+r[ok]*np.sin(a[ok])], 1)
    if len(pts_all) < 50:
        log.error('LiDAR chỉ có %d điểm hợp lệ' % len(pts_all)); return 1
    pts = pts_all[::3]
    m = Matcher(got['map'], sigma=.04)
    t0 = time.monotonic()

    if args.global_search:
        # Mọi ô trống (bước 10 cm) × 72 hướng (5°), rồi tinh chỉnh 10 ứng viên tốt nhất.
        jj, ii = np.nonzero(m.free[::2, ::2]) if m.res < .075 else np.nonzero(m.free)
        k = 2 if m.res < .075 else 1
        xy = np.stack([m.ox+(ii*k+.5)*m.res, m.oy+(jj*k+.5)*m.res], 1)
        ts = np.radians(np.arange(0, 360, 5))
        poses = np.concatenate([np.column_stack([xy, np.full(len(xy), t)]) for t in ts])
        sc = np.concatenate([m.evaluate(poses[i:i+20000], pts) for i in range(0, len(poses), 20000)])
        order = np.argsort(sc)[::-1]
        seeds = []
        for idx in order:
            p = poses[idx]
            if all(math.hypot(p[0]-q[0], p[1]-q[1]) > .3 or abs(wrap(p[2]-q[2])) > math.radians(20) for q in seeds):
                seeds.append(p)
            if len(seeds) >= 10:
                break
    else:
        cur = (robot.translation.x, robot.translation.y, yaw(robot.rotation))
        log.info('Pose AMCL hiện tại: x=%.3f y=%.3f yaw=%.1f°, khớp %.0f%%' % (
            cur[0], cur[1], math.degrees(cur[2]), 100*m.match_ratio(cur, pts_all, .08)))
        poses, sc = search(m, pts, cur, args.radius, math.radians(args.angle), .05, math.radians(3))
        order = np.argsort(sc)[::-1]
        seeds = []
        for idx in order:
            p = poses[idx]
            if all(math.hypot(p[0]-q[0], p[1]-q[1]) > .3 or abs(wrap(p[2]-q[2])) > math.radians(20) for q in seeds):
                seeds.append(p)
            if len(seeds) >= 5:
                break

    results = sorted((refine(m, pts_all, s) for s in seeds), key=lambda x: -x[1])
    # 12/11/2026: log 19:28 và 19:34, ứng viên thứ hai (-0,33, -0,59, 82°) đạt > 90 % điểm nhưng
    # đặt thân xe đè 36 ô tường (co khung 3 cm vẫn còn 7 ô) -> --strict từ chối, phải đặt tay.
    # Bỏ các tư thế không thể có (>= 3 ô tường trong khung co 3 cm) trước khi xét "ngang điểm";
    # nếu bỏ hết thì giữ danh sách cũ (bản đồ quá sát/lệch, không đoán thêm).
    feasible = [r for r in results if m.footprint_hits(r[0], *args.footprint) < 3]
    if feasible and len(feasible) < len(results):
        log.info('Bỏ %d tư thế đặt thân xe đè lên tường bản đồ' % (len(results)-len(feasible)))
        results = feasible
    best, score = results[0]
    ratio = m.match_ratio(best, pts_all, .08)
    log.info('Tốt nhất: x=%.3f y=%.3f yaw=%.1f°, điểm %.3f, khớp bản đồ %.0f%% (%.1f s)' % (
        best[0], best[1], math.degrees(wrap(best[2])), score, 100*ratio, time.monotonic()-t0))
    # Phòng đối xứng có thể cho hai tư thế gần ngang điểm: cảnh báo để người vận hành nhìn lại.
    other = next((p for p, s in results[1:] if s > .9*score and
                  (math.hypot(p[0]-best[0], p[1]-best[1]) > .3 or abs(wrap(p[2]-best[2])) > math.radians(20))), None)
    if other is not None:
        log.warn('Có tư thế khác gần ngang điểm: x=%.2f y=%.2f yaw=%.0f° -> kiểm tra LiDAR trong RViz' % (
            other[0], other[1], math.degrees(wrap(other[2]))))
        # Dùng pose đã nhớ để chọn: chỉ khi ĐÚNG MỘT nhóm tư thế ngang điểm nằm gần pose nhớ.
        # Xe bị bê sang chỗ khác thì không nhóm nào gần -> vẫn bắt đặt tay như cũ.
        hints = load_hint(args.hint_file, got['map'], log) or []
        chosen = None
        if hints:
            # Gần BẤT KỲ pose nhớ nào (pose cuối phiên trước hoặc pose xuất phát các phiên trước).
            near = [p for p, s in results if s > .9*score and any(
                math.hypot(p[0]-h[0], p[1]-h[1]) <= args.hint_radius and abs(wrap(p[2]-h[2])) <= math.radians(args.hint_angle)
                for h in hints)]
            groups = []
            for p in near:
                if all(math.hypot(p[0]-q[0], p[1]-q[1]) > .3 or abs(wrap(p[2]-q[2])) > math.radians(20) for q in groups):
                    groups.append(p)
            if len(groups) == 1:
                chosen = groups[0]
                log.info('Chọn tư thế gần pose đã nhớ (%d pose nhớ): x=%.3f y=%.3f yaw=%.1f°' % (
                    len(hints), chosen[0], chosen[1], math.degrees(wrap(chosen[2]))))
        if chosen is not None:
            best = chosen; ratio = m.match_ratio(best, pts_all, .08)
        elif args.strict:
            log.error('--strict: không tự gửi /initialpose khi có hai tư thế gần ngang điểm; đặt 2D Pose Estimate trên RViz')
            return 1
        else:
            log.warn('Tự chọn tư thế điểm cao nhất (x=%.2f y=%.2f yaw=%.0f°). Nếu điểm LiDAR không đè tường trên RViz '
                     'thì đặt lại bằng 2D Pose Estimate' % (best[0], best[1], math.degrees(wrap(best[2]))))
    if ratio < .5:
        log.error('Khớp dưới 50%%: không gửi /initialpose (bản đồ sai phòng, bị che nhiều hoặc đồ đạc đổi chỗ)')
        return 1
    if args.dry_run:
        return 0

    msg = PoseWithCovarianceStamped(); msg.header.frame_id = 'map'
    msg.pose.pose.position.x, msg.pose.pose.position.y = float(best[0]), float(best[1])
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(best[2]/2), math.cos(best[2]/2)
    cov = [0.]*36; cov[0] = cov[7] = .01; cov[35] = .01; msg.pose.covariance = cov
    # AMCL chỉ đăng ký /initialpose khi đã active (lifecycle), có thể sau khi /map đã tới.
    end = max(time.monotonic()+3., started+args.wait)
    while pub.get_subscription_count() == 0 and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
    if pub.get_subscription_count() == 0:
        log.error('Không có AMCL nhận /initialpose'); return 1
    for _ in range(3):
        msg.header.stamp = node.get_clock().now().to_msg(); pub.publish(msg); rclpy.spin_once(node, timeout_sec=.3)
    log.info('Đã gửi /initialpose. Kiểm tra RViz: điểm LiDAR phải nằm đè lên tường.')
    node.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
