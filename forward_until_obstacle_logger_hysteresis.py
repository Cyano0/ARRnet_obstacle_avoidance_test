#!/usr/bin/env python3
import math, time, os, csv
from typing import Optional, Iterable, Tuple, List

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, QoSPresetProfiles, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import PointCloud2, LaserScan
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException

try:
    from sensor_msgs_py import point_cloud2 as pc2
except Exception:
    pc2 = None

def rect_contains(x, y, xmin, xmax, ymin, ymax) -> bool:
    return (xmin <= x <= xmax) and (ymin <= y <= ymax)

def yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w*q.z + q.x*q.y)
    cosy_cosp = 1.0 - 2.0*(q.y*q.y + q.z*q.z)
    return math.atan2(siny_cosp, cosy_cosp)

def tf2d(tf: Optional[TransformStamped]):
    if tf is None:
        return 0.0, 0.0, 0.0
    return tf.transform.translation.x, tf.transform.translation.y, yaw_from_quat(tf.transform.rotation)

def qos_sensor_data() -> QoSProfile:
    return QoSPresetProfiles.SENSOR_DATA.value

def qos_reliable(depth:int=10) -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        durability=DurabilityPolicy.VOLATILE,
    )

class ForwardUntilObstacleLogger(Node):
    """
    Forward until obstacle inside STOP polygon. Requires RELEASE polygon clear dwell to arm.
    Logs time-to-stop & distance via odom; falls back to time-only logging if odom absent.
    """

    _ODOM_CANDIDATES = [
        '/odom',
        '/diff_drive_controller/odom',
        '/ackermann_controller/odometry',
        '/odometry/local',
        '/odometry/global',
        '/ackermann_controller/tf_odometry',
    ]

    def __init__(self):
        super().__init__('forward_until_obstacle_anyscan')

        # --- parameters ---
        self.declare_parameter('front_topic', '/front_lidar/points')
        self.declare_parameter('front_type', '')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('assume_in_base', True)

        self.declare_parameter('cmd_vel_topics', '/cmd_vel')
        self.declare_parameter('speed_mps', 1.0)
        self.declare_parameter('max_run_time_s', 60.0)
        self.declare_parameter('pub_rate_hz', 20.0)
        self.declare_parameter('stop_hold_s', 0.5)
        self.declare_parameter('arming_delay_s', 0.5)

        self.declare_parameter('poly_xmin', 0.20)
        self.declare_parameter('poly_xmax', 0.80)
        self.declare_parameter('poly_ymin', -0.25)
        self.declare_parameter('poly_ymax',  0.25)

        self.declare_parameter('release_margin_m', 0.05)
        self.declare_parameter('require_clear_on_start', True)
        self.declare_parameter('clear_dwell_s', 0.5)

        self.declare_parameter('min_z', -9.9)
        self.declare_parameter('max_z',  9.9)

        self.declare_parameter('odom_topic', 'auto')        # <—— NEW: 'auto' tries common topics
        self.declare_parameter('v_stop_threshold', 0.03)
        self.declare_parameter('stop_dwell_s', 0.20)
        self.declare_parameter('csv_path', '/tmp/stop_metrics.csv')

        gp = lambda n: self.get_parameter(n).get_parameter_value()
        self.front_topic    = gp('front_topic').string_value
        self.front_type     = gp('front_type').string_value
        self.base_frame     = gp('base_frame').string_value
        self.assume_in_base = bool(self.get_parameter('assume_in_base').value)

        raw                 = gp('cmd_vel_topics').string_value
        self.cmd_topics     = [t.strip() for t in (raw or '').split(',') if t.strip()] or ['/cmd_vel']

        self.speed          = float(self.get_parameter('speed_mps').value)
        self.max_run        = float(self.get_parameter('max_run_time_s').value)
        self.rate_hz        = float(self.get_parameter('pub_rate_hz').value)
        self.stop_hold      = float(self.get_parameter('stop_hold_s').value)
        self.arm_delay      = float(self.get_parameter('arming_delay_s').value)

        self.xmin           = float(self.get_parameter('poly_xmin').value)
        self.xmax           = float(self.get_parameter('poly_xmax').value)
        self.ymin           = float(self.get_parameter('poly_ymin').value)
        self.ymax           = float(self.get_parameter('poly_ymax').value)

        self.release_margin = float(self.get_parameter('release_margin_m').value)
        self.require_clear_on_start = bool(self.get_parameter('require_clear_on_start').value)
        self.clear_dwell_s  = float(self.get_parameter('clear_dwell_s').value)

        self.min_z          = float(self.get_parameter('min_z').value)
        self.max_z          = float(self.get_parameter('max_z').value)

        self.odom_topic     = gp('odom_topic').string_value
        self.v_thresh       = float(self.get_parameter('v_stop_threshold').value)
        self.stop_dwell     = float(self.get_parameter('stop_dwell_s').value)
        self.csv_path       = gp('csv_path').string_value

        if not self.front_type:
            t = (self.front_topic or '').lower()
            self.front_type = 'cloud' if ('points' in t or 'cloud' in t) else 'scan'

        # hysteresis release polygon
        self.rxmin = self.xmin + self.release_margin
        self.rxmax = self.xmax - self.release_margin
        self.rymin = self.ymin + self.release_margin
        self.rymax = self.ymax - self.release_margin

        # pubs / tf
        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.pubs = [ self.create_publisher(Twist, t, 10) for t in self.cmd_topics ]

        # ---- state (init BEFORE any subs) ----
        self._start = time.monotonic()
        self._stopped_since: Optional[float] = None
        self._stop_requested = False

        self._front_count = 0
        self._front_last_time = 0.0

        self._armed = False
        self._last_clear_start: Optional[float] = None
        self._ever_moved = False

        # logging via odom
        self._odom_ready = False
        self._odom_last_rx = 0.0
        self._last_pose_xy: Optional[Tuple[float, float]] = None
        self._triggered = False
        self._t_trigger = 0.0
        self._p_trigger_xy: Optional[Tuple[float, float]] = None
        self._t_below_thresh_start: Optional[float] = None
        self._logged = False

        # ---- subscriptions ----
        front_qos = self._peek_qos(self.front_topic)
        if self.front_type.lower() == 'scan':
            self.create_subscription(LaserScan, self.front_topic, self._on_front_scan, front_qos)
        else:
            if pc2 is None:
                self.get_logger().error("sensor_msgs_py.point_cloud2 not available.")
            self.create_subscription(PointCloud2, self.front_topic, self._on_front_cloud, front_qos)

        # odom: auto-select if requested
        self._resolve_odom_topic()
        odom_qos = self._peek_qos(self.odom_topic)
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, odom_qos)

        # timers
        self.dt = 1.0 / max(1.0, self.rate_hz)
        self.timer = self.create_timer(self.dt, self._tick)
        self.create_timer(1.0, self._heartbeat)

        # CSV header
        self._ensure_csv_header()

        qos_str = 'RELIABLE' if front_qos.reliability == ReliabilityPolicy.RELIABLE else 'BestEffort'
        self.get_logger().info(
            "ForwardUntilObstacle (auto-QoS + hysteresis + CSV)\n"
            f"  front='{self.front_topic}' ({self.front_type}, qos={qos_str}) base='{self.base_frame}' assume_in_base={self.assume_in_base}\n"
            f"  STOP poly x∈[{self.xmin:.2f},{self.xmax:.2f}] y∈[{self.ymin:.2f},{self.ymax:.2f}]\n"
            f"  REL  poly x∈[{self.rxmin:.2f},{self.rxmax:.2f}] y∈[{self.rymin:.2f},{self.rymax:.2f}] (margin {self.release_margin:.2f} m)\n"
            f"  clear-on-start={self.require_clear_on_start} dwell={self.clear_dwell_s:.2f}s, arming_delay={self.arm_delay:.2f}s\n"
            f"  outputs: {', '.join(self.cmd_topics)} @ {self.rate_hz:.0f} Hz; speed {self.speed:.2f} m/s; window {self.max_run:.2f}s\n"
            f"  odom='{self.odom_topic}' v_stop<{self.v_thresh:.2f} m/s for {self.stop_dwell:.2f}s → CSV {self.csv_path}"
        )

    # ------- utils -------
    def _peek_qos(self, topic: str) -> QoSProfile:
        t0 = time.monotonic()
        qos = qos_sensor_data()
        while (time.monotonic() - t0) < 2.0:
            pubs = self.get_publishers_info_by_topic(topic)
            if pubs:
                any_rel = any(pi.qos_profile.reliability == ReliabilityPolicy.RELIABLE for pi in pubs)
                qos = qos_reliable() if any_rel else qos_sensor_data()
                break
            rclpy.spin_once(self, timeout_sec=0.05)
        return qos

    def _resolve_odom_topic(self):
        if self.odom_topic and self.odom_topic != 'auto':
            return
        for cand in self._ODOM_CANDIDATES:
            if self.get_publishers_info_by_topic(cand):
                self.odom_topic = cand
                self.get_logger().info(f"Auto-selected odom topic: {self.odom_topic}")
                return
        # none found; keep first candidate but warn
        self.odom_topic = self._ODOM_CANDIDATES[0]
        self.get_logger().warn(f"No odom publishers found; will try '{self.odom_topic}'. "
                               f"Logging will fall back to time-only if no odom is received.")

    # ------- CSV -------
    def _ensure_csv_header(self):
        try:
            d = os.path.dirname(self.csv_path)
            if d:
                os.makedirs(d, exist_ok=True)
            need_header = not os.path.exists(self.csv_path) or os.path.getsize(self.csv_path) == 0
            if need_header:
                with open(self.csv_path, 'w', newline='') as f:
                    csv.writer(f).writerow([
                        'stamp_wall','front_topic','front_type',
                        't_trigger','t_stop','dt_stop',
                        'dist_stop','speed_cmd',
                        'v_stop_threshold','stop_dwell',
                        'poly_xmin','poly_xmax','poly_ymin','poly_ymax',
                        'base_frame','odom_topic','stop_mode'  # <— NEW column
                    ])
                self.get_logger().info(f"CSV created: {self.csv_path}")
        except Exception as e:
            self.get_logger().warn(f"CSV header failed: {e}")

    def _append_csv(self, row: list):
        try:
            with open(self.csv_path, 'a', newline='') as f:
                csv.writer(f).writerow(row)
            self.get_logger().info(f"Wrote row to {self.csv_path}")
        except Exception as e:
            self.get_logger().warn(f"CSV write failed: {e}")

    # ------- callbacks -------
    def _on_front_scan(self, scan: LaserScan):
        self._front_last_time = time.monotonic()
        self._front_count += 1
        if self._in_arming_delay(): return
        tf = None if self.assume_in_base else self._lookup_tf(self.base_frame, scan.header.frame_id)
        hit_stop = self._scan_hits_poly(scan, tf, stop=True)
        clear_rel = not self._scan_hits_poly(scan, tf, stop=False)
        self._update_arming(hit_stop, clear_rel, "LaserScan")

    def _on_front_cloud(self, cloud: PointCloud2):
        self._front_last_time = time.monotonic()
        self._front_count += 1
        if self._in_arming_delay(): return
        tf = None if self.assume_in_base else self._lookup_tf(self.base_frame, cloud.header.frame_id)
        hit_stop = self._cloud_hits_poly(cloud, tf, stop=True)
        clear_rel = not self._cloud_hits_poly(cloud, tf, stop=False)
        self._update_arming(hit_stop, clear_rel, "PointCloud2")

    def _update_arming(self, hit_stop: bool, clear_rel: bool, src: str):
        now = time.monotonic()
        if hit_stop:
            if not self._stop_requested:
                self.get_logger().warn(f"Obstacle entered STOP polygon ({src}) → STOP.")
                self._triggered = True
                self._t_trigger = now
                self._t_below_thresh_start = None
                self._logged = False
                if self._last_pose_xy is not None:
                    self._p_trigger_xy = (self._last_pose_xy[0], self._last_pose_xy[1])
                else:
                    self._p_trigger_xy = None
            self._stop_requested = True
            self._armed = False
            self._last_clear_start = None
            return

        if clear_rel:
            if self._last_clear_start is None:
                self._last_clear_start = now
            if (not self._armed) and (now - self._last_clear_start >= self.clear_dwell_s):
                self._armed = True
        else:
            self._last_clear_start = None
            if self.require_clear_on_start and not self._ever_moved:
                self._armed = False

    def _on_odom(self, msg: Odometry):
        self._odom_ready = True
        self._odom_last_rx = time.monotonic()
        self._last_pose_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

        if not (self._triggered and not self._logged):
            return

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        v  = math.hypot(vx, vy)

        if v < self.v_thresh:
            if self._t_below_thresh_start is None:
                self._t_below_thresh_start = time.monotonic()
            elif (time.monotonic() - self._t_below_thresh_start) >= self.stop_dwell:
                t_stop = time.monotonic()
                dt = (t_stop - self._t_trigger) if self._t_trigger > 0 else float('nan')
                dist = float('nan')
                if self._p_trigger_xy is not None and self._last_pose_xy is not None:
                    dx = self._last_pose_xy[0] - self._p_trigger_xy[0]
                    dy = self._last_pose_xy[1] - self._p_trigger_xy[1]
                    dist = math.hypot(dx, dy)
                self._append_csv([
                    int(time.time()), self.front_topic, (self.front_type or '(auto)'),
                    f"{self._t_trigger:.6f}", f"{t_stop:.6f}", f"{dt:.6f}",
                    f"{dist:.6f}", f"{self.speed:.3f}",
                    f"{self.v_thresh:.3f}", f"{self.stop_dwell:.3f}",
                    f"{self.xmin:.3f}", f"{self.xmax:.3f}", f"{self.ymin:.3f}", f"{self.ymax:.3f}",
                    self.base_frame, self.odom_topic, 'odom'
                ])
                self._logged = True
        else:
            self._t_below_thresh_start = None

    # ------- geometry -------
    def _lookup_tf(self, target: str, source: str) -> Optional[TransformStamped]:
        try:
            return self.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None

    def _scan_hits_poly(self, scan: LaserScan, tf: Optional[TransformStamped], stop: bool) -> bool:
        xmin, xmax, ymin, ymax = (self.xmin, self.xmax, self.ymin, self.ymax) if stop else (self.rxmin, self.rxmax, self.rymin, self.rymax)
        tx, ty, yaw = tf2d(tf); cy, sy = math.cos(yaw), math.sin(yaw)
        a, inc, n = scan.angle_min, scan.angle_increment, len(scan.ranges)
        if n == 0 or inc == 0.0: return False
        rmin, rmax = max(0.0, scan.range_min), scan.range_max
        step = max(1, int(0.3 / max(1e-6, abs(inc))))
        for i in range(0, n, step):
            r = scan.ranges[i]
            if r is None or math.isnan(r) or math.isinf(r): continue
            if not (rmin <= r <= rmax): continue
            th = a + i*inc
            lx, ly = r*math.cos(th), r*math.sin(th)
            bx = cy*lx - sy*ly + tx
            by = sy*lx + cy*ly + ty
            if rect_contains(bx, by, xmin, xmax, ymin, ymax): return True
        return False

    def _cloud_hits_poly(self, cloud: PointCloud2, tf: Optional[TransformStamped], stop: bool) -> bool:
        if pc2 is None: return False
        xmin, xmax, ymin, ymax = (self.xmin, self.xmax, self.ymin, self.ymax) if stop else (self.rxmin, self.rxmax, self.rymin, self.rymax)
        tx, ty, yaw = tf2d(tf); cy, sy = math.cos(yaw), math.sin(yaw)
        try:
            it: Iterable = pc2.read_points(cloud, field_names=('x','y','z'), skip_nans=True)
        except Exception:
            return False
        stride = 10
        for idx, (x, y, z) in enumerate(it):
            if (idx % stride) != 0: continue
            if z < self.min_z or z > self.max_z: continue
            bx = cy*x - sy*y + tx
            by = sy*x + cy*y + ty
            if rect_contains(bx, by, xmin, xmax, ymin, ymax): return True
        return False

    # ------- control loop -------
    def _in_arming_delay(self) -> bool:
        return (time.monotonic() - self._start) < self.arm_delay

    def _tick(self):
        t = time.monotonic()
        elapsed = t - self._start

        twist = Twist()
        front_fresh = (t - self._front_last_time) < 1.0
        moving_ok = (self._armed and not self._stop_requested and elapsed < self.max_run and front_fresh)

        if moving_ok:
            twist.linear.x = self.speed
            self._ever_moved = True
        else:
            twist.linear.x = 0.0
            if self._stopped_since is None and (self._stop_requested or elapsed >= self.max_run):
                self._stopped_since = t

        for pub in self.pubs:
            pub.publish(twist)

        # Fallback: if triggered, not logged, and odom isn't arriving, log time-only
        if self._triggered and not self._logged:
            odom_stale = (t - self._odom_last_rx) > 1.0
            if odom_stale:
                # after we have been commanding zeros for stop_dwell, record a fallback stop
                if self._stopped_since is not None and (t - self._stopped_since) >= self.stop_dwell:
                    t_stop = t
                    dt = (t_stop - self._t_trigger) if self._t_trigger > 0 else float('nan')
                    self._append_csv([
                        int(time.time()), self.front_topic, (self.front_type or '(auto)'),
                        f"{self._t_trigger:.6f}", f"{t_stop:.6f}", f"{dt:.6f}",
                        "nan", f"{self.speed:.3f}",
                        f"{self.v_thresh:.3f}", f"{self.stop_dwell:.3f}",
                        f"{self.xmin:.3f}", f"{self.xmax:.3f}", f"{self.ymin:.3f}", f"{self.ymax:.3f}",
                        self.base_frame, (self.odom_topic or '(none)'), 'fallback'
                    ])
                    self.get_logger().warn("Odom not received — wrote FALLBACK row (time only).")
                    self._logged = True

        if self._stopped_since is not None and (t - self._stopped_since) >= self.stop_hold:
            if self.timer is not None:
                self.timer.cancel(); self.timer = None
            self.get_logger().info("Stopped. Holding idle; Ctrl+C to exit.", throttle_duration_sec=5.0)

    def _heartbeat(self):
        dwell = (time.monotonic() - self._last_clear_start) if self._last_clear_start else 0.0
        odom_age = time.monotonic() - self._odom_last_rx if self._odom_last_rx > 0 else float('inf')
        self.get_logger().info(
            f"front {self._front_count}/s | armed={self._armed} stop={self._stop_requested} "
            f"| rel_clear_dwell={dwell:.2f}s | odom_age={odom_age:.2f}s"
        )
        self._front_count = 0

def main():
    rclpy.init()
    node = ForwardUntilObstacleLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__':
    main()
