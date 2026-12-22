#!/usr/bin/env python3
"""ROS1 Noetic bridge: Mid-360 FAST-LIO2 global pose (TF map -> body) + Close-Range 3D LiDAR Box Tracker.

Provides TWO real-time capabilities over localhost UDP (zero ROS dependency in control scripts):
  1. Centimeter-accurate robot pose (x, y, z, yaw) in gravity-aligned Z-up 'map' frame (UDP 127.0.0.1:18765 @ 20Hz).
  2. Camera + Mid-360 LiDAR Box Fusion (receives camera ArUco hints on UDP 127.0.0.1:18766):
     - Anchors the camera-detected box 3D position AND front-face normal into the drift-free global 'map' frame.
     - Subscribes to RAW /livox/lidar (CustomMsg, min range 0.10m — NOT FAST-LIO2 /body_cloud which has a ~0.58m blind sphere).
     - Dynamically estimates the tabletop plane below the box and extracts the box cluster STRICTLY ABOVE the tabletop
       (z >= max(z_table + 0.07m, z_cam - 0.035m) up to z_cam + 0.19m), capturing the full upper front face & top front edge
       (80+ pts/frame all the way down to X = 0.22m!) while rejecting tabletops, wide walls, and robot torso/arm self-hits.
     - Tracks continuously via live raw /livox/lidar ('mid360_cloud') as long as the box remains visible in LiDAR (no 10s timeout!),
       and falls back cleanly to drift-free FAST-LIO2 global anchor ('mid360_lio') if a very flat box drops out of LiDAR FOV.
"""

import json
import math
import socket
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2
import tf2_ros

try:
    from livox_ros_driver2.msg import CustomMsg as LivoxCustomMsg
except Exception:
    LivoxCustomMsg = None


UDP_HOST = "127.0.0.1"
UDP_POSE_PORT = 18765
UDP_HINT_PORT = 18766


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def quat_to_rot_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    return np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qw * qz), 2.0 * (qx * qz + qw * qy)],
            [2.0 * (qx * qy + qw * qz), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qw * qx)],
            [2.0 * (qx * qz - qw * qy), 2.0 * (qy * qz + qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


def parse_livox_custom_robot(msg) -> np.ndarray:
    """Parse raw /livox/lidar CustomMsg (min_r=0.10m, +X fwd, +Y right, +Z down) -> robot (+X fwd, +Y left, +Z up).

    Pre-filters to the forward close-range corridor (0.18 <= x <= 1.30, |y| <= 0.65, robot z in [-0.70, +0.35])
    so per-frame Python cost stays < 4ms @ 10Hz.
    """
    pts = [
        (p.x, -p.y, -p.z)
        for p in msg.points
        if 0.18 <= p.x <= 1.30 and -0.65 <= p.y <= 0.65 and -0.35 <= p.z <= 0.70
    ]
    if not pts:
        return np.empty((0, 3), dtype=np.float32)
    return np.asarray(pts, dtype=np.float32)


def parse_pc2_xyz_robot(msg: PointCloud2) -> np.ndarray:
    """Fast vectorized parse of PointCloud2 (livox_frame: +X fwd, +Y right, +Z down) -> robot (+X fwd, +Y left, +Z up)."""
    n_pts = int(msg.width) * int(msg.height)
    if n_pts <= 0 or msg.point_step < 12 or not msg.data:
        return np.empty((0, 3), dtype=np.float32)

    offsets = {f.name: f.offset for f in msg.fields}
    ox = offsets.get("x", 0)
    oy = offsets.get("y", 4)
    oz = offsets.get("z", 8)
    step = int(msg.point_step)

    if ox == 0 and oy == 4 and oz == 8 and (step % 4 == 0):
        arr = np.frombuffer(msg.data, dtype=np.float32).reshape(-1, step // 4)
        lx = arr[:, 0]
        ly = arr[:, 1]
        lz = arr[:, 2]
    else:
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, step)
        lx = raw[:, ox : ox + 4].copy().view(np.float32).ravel()
        ly = raw[:, oy : oy + 4].copy().view(np.float32).ravel()
        lz = raw[:, oz : oz + 4].copy().view(np.float32).ravel()

    valid = np.isfinite(lx) & np.isfinite(ly) & np.isfinite(lz)
    lx, ly, lz = lx[valid], ly[valid], lz[valid]
    if lx.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    return np.column_stack((lx, -ly, -lz))


class Mid360Bridge:
    def __init__(self, parent_frame: str, child_frame: str, cloud_topic: str, raw_lidar_topic: str):
        self.parent_frame = parent_frame
        self.child_frame = child_frame
        self._lock = threading.Lock()

        # Latest map -> body transform
        self._R_mb = None
        self._t_mb = None
        self._yaw_mb = 0.0
        self._pose_ts = 0.0

        # Box fusion state (global 'map' frame anchor + live raw LiDAR tracking)
        self._box_cam_map = None      # Pure camera-anchored 3D position in 'map'
        self._box_map = None          # Active fused 3D position in 'map' (updated by camera & live raw LiDAR)
        self._box_cam_ts = 0.0
        self._box_cam_last_x = 9.9
        self._box_cam_z_body = -0.32  # Last clean camera-measured ArUco center Z in robot frame

        # Filtered desired robot heading in 'map' to face the box front-face squarely
        self._face_yaw_sin = 0.0
        self._face_yaw_cos = 0.0
        self._face_yaw_count = 0

        # Live close-range raw LiDAR state
        self._box_lidar_ts = 0.0
        self._box_lidar_pts = 0
        self._dx_bias = 0.0           # EMA of (cam_x - raw_lidar_x) when both see box
        self._z_table_est = None      # Live estimated tabletop Z (robot frame) below box

        self._stop = threading.Event()
        if LivoxCustomMsg is not None and raw_lidar_topic:
            self._cloud_source = raw_lidar_topic
            self._cloud_sub = rospy.Subscriber(raw_lidar_topic, LivoxCustomMsg, self._raw_livox_cb, queue_size=1)
        else:
            self._cloud_source = cloud_topic
            self._cloud_sub = rospy.Subscriber(cloud_topic, PointCloud2, self._pc2_cb, queue_size=1)

        self._hint_thread = threading.Thread(target=self._hint_udp_loop, daemon=True)
        self._hint_thread.start()

    def _robot_to_map(self, p_robot: np.ndarray, R_mb: np.ndarray, t_mb: np.ndarray) -> np.ndarray:
        p_livox = np.array([p_robot[0], -p_robot[1], -p_robot[2]], dtype=np.float64)
        return R_mb @ p_livox + t_mb

    def _map_to_robot_level(self, p_map: np.ndarray, t_mb: np.ndarray, yaw_mb: float) -> np.ndarray:
        """Project global 'map' point into gravity-level robot body frame (+X fwd, +Y left, +Z up)."""
        dx = float(p_map[0] - t_mb[0])
        dy = float(p_map[1] - t_mb[1])
        dz = float(p_map[2] - t_mb[2])
        c = math.cos(yaw_mb)
        s = math.sin(yaw_mb)
        return np.array([c * dx + s * dy, -s * dx + c * dy, dz], dtype=np.float64)

    def _estimate_table_z(self, pts: np.ndarray, py: float, z_cam_ref: float) -> float:
        """Estimate tabletop Z plane sitting just below the camera-detected box (if any table is present)."""
        tbl_mask = (
            (pts[:, 0] >= 0.40)
            & (pts[:, 0] <= 0.85)
            & (np.abs(pts[:, 1] - py) <= 0.35)
            & (pts[:, 2] >= z_cam_ref - 0.22)
            & (pts[:, 2] <= z_cam_ref - 0.05)
        )
        tbl = pts[tbl_mask]
        if tbl.shape[0] >= 25:
            z_med = float(np.median(tbl[:, 2]))
            if self._z_table_est is None:
                self._z_table_est = z_med
            else:
                self._z_table_est = 0.25 * z_med + 0.75 * self._z_table_est
        if self._z_table_est is not None:
            return float(self._z_table_est)
        return float(z_cam_ref - 0.12)

    def _extract_box_front_from_cloud(self, pts: np.ndarray, pred_body: np.ndarray, z_cam_ref: float):
        """Extract box front edge strictly ABOVE tabletop from raw /livox/lidar (captures both vertical face and box top edge)."""
        if pts.shape[0] < 15:
            return None, 0
        px, py = float(pred_body[0]), float(pred_body[1])
        if px < 0.20 or px > 1.25 or abs(py) > 0.55:
            return None, 0

        # Check elevation of box's upper edge (z_cam_ref + 0.12m) against G1's -47deg chin occlusion cone
        z_top_est = min(-0.02, z_cam_ref + 0.12)
        top_elev_deg = math.degrees(math.atan2(z_top_est, max(0.05, math.hypot(px, py))))
        if top_elev_deg < -45.5:
            return None, 0

        z_table = self._estimate_table_z(pts, py, z_cam_ref)
        # Strictly above tabletop by >= 7.0cm AND extends up to z_cam_ref + 0.19m to capture upright box upper face/top!
        z_lo = max(z_table + 0.070, z_cam_ref - 0.035)
        z_hi = z_cam_ref + 0.19

        # Tight box ROI excluding G1 torso (x < 0.22) and shoulder/arm self-hits (x < 0.27 & |y| > 0.13)
        x_lo = max(0.22, px - 0.14)
        x_hi = px + 0.18
        y_half = 0.16

        not_self = ~((pts[:, 0] < 0.27) & (np.abs(pts[:, 1]) > 0.13))
        mask = (
            not_self
            & (pts[:, 0] >= x_lo)
            & (pts[:, 0] <= x_hi)
            & (np.abs(pts[:, 1] - py) <= y_half)
            & (pts[:, 2] >= z_lo)
            & (pts[:, 2] <= z_hi)
        )
        roi = pts[mask]
        if roi.shape[0] < 15:
            return None, int(roi.shape[0])

        # Isolate front 7cm slice of the box (gives exact front-face X even when viewing box top + upper front face!)
        x_front_edge = float(np.percentile(roi[:, 0], 5))
        front = roi[roi[:, 0] <= x_front_edge + 0.07]
        if front.shape[0] < 12:
            return None, int(front.shape[0])

        # Reject wide tabletops/walls spanning the entire ROI width (our box is <= 27cm wide)
        y_span = float(np.percentile(front[:, 1], 90) - np.percentile(front[:, 1], 10))
        if y_span > 0.30:
            return None, 0

        raw_x = float(np.percentile(front[:, 0], 15))
        raw_y = float(np.median(front[:, 1]))
        raw_z = float(np.median(front[:, 2]))
        return np.array([raw_x, raw_y, raw_z], dtype=np.float64), int(front.shape[0])

    def _raw_livox_cb(self, msg) -> None:
        self._process_cloud_pts(parse_livox_custom_robot(msg))

    def _pc2_cb(self, msg: PointCloud2) -> None:
        self._process_cloud_pts(parse_pc2_xyz_robot(msg))

    def _process_cloud_pts(self, pts: np.ndarray) -> None:
        now = time.time()
        with self._lock:
            R_mb, t_mb, yaw_mb = self._R_mb, self._t_mb, self._yaw_mb
            box_map = None if self._box_map is None else self._box_map.copy()
            box_cam_map = None if self._box_cam_map is None else self._box_cam_map.copy()
            cam_age = now - self._box_cam_ts
            active_age = now - max(self._box_cam_ts, self._box_lidar_ts)
            dx_bias = self._dx_bias
            z_cam_ref = self._box_cam_z_body

        # Keep tracking as long as EITHER camera OR raw LiDAR saw the box within the last 10s (NO timeout while LiDAR sees box!)
        if R_mb is None or box_map is None or box_cam_map is None or active_age > 10.0:
            return

        pred_body = self._map_to_robot_level(box_map, t_mb, yaw_mb)
        raw_pos, n_pts = self._extract_box_front_from_cloud(pts, pred_body, z_cam_ref)
        if raw_pos is None:
            with self._lock:
                self._box_lidar_pts = n_pts
            return

        if cam_age <= 0.35:
            # Both camera AND raw LiDAR see the box right now -> calibrate front-face X offset for zero-jump handoff
            err_x = float(pred_body[0] - raw_pos[0])
            if abs(err_x) <= 0.06:
                with self._lock:
                    self._dx_bias = 0.25 * err_x + 0.75 * self._dx_bias
            with self._lock:
                self._box_lidar_ts = now
                self._box_lidar_pts = n_pts
        else:
            # Camera lost ArUco at close range -> LIVE raw /livox/lidar tracks the box continuously!
            est_x = float(raw_pos[0] + dx_bias)
            est_y = float(raw_pos[1])
            step_xy = float(math.hypot(est_x - pred_body[0], est_y - pred_body[1]))
            if 0.20 <= est_x <= 0.95 and abs(est_y) <= 0.45 and step_xy <= 0.14:
                c = math.cos(yaw_mb)
                s = math.sin(yaw_mb)
                new_map = np.array(
                    [
                        t_mb[0] + c * est_x - s * est_y,
                        t_mb[1] + s * est_x + c * est_y,
                        box_cam_map[2],
                    ],
                    dtype=np.float64,
                )
                with self._lock:
                    self._box_map = 0.35 * new_map + 0.65 * self._box_map
                    self._box_lidar_ts = now
                    self._box_lidar_pts = n_pts

    def _hint_udp_loop(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind((UDP_HOST, UDP_HINT_PORT))
            sock.settimeout(0.3)
        except Exception as exc:
            rospy.logwarn(f"[lidar_pose_bridge] Failed to bind hint port {UDP_HINT_PORT}: {exc}")
            sock.close()
            return

        try:
            while not self._stop.is_set() and not rospy.is_shutdown():
                try:
                    data, _ = sock.recvfrom(4096)
                    d = json.loads(data.decode("utf-8"))
                    if d.get("clear"):
                        with self._lock:
                            self._box_cam_map = None
                            self._box_map = None
                            self._box_cam_ts = 0.0
                            self._box_lidar_ts = 0.0
                            self._box_lidar_pts = 0
                            self._dx_bias = 0.0
                            self._z_table_est = None
                            self._face_yaw_sin = 0.0
                            self._face_yaw_cos = 0.0
                            self._face_yaw_count = 0
                        continue

                    bx, by, bz = float(d["bx"]), float(d["by"]), float(d["bz"])
                    edge_margin = d.get("edge_margin_px")
                    reproj_err = d.get("reproj_err")
                    face_yaw_rad = d.get("face_yaw_rad")
                    normal_z = d.get("normal_z")
                    now = time.time()

                    clean_frame = True
                    if edge_margin is not None and float(edge_margin) < 10.0:
                        clean_frame = False
                    if reproj_err is not None and float(reproj_err) > 2.5:
                        clean_frame = False

                    with self._lock:
                        R_mb, t_mb, yaw_mb = self._R_mb, self._t_mb, self._yaw_mb
                        if R_mb is not None and t_mb is not None:
                            if clean_frame or self._box_cam_map is None:
                                new_map = self._robot_to_map(np.array([bx, by, bz], dtype=np.float64), R_mb, t_mb)
                                if (
                                    self._box_cam_map is None
                                    or (now - self._box_cam_ts) > 1.5
                                    or float(np.linalg.norm(new_map - self._box_cam_map)) > 0.14
                                ):
                                    self._box_cam_map = new_map
                                    self._box_cam_z_body = bz
                                else:
                                    alpha_cam = 0.35 if bx <= 0.70 else 0.50
                                    self._box_cam_map = alpha_cam * new_map + (1.0 - alpha_cam) * self._box_cam_map
                                    self._box_cam_z_body = 0.35 * bz + 0.65 * self._box_cam_z_body
                                self._box_map = self._box_cam_map.copy()

                            if (
                                clean_frame
                                and face_yaw_rad is not None
                                and 0.30 <= bx <= 1.05
                                and abs(float(face_yaw_rad)) <= math.radians(32.0)
                                and (normal_z is None or abs(float(normal_z)) <= 0.38)
                                and (reproj_err is None or float(reproj_err) <= 2.0)
                            ):
                                desired_yaw = wrap_angle(yaw_mb + float(face_yaw_rad))
                                if self._face_yaw_count == 0 or (now - self._box_cam_ts) > 2.0:
                                    self._face_yaw_sin = math.sin(desired_yaw)
                                    self._face_yaw_cos = math.cos(desired_yaw)
                                    self._face_yaw_count = 1
                                else:
                                    self._face_yaw_sin = 0.25 * math.sin(desired_yaw) + 0.75 * self._face_yaw_sin
                                    self._face_yaw_cos = 0.25 * math.cos(desired_yaw) + 0.75 * self._face_yaw_cos
                                    self._face_yaw_count = min(100, self._face_yaw_count + 1)

                            self._box_cam_ts = now
                            self._box_cam_last_x = bx
                except socket.timeout:
                    continue
                except Exception:
                    continue
        finally:
            sock.close()

    def build_udp_packet(self, tr, q, ros_stamp: float) -> dict:
        R_mb = quat_to_rot_matrix(float(q.x), float(q.y), float(q.z), float(q.w))
        t_mb = np.array([float(tr.x), float(tr.y), float(tr.z)], dtype=np.float64)
        yaw = math.atan2(float(R_mb[1, 0]), float(R_mb[0, 0]))
        now = time.time()

        box_info = None
        with self._lock:
            self._R_mb = R_mb
            self._t_mb = t_mb
            self._yaw_mb = yaw
            self._pose_ts = now
            box_map = None if self._box_map is None else self._box_map.copy()
            box_cam_map = None if self._box_cam_map is None else self._box_cam_map.copy()
            cam_age = now - self._box_cam_ts
            lidar_age = now - self._box_lidar_ts
            lidar_pts = self._box_lidar_pts
            last_cam_x = self._box_cam_last_x
            dx_bias = self._dx_bias
            face_valid = self._face_yaw_count >= 3
            face_yaw_map = math.atan2(self._face_yaw_sin, self._face_yaw_cos) if face_valid else 0.0

        if box_cam_map is not None:
            face_yaw_err = wrap_angle(face_yaw_map - yaw) if face_valid else 0.0

            # Priority 1: LIVE raw /livox/lidar point cloud on the box above tabletop (continuous, NO 10s timeout!)
            if box_map is not None and lidar_age <= 0.50 and lidar_pts >= 12:
                pred_body = self._map_to_robot_level(box_map, t_mb, yaw)
                box_info = {
                    "x": round(float(pred_body[0]), 4),
                    "y": round(float(pred_body[1]), 4),
                    "z": round(float(pred_body[2]), 4),
                    "source": "mid360_cloud",
                    "pts": int(lidar_pts),
                    "cam_age_s": round(float(cam_age), 2),
                    "last_cam_x": round(float(last_cam_x), 3),
                    "dx_bias": round(float(dx_bias), 3),
                    "face_yaw_err": round(float(face_yaw_err), 4),
                    "face_yaw_valid": bool(face_valid),
                }
            # Priority 2: Drift-free Mid-360 FAST-LIO2 global anchor fallback (for up to 10s if box drops below LiDAR)
            elif cam_age <= 10.0 and last_cam_x <= 0.78:
                pred_cam_body = self._map_to_robot_level(box_cam_map, t_mb, yaw)
                box_info = {
                    "x": round(float(pred_cam_body[0]), 4),
                    "y": round(float(pred_cam_body[1]), 4),
                    "z": round(float(pred_cam_body[2]), 4),
                    "source": "mid360_lio",
                    "pts": int(lidar_pts),
                    "cam_age_s": round(float(cam_age), 2),
                    "last_cam_x": round(float(last_cam_x), 3),
                    "dx_bias": round(float(dx_bias), 3),
                    "face_yaw_err": round(float(face_yaw_err), 4),
                    "face_yaw_valid": bool(face_valid),
                }

        pkt = {
            "x": float(t_mb[0]),
            "y": float(t_mb[1]),
            "z": float(t_mb[2]),
            "yaw": float(yaw),
            "ts": now,
            "ros_stamp": float(ros_stamp),
            "source": "mid360_lio",
        }
        if box_info is not None:
            pkt["box"] = box_info
        return pkt

    def close(self) -> None:
        self._stop.set()


def main() -> None:
    rospy.init_node("g1_box_carry_lidar_pose_bridge", anonymous=True)
    parent_frame = rospy.get_param("~parent_frame", "map")
    child_frame = rospy.get_param("~child_frame", "body")
    cloud_topic = rospy.get_param("~cloud_topic", "/body_cloud")
    raw_lidar_topic = rospy.get_param("~raw_lidar_topic", "/livox/lidar")
    rate_hz = float(rospy.get_param("~rate_hz", 20.0))

    tf_buf = tf2_ros.Buffer(cache_time=rospy.Duration(5.0))
    _tf_listener = tf2_ros.TransformListener(tf_buf)
    bridge = Mid360Bridge(parent_frame, child_frame, cloud_topic, raw_lidar_topic)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    rospy.loginfo(
        f"[lidar_pose_bridge] TF {parent_frame}->{child_frame} + {bridge._cloud_source} box tracker -> "
        f"udp://{UDP_HOST}:{UDP_POSE_PORT} (hints on :{UDP_HINT_PORT}) @ {rate_hz:.0f}Hz"
    )

    rate = rospy.Rate(rate_hz)
    last_log = 0.0
    announced = False

    try:
        while not rospy.is_shutdown():
            try:
                tf_msg = tf_buf.lookup_transform(parent_frame, child_frame, rospy.Time(0), rospy.Duration(0.05))
                pkt = bridge.build_udp_packet(
                    tf_msg.transform.translation,
                    tf_msg.transform.rotation,
                    tf_msg.header.stamp.to_sec(),
                )
                sock.sendto(json.dumps(pkt).encode("utf-8"), (UDP_HOST, UDP_POSE_PORT))

                now_wall = pkt["ts"]
                if not announced:
                    announced = True
                    rospy.loginfo(
                        f"[lidar_pose_bridge] Mid-360 LIO + Box Tracker LOCKED! "
                        f"pos=({pkt['x']:+.3f},{pkt['y']:+.3f},{pkt['z']:+.3f})m yaw={math.degrees(pkt['yaw']):+.1f}deg"
                    )
                elif now_wall - last_log > 5.0:
                    b = pkt.get("box")
                    b_str = f" | box[{b['source']}]({b['x']:+.2f},{b['y']:+.2f},{b['z']:+.2f}) pts={b['pts']}" if b else ""
                    rospy.loginfo(
                        f"[lidar_pose_bridge] OK pos=({pkt['x']:+.3f},{pkt['y']:+.3f})m "
                        f"yaw={math.degrees(pkt['yaw']):+.1f}deg{b_str}"
                    )
                    last_log = now_wall
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                now_wall = time.time()
                if now_wall - last_log > 2.0:
                    rospy.loginfo(f"[lidar_pose_bridge] Waiting for Mid-360 LIO init ({parent_frame}->{child_frame})...")
                    last_log = now_wall
            except Exception as exc:
                rospy.logwarn_throttle(2.0, f"[lidar_pose_bridge] error: {exc}")
            rate.sleep()
    finally:
        bridge.close()


if __name__ == "__main__":
    main()
