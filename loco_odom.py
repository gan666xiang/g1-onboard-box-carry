#!/usr/bin/env python3
"""Unitree G1 high-level locomotion (LocoClient) + live odometry (rt/odommodestate) + FSM safety checks."""

import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import socket
import subprocess
import threading
import time
from typing import Callable, Optional, Tuple


# High-level walking/standing FSM states that support SetVelocity and rt/arm_sdk on G1
WALKABLE_FSM_IDS = (500, 501, 801)
LIDAR_UDP_PORT = 18765
LIDAR_HINT_PORT = 18766
LIDAR_FRESH_TIMEOUT_S = 0.6


def wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def clamp(val: float, limit: float) -> float:
    return max(-limit, min(limit, val))


def apply_deadband_min(val: float, tol: float, min_cmd: float, max_cmd: float) -> float:
    if abs(val) < tol:
        return 0.0
    mag = min(max_cmd, max(min_cmd, abs(val)))
    return math.copysign(mag, val)


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float
    timestamp: float
    source: str = "leg_odom"


class G1LocoOdom:
    def __init__(self, dry_run: bool = False, prefer_lidar: bool = True):
        self.dry_run = dry_run
        self.prefer_lidar = prefer_lidar
        self._lock = threading.Lock()
        self._leg_pose: Optional[Pose2D] = None
        self._lidar_pose: Optional[Pose2D] = None
        self._lidar_box: Optional[dict] = None
        self._lidar_box_ts: float = 0.0
        self._hint_sock: Optional[socket.socket] = None
        self._imu_rp_deg: Tuple[float, float] = (0.0, 0.0)
        self._client = None
        self._odom_sub = None
        self._lidar_thread: Optional[threading.Thread] = None
        self._lidar_stop = threading.Event()
        self._last_dry_print = 0.0
        self._fsm_rpc_fail_count = 0

    def init(self) -> None:
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

        self._odom_sub = ChannelSubscriber("rt/odommodestate", SportModeState_)
        self._odom_sub.Init(self._odom_cb, 1)

        if self.prefer_lidar:
            self._hint_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._lidar_stop.clear()
            self._lidar_thread = threading.Thread(target=self._lidar_udp_loop, daemon=True)
            self._lidar_thread.start()
            # Give existing bridge 0.35s to deliver a packet; if robot just rebooted, auto-start Mid-360 LIO!
            time.sleep(0.35)
            if self.get_pose_source() != "mid360_lio":
                launcher = Path(__file__).resolve().parent / "start_lidar_odom.sh"
                if launcher.is_file():
                    print("[LIDAR-LIO] 检测到 Mid-360 激光定位尚未启动（可能刚换电重启），正在自动启动...")
                    try:
                        # Temporarily stop listener so start_lidar_odom.sh's --status UDP bind doesn't compete
                        self._lidar_stop.set()
                        if self._lidar_thread is not None:
                            self._lidar_thread.join(timeout=1.0)
                        subprocess.run([str(launcher)], check=False, timeout=25)
                    except Exception as exc:
                        print(f"[LIDAR-LIO] 自动启动失败 ({exc})，将降级使用腿部里程计。")
                    finally:
                        self._lidar_stop.clear()
                        self._lidar_thread = threading.Thread(target=self._lidar_udp_loop, daemon=True)
                        self._lidar_thread.start()
                        time.sleep(0.35)

        # Always initialize LocoClient so read-only FSM queries work even in dry_run
        self._client = LocoClient()
        self._client.SetTimeout(1.0)
        self._client.Init()
        self._fsm_rpc_fail_count = 0
        # Allow CycloneDDS endpoint discovery for sport RPC request/response topics to complete
        time.sleep(0.35)

    def _lidar_udp_loop(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except Exception:
            pass
        try:
            sock.bind(("127.0.0.1", LIDAR_UDP_PORT))
            sock.settimeout(0.3)
        except Exception:
            sock.close()
            return

        try:
            while not self._lidar_stop.is_set():
                try:
                    data, _ = sock.recvfrom(4096)
                    d = json.loads(data.decode("utf-8"))
                    now_ts = time.time()
                    p = Pose2D(
                        x=float(d["x"]),
                        y=float(d["y"]),
                        yaw=float(d["yaw"]),
                        timestamp=now_ts,
                        source=str(d.get("source", "mid360_lio")),
                    )
                    b = d.get("box")
                    with self._lock:
                        self._lidar_pose = p
                        if isinstance(b, dict) and "x" in b and "y" in b:
                            self._lidar_box = b
                            self._lidar_box_ts = now_ts
                        else:
                            self._lidar_box = None
                except socket.timeout:
                    continue
                except Exception:
                    continue
        finally:
            sock.close()

    def _odom_cb(self, msg) -> None:
        pose = Pose2D(
            x=float(msg.position[0]),
            y=float(msg.position[1]),
            yaw=float(msg.imu_state.rpy[2]),
            timestamp=time.time(),
            source="leg_odom",
        )
        rp = (math.degrees(float(msg.imu_state.rpy[0])), math.degrees(float(msg.imu_state.rpy[1])))
        with self._lock:
            self._leg_pose = pose
            self._imu_rp_deg = rp

    def wait_for_odom(self, timeout_s: float = 5.0) -> Pose2D:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            p = self.get_pose()
            if p is not None:
                return p
            time.sleep(0.05)
        raise TimeoutError("Timed out waiting for localization (Mid-360 LIO or rt/odommodestate)")

    def get_pose(self) -> Optional[Pose2D]:
        now = time.time()
        with self._lock:
            if self.prefer_lidar and self._lidar_pose is not None:
                if (now - self._lidar_pose.timestamp) <= LIDAR_FRESH_TIMEOUT_S:
                    return self._lidar_pose
            return self._leg_pose

    def get_pose_source(self) -> str:
        p = self.get_pose()
        return p.source if p is not None else "none"

    def send_camera_box_hint(
        self,
        bx: float,
        by: float,
        bz: float,
        face_yaw_rad: Optional[float] = None,
        reproj_err: Optional[float] = None,
        normal_z: Optional[float] = None,
        edge_margin_px: Optional[float] = None,
    ) -> None:
        """Send latest camera-detected box (body frame) to Mid-360 bridge for seamless close-range LiDAR fusion."""
        if self._hint_sock is None:
            return
        try:
            msg = {"bx": float(bx), "by": float(by), "bz": float(bz), "ts": time.time()}
            if face_yaw_rad is not None:
                msg["face_yaw_rad"] = float(face_yaw_rad)
            if reproj_err is not None:
                msg["reproj_err"] = float(reproj_err)
            if normal_z is not None:
                msg["normal_z"] = float(normal_z)
            if edge_margin_px is not None:
                msg["edge_margin_px"] = float(edge_margin_px)
            self._hint_sock.sendto(json.dumps(msg).encode("utf-8"), ("127.0.0.1", LIDAR_HINT_PORT))
        except Exception:
            pass

    def clear_lidar_box_hint(self) -> None:
        if self._hint_sock is None:
            return
        try:
            self._hint_sock.sendto(b'{"clear":true}', ("127.0.0.1", LIDAR_HINT_PORT))
        except Exception:
            pass

    def get_lidar_box(self, max_age_s: float = 0.5) -> Optional[dict]:
        """Return latest Mid-360 close-range box estimate {'x','y','z','source','pts','last_cam_x',...} if fresh."""
        now = time.time()
        with self._lock:
            if self._lidar_box is not None and (now - self._lidar_box_ts) <= max_age_s:
                return dict(self._lidar_box)
        return None

    def get_imu_rp_deg(self) -> Tuple[float, float]:
        with self._lock:
            return self._imu_rp_deg

    def _query_int_api(self, api_id: int, retries: int = 3) -> Optional[int]:
        if self._client is None:
            return None
        for attempt in range(max(1, retries)):
            try:
                code, raw = self._client._Call(api_id, "{}")
                if code == 0:
                    data = json.loads(raw) if isinstance(raw, str) else raw
                    val = data.get("data") if isinstance(data, dict) else data
                    return int(val)
            except Exception:
                pass
            if attempt + 1 < retries:
                time.sleep(0.2)
        return None

    def get_fsm_id(self, retries: int = 3) -> Optional[int]:
        """Read current high-level FSM_ID (API 7001). E.g. 1=Damp, 4=Stand, 500/501=RegularWalk, 801=Sport."""
        return self._query_int_api(7001, retries=retries)

    def get_fsm_mode(self, retries: int = 3) -> Optional[int]:
        """Read current FSM_MODE (API 7002). 0=standing still, non-zero=actively stepping."""
        return self._query_int_api(7002, retries=retries)

    def is_walkable_fsm(self) -> Tuple[bool, Optional[int]]:
        """Check if robot is in a walkable FSM. Tolerates transient RPC hiccups (only trips on real non-walkable FSM or 3 consecutive timeouts)."""
        fsm = self.get_fsm_id(retries=1)
        if fsm is None:
            self._fsm_rpc_fail_count += 1
            if self._fsm_rpc_fail_count < 3:
                return True, None
            return False, None
        self._fsm_rpc_fail_count = 0
        return (fsm in WALKABLE_FSM_IDS), fsm

    def wait_until_settled(
        self,
        hold_s: float = 1.0,
        timeout_s: float = 6.0,
        stop_event: Optional[threading.Event] = None,
    ) -> Tuple[bool, Optional[int], Optional[int]]:
        """Stop locomotion and wait until FSM is walkable and FSM_MODE==0 continuously for hold_s."""
        self.stop()
        if self.dry_run:
            fsm = self.get_fsm_id()
            mode = self.get_fsm_mode()
            print(f"[DRY-RUN LOCO] wait_until_settled: FSM_ID={fsm}, FSM_MODE={mode}")
            return True, fsm, mode

        t0 = time.monotonic()
        still_since = None
        last_fsm = None
        last_mode = None
        while time.monotonic() - t0 < timeout_s:
            if stop_event and stop_event.is_set():
                return False, last_fsm, last_mode
            last_fsm = self.get_fsm_id(retries=2)
            last_mode = self.get_fsm_mode(retries=2)
            if last_fsm is not None and last_fsm not in WALKABLE_FSM_IDS:
                print(f"[SAFETY] 机器人当前 FSM_ID={last_fsm}（不在原厂运控站立/行走状态 {WALKABLE_FSM_IDS}）！")
                return False, last_fsm, last_mode
            if last_mode == 0:
                if still_since is None:
                    still_since = time.monotonic()
                elif time.monotonic() - still_since >= hold_s:
                    return True, last_fsm, last_mode
            elif last_mode is not None:
                still_since = None
            time.sleep(0.08)
        return False, last_fsm, last_mode

    def move(self, vx: float, vy: float, vyaw: float, duration: float = 0.35) -> int:
        if self.dry_run:
            now = time.time()
            if now - self._last_dry_print > 0.25:
                print(f"[DRY-RUN LOCO] vx={vx:+.3f}, vy={vy:+.3f}, vyaw={vyaw:+.3f}")
                self._last_dry_print = now
            return 0
        if self._client is not None:
            return int(self._client.SetVelocity(float(vx), float(vy), float(vyaw), float(duration)))
        return -1

    def stop(self) -> int:
        if self.dry_run:
            print("[DRY-RUN LOCO] STOP")
            return 0
        if self._client is not None:
            return int(self._client.SetVelocity(0.0, 0.0, 0.0, 0.2))
        return -1

    def backup_straight(
        self,
        dist_m: float = 0.35,
        speed: float = 0.15,
        timeout_s: float = 15.0,
        stop_event: Optional[threading.Event] = None,
    ) -> bool:
        """Back straight away from the table/operator by dist_m along initial heading (no sideways crab-walk)."""
        if dist_m <= 0.01:
            return True
        start = self.wait_for_odom()
        if self.dry_run:
            print(f"[DRY-RUN LOCO] backup_straight {dist_m:.2f}m from ({start.x:.3f},{start.y:.3f})")
            return True

        ok_fsm, fsm = self.is_walkable_fsm()
        if not ok_fsm:
            print(f"[SAFETY] 拒绝后退：当前 FSM_ID={fsm}")
            return False

        c0, s0 = math.cos(start.yaw), math.sin(start.yaw)
        t0 = time.monotonic()
        last_log = 0.0
        last_fsm_check = 0.0
        vx_cmd = -max(0.13, min(0.18, abs(speed)))

        try:
            while time.monotonic() - t0 < timeout_s:
                now = time.monotonic()
                if stop_event and stop_event.is_set():
                    return False
                if now - last_fsm_check > 0.6:
                    ok_fsm, fsm = self.is_walkable_fsm()
                    if not ok_fsm:
                        print(f"[SAFETY] 后退中途 FSM 变为 {fsm}，立即中止！")
                        return False
                    last_fsm_check = now

                p = self.get_pose()
                if p is None:
                    time.sleep(0.05)
                    continue

                # Longitudinal distance moved backward along initial heading
                dx = p.x - start.x
                dy = p.y - start.y
                backed = -(c0 * dx + s0 * dy)
                eyaw = wrap_angle(start.yaw - p.yaw)

                if backed >= dist_m - 0.03:
                    self.stop()
                    print(f"[BACKUP-DONE] 已直线后退 {backed:.2f}m（目标 {dist_m:.2f}m），准备转身回原位！")
                    time.sleep(0.4)
                    return True

                # Pure straight backward + tiny heading hold only if yaw drifts > 8 deg
                vyaw = 0.0 if abs(eyaw) < math.radians(8.0) else apply_deadband_min(0.6 * eyaw, 0.0, 0.18, 0.22)
                rc = self.move(vx_cmd, 0.0, vyaw, duration=0.30)
                if now - last_log > 0.40:
                    print(f"[BACKUP] 已后退 {backed:.2f}/{dist_m:.2f}m | eyaw={math.degrees(eyaw):+.1f}deg | cmd=({vx_cmd:+.2f},+0.00,{vyaw:+.2f}) rc={rc}")
                    last_log = now
                time.sleep(0.08)

            self.stop()
            return False
        finally:
            self.stop()

    def walk_relative(
        self,
        dx_body: float,
        dy_body: float = 0.0,
        dyaw: float = 0.0,
        max_vx: float = 0.16,
        max_vy: float = 0.10,
        max_vyaw: float = 0.22,
        pos_tol: float = 0.04,
        yaw_tol_deg: float = 5.0,
        timeout_s: float = 25.0,
        stop_event: Optional[threading.Event] = None,
    ) -> bool:
        """Walk by (dx_body, dy_body, dyaw) relative to current odom pose without 180-deg turning."""
        start = self.wait_for_odom()
        c, s = math.cos(start.yaw), math.sin(start.yaw)
        gx = start.x + c * dx_body - s * dy_body
        gy = start.y + s * dx_body + c * dy_body
        gyaw = wrap_angle(start.yaw + dyaw)
        return self.walk_to_pose(
            gx,
            gy,
            gyaw,
            mode="direct_back",
            max_vx=max_vx,
            max_vy=max_vy,
            max_vyaw=max_vyaw,
            pos_tol=pos_tol,
            yaw_tol_deg=yaw_tol_deg,
            timeout_s=timeout_s,
            stop_event=stop_event,
        )

    def walk_to_pose(
        self,
        goal_x: float,
        goal_y: float,
        goal_yaw: float,
        turn_first: bool = True,
        mode: Optional[str] = None,
        kp_vx: float = 0.50,
        kp_vy: float = 0.45,
        kp_vyaw: float = 0.65,
        max_vx: float = 0.16,
        max_vy: float = 0.10,
        max_vyaw: float = 0.22,
        pos_tol: float = 0.10,
        yaw_tol_deg: float = 5.0,
        timeout_s: float = 55.0,
        stop_event: Optional[threading.Event] = None,
        log_csv_path: Optional[Path] = None,
        extra_telemetry_fn: Optional[Callable[[], Tuple[float, float]]] = None,
    ) -> bool:
        """Closed-loop 2D navigation in odom frame to (goal_x, goal_y, goal_yaw).

        Modes:
          - 'direct_back': Walk directly in body frame (keeping yaw ~= goal_yaw, NO 180-deg spins!).
            Much steadier for carrying a box back 0.5~2.0m and preserves original heading cleanly.
          - 'turn_and_walk': Hysteresis-guarded pure turn -> pure straight walk -> stop -> pure yaw align.
            Never mixes fast vyaw + vy simultaneously.
          - 'smart_back': Automatically picks 'direct_back' when goal is roughly behind/nearby and heading
            diff is modest (<= 55deg, dist <= 2.2m), else falls back to decoupled 'turn_and_walk'.
        """
        yaw_tol = math.radians(yaw_tol_deg)
        p0 = self.wait_for_odom()
        eff_mode = mode if mode is not None else ("turn_and_walk" if turn_first else "direct_back")

        if eff_mode == "smart_back":
            ex0_w = goal_x - p0.x
            ey0_w = goal_y - p0.y
            d0 = math.hypot(ex0_w, ey0_w)
            dyaw0 = abs(wrap_angle(goal_yaw - p0.yaw))
            c0, s0 = math.cos(p0.yaw), math.sin(p0.yaw)
            ex0_b = c0 * ex0_w + s0 * ey0_w
            ey0_b = -s0 * ex0_w + c0 * ey0_w
            # Prefer no-turn direct backward walk up to 4.0m whenever origin is roughly behind/nearby
            # (eliminates 180-deg spin arc drift which shifts position by 50+ cm when carrying arms!)
            if d0 <= 4.0 and dyaw0 <= math.radians(55.0) and (d0 < 0.40 or abs(ey0_b) <= max(0.55, 0.80 * abs(ex0_b))):
                eff_mode = "direct_back"
                print(f"[NAV] 自动选择「直退回原位（不掉头）」模式 (dist={d0:.2f}m, body_err=({ex0_b:+.2f},{ey0_b:+.2f})m)")
            else:
                eff_mode = "turn_and_walk"
                print(f"[NAV] 自动选择「慢速解耦转向+直行+转后二次纠偏」模式 (dist={d0:.2f}m, dyaw={math.degrees(dyaw0):.1f}deg)")

        if self.dry_run:
            print(
                f"[DRY-RUN LOCO] walk_to_pose(mode={eff_mode}) from ({p0.x:.3f},{p0.y:.3f},{math.degrees(p0.yaw):.1f}deg) "
                f"-> ({goal_x:.3f},{goal_y:.3f},{math.degrees(goal_yaw):.1f}deg)"
            )
            return True

        ok_fsm, fsm = self.is_walkable_fsm()
        if not ok_fsm:
            print(f"[SAFETY] 拒绝行走：当前 FSM_ID={fsm}，请先通过遥控器进入原厂运控模式（如 R1+Y）。")
            return False

        csv_f = None
        csv_w = None
        if log_csv_path is not None:
            csv_f = open(str(log_csv_path), "w", newline="", encoding="utf-8")
            csv_w = csv.writer(csv_f)
            csv_w.writerow(
                ["t_s", "phase", "x", "y", "yaw_deg", "dist_m", "ex_b", "ey_b", "eyaw_deg",
                 "imu_roll_deg", "imu_pitch_deg", "waist_r_rad", "waist_p_rad", "vx", "vy", "vyaw", "rc"]
            )

        t_start = time.monotonic()
        last_log = 0.0
        last_fsm_check = 0.0

        def _record(phase_tag: str, p: Pose2D, dist: float, ex_b: float, ey_b: float, eyaw: float, vx: float, vy: float, vyaw: float, rc: int) -> None:
            if csv_w is None:
                return
            imu_r, imu_p = self.get_imu_rp_deg()
            wr, wp = extra_telemetry_fn() if extra_telemetry_fn is not None else (0.0, 0.0)
            csv_w.writerow([
                f"{time.monotonic() - t_start:.3f}", phase_tag,
                f"{p.x:.4f}", f"{p.y:.4f}", f"{math.degrees(p.yaw):.2f}",
                f"{dist:.4f}", f"{ex_b:.4f}", f"{ey_b:.4f}", f"{math.degrees(eyaw):.2f}",
                f"{imu_r:.2f}", f"{imu_p:.2f}", f"{wr:.4f}", f"{wp:.4f}",
                f"{vx:.3f}", f"{vy:.3f}", f"{vyaw:.3f}", rc,
            ])

        try:
            # ---------------- Phase A: Coarse/direct approach to (goal_x, goal_y) ----------------
            # For turn_and_walk, stop Phase A at 0.22m because the subsequent 180-deg yaw spin will drift ~0.4m anyway;
            # Phase C (post-yaw direct closure) will then close position accurately down to <= pos_tol without spinning!
            phase_a_tol = pos_tol if eff_mode == "direct_back" else max(pos_tol, 0.22)
            pos_budget_s = timeout_s
            t_phase_a = time.monotonic()
            turning_state = False  # Hysteresis latch for turn_and_walk
            pos_hits = 0
            # Pure single-axis minimums above G1 FSM 501 stepping deadzone (pure vy=0.10 stalls when carrying!)
            min_vx, min_vy, min_vyaw = 0.13, 0.15, 0.18

            while time.monotonic() - t_phase_a < pos_budget_s:
                now = time.monotonic()
                if stop_event and stop_event.is_set():
                    return False
                if now - last_fsm_check > 0.6:
                    ok_fsm, fsm = self.is_walkable_fsm()
                    if not ok_fsm:
                        print(f"[SAFETY] 行走中途检测到 FSM 变为 {fsm}，立即中止导航！")
                        return False
                    last_fsm_check = now

                p = self.get_pose()
                if p is None:
                    time.sleep(0.05)
                    continue

                ex_w = goal_x - p.x
                ey_w = goal_y - p.y
                dist = math.hypot(ex_w, ey_w)
                c, s = math.cos(p.yaw), math.sin(p.yaw)
                ex_b = c * ex_w + s * ey_w
                ey_b = -s * ex_w + c * ey_w
                eyaw = wrap_angle(goal_yaw - p.yaw)

                if dist <= phase_a_tol:
                    pos_hits += 1
                    self.stop()
                    if pos_hits >= 3:
                        time.sleep(0.5)
                        break
                    time.sleep(0.08)
                    continue
                pos_hits = 0

                vx, vy, vyaw = 0.0, 0.0, 0.0
                if eff_mode == "direct_back":
                    # Decoupled direct return: keep heading aligned to goal_yaw; NEVER spin 180 deg!
                    if abs(eyaw) > math.radians(15.0):
                        vyaw = apply_deadband_min(kp_vyaw * eyaw, 0.0, min_vyaw, max_vyaw)
                        phase_tag = "BACK-ALIGN"
                    elif abs(ex_b) >= 0.07:
                        vx = apply_deadband_min(kp_vx * ex_b, 0.0, min_vx, max_vx)
                        vyaw = 0.0 if abs(eyaw) < math.radians(5.0) else clamp(0.55 * kp_vyaw * eyaw, 0.18)
                        vy = 0.0 if abs(ey_b) < 0.12 else apply_deadband_min(kp_vy * ey_b, 0.0, min_vy, max_vy)
                        phase_tag = "BACK-WALK"
                    else:
                        vy = 0.0 if abs(ey_b) <= 0.04 else apply_deadband_min(kp_vy * ey_b, 0.0, min_vy, max_vy)
                        phase_tag = "BACK-TRIM"
                else:
                    # Decoupled turn_and_walk with hysteresis (no stop-start chatter, no 3-axis coupling!)
                    if dist > 0.25:
                        bearing = math.atan2(ey_w, ex_w)
                        err_heading = wrap_angle(bearing - p.yaw)
                        if turning_state:
                            if abs(err_heading) < math.radians(10.0):
                                turning_state = False
                        else:
                            if abs(err_heading) > math.radians(24.0):
                                turning_state = True

                        if turning_state:
                            vyaw = apply_deadband_min(kp_vyaw * err_heading, 0.0, min_vyaw, max_vyaw)
                            phase_tag = "TURN"
                        else:
                            vx = apply_deadband_min(kp_vx * dist, 0.0, min_vx, max_vx)
                            vyaw = 0.0 if abs(err_heading) < math.radians(5.0) else clamp(0.6 * kp_vyaw * err_heading, 0.18)
                            phase_tag = "WALK"
                    else:
                        vx = 0.0 if abs(ex_b) <= 0.04 else apply_deadband_min(kp_vx * ex_b, 0.0, min_vx, max_vx)
                        vy = 0.0 if abs(ey_b) <= 0.05 else apply_deadband_min(kp_vy * ey_b, 0.0, min_vy, max(max_vy, min_vy))
                        phase_tag = "FINE-POS"

                rc = self.move(vx, vy, vyaw, duration=0.30)
                _record(phase_tag, p, dist, ex_b, ey_b, eyaw, vx, vy, vyaw, rc)
                if now - last_log > 0.40:
                    imu_r, imu_p = self.get_imu_rp_deg()
                    print(
                        f"[NAV-{phase_tag}] dist={dist:.3f}m body_err=({ex_b:+.2f},{ey_b:+.2f})m | "
                        f"yaw={math.degrees(p.yaw):+.1f}->{math.degrees(goal_yaw):+.1f}deg | "
                        f"IMU=({imu_r:+.1f},{imu_p:+.1f})deg | cmd=({vx:+.2f},{vy:+.2f},{vyaw:+.2f}) rc={rc}"
                    )
                    last_log = now
                time.sleep(0.08)

            # ---------------- Phase B + C: Align yaw, THEN close any spin-induced position drift! ----------------
            # Repeats up to 2 refine passes so BOTH dist <= pos_tol AND |eyaw| <= yaw_tol hold simultaneously.
            for refine_pass in range(2):
                # Phase B: Final yaw alignment
                yaw_budget_s = 25.0
                t_phase_b = time.monotonic()
                yaw_settled_since = None

                while time.monotonic() - t_phase_b < yaw_budget_s:
                    now = time.monotonic()
                    if stop_event and stop_event.is_set():
                        return False
                    if now - last_fsm_check > 0.6:
                        ok_fsm, fsm = self.is_walkable_fsm()
                        if not ok_fsm:
                            print(f"[SAFETY] 对准朝向中途检测到 FSM 变为 {fsm}，立即中止导航！")
                            return False
                        last_fsm_check = now

                    p = self.get_pose()
                    if p is None:
                        time.sleep(0.05)
                        continue

                    ex_w = goal_x - p.x
                    ey_w = goal_y - p.y
                    dist = math.hypot(ex_w, ey_w)
                    c, s = math.cos(p.yaw), math.sin(p.yaw)
                    ex_b = c * ex_w + s * ey_w
                    ey_b = -s * ex_w + c * ey_w
                    eyaw = wrap_angle(goal_yaw - p.yaw)

                    if abs(eyaw) <= yaw_tol:
                        self.stop()
                        _record("YAW-HOLD", p, dist, ex_b, ey_b, eyaw, 0.0, 0.0, 0.0, 0)
                        if yaw_settled_since is None:
                            yaw_settled_since = now
                        elif now - yaw_settled_since >= 0.5:
                            break
                        time.sleep(0.08)
                        continue

                    yaw_settled_since = None
                    turn_cap = min(max_vyaw, 0.18) if abs(eyaw) < math.radians(25.0) else max_vyaw
                    vyaw = apply_deadband_min(kp_vyaw * eyaw, 0.0, min_vyaw, turn_cap)
                    rc = self.move(0.0, 0.0, vyaw, duration=0.22)
                    _record("YAW", p, dist, ex_b, ey_b, eyaw, 0.0, 0.0, vyaw, rc)
                    if now - last_log > 0.40:
                        imu_r, imu_p = self.get_imu_rp_deg()
                        print(
                            f"[NAV-YAW] eyaw={math.degrees(eyaw):+.1f}deg dist={dist:.3f}m | "
                            f"IMU=({imu_r:+.1f},{imu_p:+.1f})deg | cmd=(+0.00,+0.00,{vyaw:+.2f}) rc={rc}"
                        )
                        last_log = now
                    time.sleep(0.08)

                # Check if BOTH position and heading are now within tolerance!
                p = self.get_pose()
                if p is not None:
                    dist_now = math.hypot(goal_x - p.x, goal_y - p.y)
                    eyaw_now = wrap_angle(goal_yaw - p.yaw)
                    if dist_now <= pos_tol and abs(eyaw_now) <= yaw_tol:
                        print(
                            f"[NAV-DONE] 已稳停在目标位姿: pos=({p.x:+.3f},{p.y:+.3f})m "
                            f"yaw={math.degrees(p.yaw):+.1f}deg (误差 dist={dist_now:.3f}m, "
                            f"dyaw={math.degrees(eyaw_now):+.1f}deg)"
                        )
                        return True
                    print(
                        f"[NAV-CLOSURE] 转身完成但位置偏移 dist={dist_now:.3f}m > {pos_tol:.2f}m，"
                        f"保持当前朝向直接平移纠偏回原位 (第 {refine_pass+1} 轮)..."
                    )

                # Phase C: Post-yaw direct position closure (NO big spins! Keeps yaw ~= goal_yaw)
                t_phase_c = time.monotonic()
                close_settled_since = None
                # Hysteresis on CLOSE-HOLD so +-3.5cm stopping head sway never aborts stopping!
                hold_exit_tol = pos_tol + 0.045
                while time.monotonic() - t_phase_c < 25.0:
                    now = time.monotonic()
                    if stop_event and stop_event.is_set():
                        return False
                    if now - last_fsm_check > 0.6:
                        ok_fsm, fsm = self.is_walkable_fsm()
                        if not ok_fsm:
                            print(f"[SAFETY] 终段纠偏中途检测到 FSM 变为 {fsm}，立即中止导航！")
                            return False
                        last_fsm_check = now

                    p = self.get_pose()
                    if p is None:
                        time.sleep(0.05)
                        continue

                    ex_w = goal_x - p.x
                    ey_w = goal_y - p.y
                    dist = math.hypot(ex_w, ey_w)
                    c, s = math.cos(p.yaw), math.sin(p.yaw)
                    ex_b = c * ex_w + s * ey_w
                    ey_b = -s * ex_w + c * ey_w
                    eyaw = wrap_angle(goal_yaw - p.yaw)

                    in_hold = (dist <= pos_tol) if close_settled_since is None else (dist <= hold_exit_tol)
                    if in_hold:
                        self.stop()
                        _record("CLOSE-HOLD", p, dist, ex_b, ey_b, eyaw, 0.0, 0.0, 0.0, 0)
                        if close_settled_since is None:
                            close_settled_since = now
                        elif now - close_settled_since >= 0.5:
                            break
                        time.sleep(0.08)
                        continue
                    close_settled_since = None

                    vx, vy, vyaw = 0.0, 0.0, 0.0
                    # If yaw drifted > 11deg, straighten heading alone first (never stack vy + vyaw while carrying!)
                    if abs(eyaw) > math.radians(11.0):
                        vyaw = apply_deadband_min(0.65 * kp_vyaw * eyaw, 0.0, min_vyaw, 0.20)
                    else:
                        # Proportional diagonal vector closure so ex_b and ey_b converge simultaneously
                        # without leaving a pure-sideways tail at the end!
                        v_mag = max(0.15, min(0.18, 0.55 * dist))
                        ux = ex_b / max(dist, 1e-6)
                        uy = ey_b / max(dist, 1e-6)
                        vx = clamp(v_mag * ux, min(max_vx, 0.15))
                        vy = clamp(v_mag * uy, min(max_vy, 0.16))
                        # Ensure longitudinal/lateral floors when mostly along one axis
                        if abs(ey_b) < 0.05:
                            vy = 0.0
                            vx = apply_deadband_min(kp_vx * ex_b, 0.0, min_vx, min(max_vx, 0.15))
                        elif abs(vy) >= 0.07 and abs(vx) < 0.08:
                            # Anti-trip foot-clearance guard: pure zero-vx sideways crab-walking while holding a box
                            # with stiff WaistRoll makes G1's trailing right foot scuff/trip and trigger a 18cm recovery lurch!
                            # Mixing a >= 0.08 m/s fore-aft stride keeps left/right feet cleanly separated fore-aft.
                            vx = math.copysign(0.08, ex_b if abs(ex_b) > 0.015 else -1.0)
                            vy = math.copysign(max(0.13, min(abs(vy), 0.14)), ey_b)

                    rc = self.move(vx, vy, vyaw, duration=0.25)
                    _record("CLOSURE", p, dist, ex_b, ey_b, eyaw, vx, vy, vyaw, rc)
                    if now - last_log > 0.40:
                        imu_r, imu_p = self.get_imu_rp_deg()
                        print(
                            f"[NAV-CLOSURE] dist={dist:.3f}m body_err=({ex_b:+.2f},{ey_b:+.2f})m | "
                            f"eyaw={math.degrees(eyaw):+.1f}deg | IMU=({imu_r:+.1f},{imu_p:+.1f})deg | "
                            f"cmd=({vx:+.2f},{vy:+.2f},{vyaw:+.2f}) rc={rc}"
                        )
                        last_log = now
                    time.sleep(0.08)

                # Re-check after closure; allow small post-stop head sway margin so it doesn't loop unnecessarily
                p = self.get_pose()
                if p is not None:
                    dist_now = math.hypot(goal_x - p.x, goal_y - p.y)
                    eyaw_now = wrap_angle(goal_yaw - p.yaw)
                    if dist_now <= (pos_tol + 0.03) and abs(eyaw_now) <= max(yaw_tol, math.radians(7.0)):
                        print(
                            f"[NAV-DONE] 已稳停在目标位姿: pos=({p.x:+.3f},{p.y:+.3f})m "
                            f"yaw={math.degrees(p.yaw):+.1f}deg (误差 dist={dist_now:.3f}m, "
                            f"dyaw={math.degrees(eyaw_now):+.1f}deg)"
                        )
                        return True

            p = self.get_pose()
            if p is not None:
                dist_now = math.hypot(goal_x - p.x, goal_y - p.y)
                eyaw_now = wrap_angle(goal_yaw - p.yaw)
                print(
                    f"[NAV-END] 导航结束: pos=({p.x:+.3f},{p.y:+.3f})m yaw={math.degrees(p.yaw):+.1f}deg "
                    f"(误差 dist={dist_now:.3f}m, dyaw={math.degrees(eyaw_now):+.1f}deg)"
                )
            self.stop()
            return False
        finally:
            self.stop()
            if csv_f is not None:
                csv_f.close()
