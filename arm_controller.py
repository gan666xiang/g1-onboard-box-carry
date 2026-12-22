#!/usr/bin/env python3
"""Safe Unitree G1 rt/arm_sdk dual-arm + 3-DoF waist lock + Dex3-1 dual-hand controller.

Keeps lower-body balance active in factory high-level mode (FSM 500/501/801) while:
  - Properly commanding all 17 upper-body joints (arms 15..28 + WaistYaw 12 + WaistRoll 13 + WaistPitch 14)
    with mode=1 and mode_machine matching rt/lowstate (prevents waist collapse / damping in FSM 501!)
  - Enforcing per-joint smooth velocity limits (default <= 0.55 rad/s) so lifting arms never jerks the torso
  - Monitoring live IMU roll/pitch and motor state during every trajectory for immediate safe abort
"""

import math
import threading
import time
from typing import Callable, Dict, Optional, Sequence, Tuple

import numpy as np


# 15 taught joints (matches config.json arm.poses order)
ARM_JOINTS = [
    15,  # LeftShoulderPitch
    16,  # LeftShoulderRoll
    17,  # LeftShoulderYaw
    18,  # LeftElbow
    19,  # LeftWristRoll
    20,  # LeftWristPitch
    21,  # LeftWristYaw
    22,  # RightShoulderPitch
    23,  # RightShoulderRoll
    24,  # RightShoulderYaw
    25,  # RightElbow
    26,  # RightWristRoll
    27,  # RightWristPitch
    28,  # RightWristYaw
    12,  # WaistYaw
]
# Additional 2 waist joints for G1 29-DoF 3-DoF waist (FSM 501)
# MUST be stiffened in rt/arm_sdk or the upper torso loses pitch/roll torque and trips damping!
WAIST_RP_JOINTS = [
    13,  # WaistRoll
    14,  # WaistPitch
]
WEIGHT_JOINT_INDEX = 29  # G1JointIndex.kNotUsedJoint (0.0 = release arm_sdk, 1.0 = active)

# Exact Unitree Dex3-1 7-DoF limits (order: thumb_0, thumb_1, thumb_2, middle_0, middle_1, index_0, index_1)
# Note: [0.0]*7 is flat open palm for both left and right Dex3-1 hands.
DEX3_NUM_JOINTS = 7
DEX3_LIMITS = {
    "left": (
        np.array([-1.05, -0.724, 0.0, -1.57, -1.75, -1.57, -1.75], dtype=np.float64),
        np.array([1.05, 1.05, 1.75, 0.0, 0.0, 0.0, 0.0], dtype=np.float64),
    ),
    "right": (
        np.array([-1.05, -1.05, -1.75, 0.0, 0.0, 0.0, 0.0], dtype=np.float64),
        np.array([1.05, 0.742, 0.0, 1.57, 1.75, 1.57, 1.75], dtype=np.float64),
    ),
}


def cosine_blend(ratio: float) -> float:
    r = max(0.0, min(1.0, ratio))
    return 0.5 * (1.0 - math.cos(math.pi * r))


def clamp_dex3_q(side: str, q: Sequence[float]) -> np.ndarray:
    lo, hi = DEX3_LIMITS[side]
    arr = np.asarray(q, dtype=np.float64).reshape(DEX3_NUM_JOINTS)
    return np.clip(arr, lo, hi)


class G1ArmController:
    def __init__(self, cfg: dict, dry_run: bool = False):
        self.arm_cfg = cfg["arm"]
        self.dex3_cfg = cfg.get("dex3", {})
        self.dry_run = dry_run
        self.dt = float(self.arm_cfg.get("control_dt_s", 0.02))
        self.default_kp = np.asarray(self.arm_cfg["default_kp"], dtype=np.float64)
        self.clamp_kp = np.asarray(self.arm_cfg["clamp_kp"], dtype=np.float64)
        self.default_kd = np.asarray(self.arm_cfg["default_kd"], dtype=np.float64)
        self.poses = {k: np.asarray(v, dtype=np.float64) for k, v in self.arm_cfg["poses"].items()}

        # Waist Roll/Pitch lock parameters (critical for 29-DoF G1 in FSM 501; matches xr_teleoperate kp<=300 range)
        self.waist_rp_kp = np.asarray(self.arm_cfg.get("waist_rp_kp", [220.0, 220.0]), dtype=np.float64)
        self.waist_rp_kd = np.asarray(self.arm_cfg.get("waist_rp_kd", [4.0, 4.0]), dtype=np.float64)
        self.waist_pitch_comp_rad = float(self.arm_cfg.get("waist_pitch_comp_rad", -0.035))
        self.max_joint_vel_rad_s = float(self.arm_cfg.get("max_joint_vel_rad_s", 0.35))
        self.max_imu_roll_deg = float(self.arm_cfg.get("max_imu_roll_deg", 16.0))
        self.max_imu_pitch_deg = float(self.arm_cfg.get("max_imu_pitch_deg", 18.0))
        self.target_weight = float(self.arm_cfg.get("target_weight", 1.0))

        # Optional Dex3-1 hand configuration
        self.dex3_enabled = bool(self.dex3_cfg.get("enabled", False))
        self.dex3_kp = float(self.dex3_cfg.get("kp", 1.0))
        self.dex3_kd = float(self.dex3_cfg.get("kd", 0.1))
        self.dex3_poses: Dict[str, Dict[str, np.ndarray]] = {}
        for pname, pval in self.dex3_cfg.get("poses", {}).items():
            if isinstance(pval, dict) and "left" in pval and "right" in pval:
                self.dex3_poses[pname] = {
                    "left": clamp_dex3_q("left", pval["left"]),
                    "right": clamp_dex3_q("right", pval["right"]),
                }

        self._lock = threading.Lock()
        self._low_state = None
        self._last_lowstate_t = 0.0
        self._bms_state = None
        self._hand_state: Dict[str, object] = {"left": None, "right": None}
        self._last_hand_temp_check = {"left": 0.0, "right": 0.0}
        self._hand_temp_ok = {"left": True, "right": True}
        self._active = False
        self._weight = 0.0
        self._mode_machine = 5
        self._cmd_q = np.zeros(len(ARM_JOINTS), dtype=np.float64)
        self._cmd_kp = self.default_kp.copy()
        self._cmd_kd = self.default_kd.copy()
        self._waist_rp_stand = np.zeros(len(WAIST_RP_JOINTS), dtype=np.float64)
        self._waist_rp_q = np.zeros(len(WAIST_RP_JOINTS), dtype=np.float64)
        self._waist_yaw_hold = 0.0
        self._lock_waist_yaw_to_standing = bool(self.arm_cfg.get("lock_waist_yaw_to_standing", True))

        self._hand_active = {"left": False, "right": False}
        self._hand_cmd_q = {
            "left": np.zeros(DEX3_NUM_JOINTS, dtype=np.float64),
            "right": np.zeros(DEX3_NUM_JOINTS, dtype=np.float64),
        }
        self._hand_cmd_kp = {"left": 0.0, "right": 0.0}
        self._hand_cmd_kd = {"left": 0.0, "right": 0.0}

        self._pub = None
        self._sub = None
        self._bms_sub = None
        self._hand_subs: Dict[str, object] = {}
        self._hand_pubs: Dict[str, object] = {}
        self._hand_cmds: Dict[str, object] = {}
        self._thread = None
        self._thread_started = False
        self._crc = None
        self._low_cmd = None
        self._fsm_checker: Optional[Callable[[], Tuple[bool, Optional[int]]]] = None

    def set_fsm_checker(self, checker: Optional[Callable[[], Tuple[bool, Optional[int]]]]) -> None:
        """Register an optional callback returning (is_safe, fsm_id) checked during arm trajectories."""
        self._fsm_checker = checker

    def init(self) -> None:
        from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.default import (
            unitree_hg_msg_dds__HandCmd_,
            unitree_hg_msg_dds__LowCmd_,
        )
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import (
            BmsState_,
            HandCmd_,
            HandState_,
            LowCmd_,
            LowState_,
        )
        from unitree_sdk2py.utils.crc import CRC
        from unitree_sdk2py.utils.thread import RecurrentThread

        # Use 20Hz rt/lf/lowstate (identical LowState_ struct) instead of 500Hz rt/lowstate
        # so Python's GIL isn't starved and LocoClient RPC (GetFsmId / SetVelocity) never drops!
        self._sub = ChannelSubscriber("rt/lf/lowstate", LowState_)
        self._sub.Init(self._lowstate_cb, 1)

        self._bms_sub = ChannelSubscriber("rt/lf/bmsstate", BmsState_)
        self._bms_sub.Init(self._bms_cb, 1)

        # Subscribe to Dex3-1 states WITHOUT a high-rate callback (~800Hz per hand would choke Python GIL);
        # we read the latest sample on demand via Read() whenever needed.
        for side in ("left", "right"):
            sub = ChannelSubscriber(f"rt/dex3/{side}/state", HandState_)
            sub.Init()
            self._hand_subs[side] = sub

        if not self.dry_run:
            self._pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
            self._pub.Init()
            self._low_cmd = unitree_hg_msg_dds__LowCmd_()
            self._crc = CRC()

            if self.dex3_enabled:
                for side in ("left", "right"):
                    pub = ChannelPublisher(f"rt/dex3/{side}/cmd", HandCmd_)
                    pub.Init()
                    self._hand_pubs[side] = pub
                    self._hand_cmds[side] = unitree_hg_msg_dds__HandCmd_()

            self._thread = RecurrentThread(
                interval=self.dt, target=self._publish_loop, name="g1_arm_sdk_loop"
            )

    def _lowstate_cb(self, msg) -> None:
        with self._lock:
            self._low_state = msg
            self._last_lowstate_t = time.monotonic()

    def _bms_cb(self, msg) -> None:
        with self._lock:
            self._bms_state = msg

    def _hand_state_cb(self, side: str, msg) -> None:
        with self._lock:
            self._hand_state[side] = msg

    def wait_for_state(self, timeout_s: float = 5.0) -> np.ndarray:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            q = self.get_current_arm_q()
            if q is not None:
                return q
            time.sleep(0.05)
        raise TimeoutError("Timed out waiting for rt/lowstate")

    def wait_for_hand_state(self, timeout_s: float = 1.5) -> Dict[str, Optional[np.ndarray]]:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            hq = self.get_current_hand_q()
            if hq["left"] is not None and hq["right"] is not None:
                return hq
            time.sleep(0.05)
        return self.get_current_hand_q()

    def get_current_arm_q(self) -> Optional[np.ndarray]:
        with self._lock:
            if self._low_state is None:
                return None
            return np.array(
                [float(self._low_state.motor_state[j].q) for j in ARM_JOINTS], dtype=np.float64
            )

    def get_current_waist_rp_q(self) -> Optional[np.ndarray]:
        with self._lock:
            if self._low_state is None:
                return None
            return np.array(
                [float(self._low_state.motor_state[j].q) for j in WAIST_RP_JOINTS], dtype=np.float64
            )

    def get_imu_rpy_deg(self) -> Optional[Tuple[float, float, float]]:
        with self._lock:
            if self._low_state is None:
                return None
            rpy = self._low_state.imu_state.rpy
            return (math.degrees(float(rpy[0])), math.degrees(float(rpy[1])), math.degrees(float(rpy[2])))

    def get_bms_summary(self) -> Optional[Tuple[int, float]]:
        with self._lock:
            b = self._bms_state
            if b is None:
                return None
            cells = [int(v) for v in b.cell_vol if int(v) > 0]
            pack_v = sum(cells) / 1000.0 if cells else 0.0
            return int(b.soc), pack_v

    def _poll_hand_state(self, side: str, timeout_s: float = 0.02):
        """Read the latest Dex3-1 HandState sample without maintaining an 800Hz callback thread."""
        sub = self._hand_subs.get(side)
        if sub is None:
            return None
        latest = None
        try:
            # Default QoS is KeepLast(1), so one non-blocking/short Read fetches the freshest sample
            msg = sub.Read(timeout_s)
            if msg is not None:
                latest = msg
        except Exception:
            pass
        if latest is not None:
            with self._lock:
                self._hand_state[side] = latest
            return latest
        with self._lock:
            return self._hand_state[side]

    def get_current_hand_q(self) -> Dict[str, Optional[np.ndarray]]:
        out: Dict[str, Optional[np.ndarray]] = {"left": None, "right": None}
        for side in ("left", "right"):
            st = self._poll_hand_state(side, timeout_s=0.05)
            if st is not None and len(st.motor_state) >= DEX3_NUM_JOINTS:
                out[side] = np.array(
                    [float(st.motor_state[i].q) for i in range(DEX3_NUM_JOINTS)],
                    dtype=np.float64,
                )
        return out

    def check_safety(self, check_fsm_rpc: bool = False) -> Tuple[bool, str]:
        """Fast non-blocking safety check via passive rt/lowstate (IMU tilt, freshness, leg motor status).

        Set check_fsm_rpc=True ONLY at phase boundaries (before enabling arm_sdk), never inside 50Hz loops,
        to avoid synchronous LocoClient RPC timeouts stalling or false-tripping real-time arm trajectories.
        """
        with self._lock:
            st = self._low_state
            age = time.monotonic() - self._last_lowstate_t if self._last_lowstate_t > 0 else 999.0
            if st is None:
                return False, "rt/lowstate 未就绪"
            roll_deg = math.degrees(float(st.imu_state.rpy[0]))
            pitch_deg = math.degrees(float(st.imu_state.rpy[1]))
            leg_faults = [
                (i, int(st.motor_state[i].mode), int(st.motor_state[i].motorstate))
                for i in range(12)
                if int(st.motor_state[i].motorstate) != 0
            ]
        if age > 0.6:
            return False, f"rt/lowstate 数据超时 ({age:.2f}s)"
        if abs(roll_deg) > self.max_imu_roll_deg or abs(pitch_deg) > self.max_imu_pitch_deg:
            return False, f"机身倾角超限 (roll={roll_deg:+.1f}deg, pitch={pitch_deg:+.1f}deg)"
        if leg_faults:
            return False, f"腿部电机状态异常: {leg_faults}"
        if check_fsm_rpc and self._fsm_checker is not None:
            ok_fsm, fsm = self._fsm_checker()
            if not ok_fsm and fsm is not None:
                return False, f"机器人已退出运控站立状态 (FSM_ID={fsm})"
        return True, "OK"

    def _check_hand_temp_ok(self, side: str) -> bool:
        now = time.monotonic()
        if now - self._last_hand_temp_check[side] < 0.5:
            return self._hand_temp_ok[side]
        self._last_hand_temp_check[side] = now
        st = self._poll_hand_state(side, timeout_s=0.005)
        if st is None:
            return self._hand_temp_ok[side]
        ok = True
        for m in st.motor_state[:DEX3_NUM_JOINTS]:
            temps = getattr(m, "temperature", ())
            if any((not math.isfinite(float(t))) or float(t) >= 60.0 for t in temps):
                ok = False
                break
        self._hand_temp_ok[side] = ok
        return ok

    def _write_hand_cmd(self, side: str, q: np.ndarray, kp: float, kd: float) -> None:
        pub = self._hand_pubs.get(side)
        cmd = self._hand_cmds.get(side)
        if pub is None or cmd is None:
            return
        q_safe = clamp_dex3_q(side, q)
        if not self._check_hand_temp_ok(side):
            kp = 0.0
            kd = 0.0
        for j in range(DEX3_NUM_JOINTS):
            m = cmd.motor_cmd[j]
            m.mode = j | 0x90  # Position enable (0x01 << 4) + firmware timeout guard (0x01 << 7)
            m.q = float(q_safe[j])
            m.dq = 0.0
            m.tau = 0.0
            m.kp = float(kp)
            m.kd = float(kd)
        pub.Write(cmd)

    def _publish_loop(self) -> None:
        with self._lock:
            if not self._active:
                return
            weight = self._weight
            mode_machine = self._mode_machine
            q = self._cmd_q.copy()
            kp = self._cmd_kp.copy()
            kd = self._cmd_kd.copy()
            waist_rp_q = self._waist_rp_q.copy()
            hand_active = dict(self._hand_active)
            hand_q = {s: self._hand_cmd_q[s].copy() for s in ("left", "right")}
            hand_kp = dict(self._hand_cmd_kp)
            hand_kd = dict(self._hand_cmd_kd)

        self._low_cmd.mode_pr = 0
        self._low_cmd.mode_machine = int(mode_machine)
        self._low_cmd.motor_cmd[WEIGHT_JOINT_INDEX].q = float(weight)

        # Command 14 arm joints + WaistYaw (12)
        for i, j in enumerate(ARM_JOINTS):
            m = self._low_cmd.motor_cmd[j]
            m.mode = 1
            m.q = float(q[i])
            m.dq = 0.0
            m.tau = 0.0
            m.kp = float(kp[i])
            m.kd = float(kd[i])

        # Command WaistRoll (13) and WaistPitch (14) to hold standing posture stiffly!
        for k, j in enumerate(WAIST_RP_JOINTS):
            m = self._low_cmd.motor_cmd[j]
            m.mode = 1
            m.q = float(waist_rp_q[k])
            m.dq = 0.0
            m.tau = 0.0
            m.kp = float(self.waist_rp_kp[k])
            m.kd = float(self.waist_rp_kd[k])

        self._low_cmd.crc = self._crc.Crc(self._low_cmd)
        self._pub.Write(self._low_cmd)

        for side in ("left", "right"):
            if hand_active.get(side, False):
                self._write_hand_cmd(side, hand_q[side], hand_kp[side], hand_kd[side])

    def enable(self, ramp_s: Optional[float] = None, weight: Optional[float] = None) -> None:
        """Smoothly engage arm_sdk weight 0 -> target_weight while locking 3-DoF waist & holding current angles."""
        ramp = float(ramp_s if ramp_s is not None else self.arm_cfg.get("enable_ramp_s", 1.2))
        goal_w = float(weight if weight is not None else self.target_weight)
        q_now = self.wait_for_state()
        waist_rp_now = self.get_current_waist_rp_q()
        if waist_rp_now is None:
            waist_rp_now = np.zeros(len(WAIST_RP_JOINTS), dtype=np.float64)

        hand_now = self.wait_for_hand_state(timeout_s=1.0) if self.dex3_enabled else {"left": None, "right": None}
        imu = self.get_imu_rpy_deg()
        bms = self.get_bms_summary()

        with self._lock:
            mode_machine = int(self._low_state.mode_machine) if self._low_state is not None else 5

        bms_str = f"BMS={bms[0]}%({bms[1]:.1f}V)" if bms else "BMS=N/A"
        imu_str = f"IMU(r={imu[0]:+.1f},p={imu[1]:+.1f})deg" if imu else "IMU=N/A"
        print(
            f"[ARM] 准备接管 rt/arm_sdk: mode_machine={mode_machine}, weight={goal_w:.2f}, "
            f"Waist(Y,R,P)=({q_now[-1]:+.3f},{waist_rp_now[0]:+.3f},{waist_rp_now[1]:+.3f})rad, "
            f"WaistRP_kp={self.waist_rp_kp.tolist()}, kd={self.waist_rp_kd.tolist()}, "
            f"pitch_comp={self.waist_pitch_comp_rad:+.3f}rad, {imu_str}, {bms_str}"
        )

        if self.dry_run:
            print(f"[DRY-RUN ARM] enable arm_sdk over {ramp:.2f}s (current q={np.round(q_now, 2).tolist()})")
            if self.dex3_enabled:
                print(
                    f"[DRY-RUN DEX3] left={'OK' if hand_now['left'] is not None else 'NONE'}, "
                    f"right={'OK' if hand_now['right'] is not None else 'NONE'}"
                )
            return

        ok_safe, reason = self.check_safety(check_fsm_rpc=True)
        if not ok_safe:
            raise RuntimeError(f"安全拦截（拒绝启用 arm_sdk）：{reason}")

        with self._lock:
            self._mode_machine = mode_machine
            self._cmd_q = q_now.copy()
            self._waist_yaw_hold = float(q_now[-1])
            self._waist_rp_stand = waist_rp_now.copy()
            self._waist_rp_q = waist_rp_now.copy()
            self._cmd_kp = self.default_kp.copy()
            self._cmd_kd = self.default_kd.copy()
            self._weight = 0.0
            for side in ("left", "right"):
                if self.dex3_enabled and hand_now[side] is not None:
                    self._hand_cmd_q[side] = clamp_dex3_q(side, hand_now[side])
                    self._hand_cmd_kp[side] = 0.0
                    self._hand_cmd_kd[side] = self.dex3_kd
                    self._hand_active[side] = True
                else:
                    self._hand_active[side] = False
            self._active = True

        if self.dex3_enabled:
            active_sides = [s for s in ("left", "right") if self._hand_active[s]]
            if active_sides:
                print(f"[DEX3] Active hands: {active_sides} (kp={self.dex3_kp}, kd={self.dex3_kd})")
            else:
                print("[DEX3] Warning: dex3 enabled in config, but no rt/dex3/*/state received; arm-only mode.")

        if not self._thread_started:
            self._thread.Start()
            self._thread_started = True
        try:
            steps = max(1, int(ramp / self.dt))
            for k in range(1, steps + 1):
                blend = cosine_blend(k / steps)
                with self._lock:
                    self._weight = goal_w * blend
                    for side in ("left", "right"):
                        if self._hand_active[side]:
                            self._hand_cmd_kp[side] = self.dex3_kp * blend
                if k % 15 == 0:
                    ok_safe, reason = self.check_safety()
                    if not ok_safe:
                        raise RuntimeError(f"arm_sdk 接管中途触发安全保护：{reason}")
                time.sleep(self.dt)
        except Exception:
            self.release(ramp_s=0.4)
            raise

    def move_to(
        self,
        target_q: Sequence[float],
        duration_s: Optional[float] = None,
        soft_clamp: bool = False,
        stop_event: Optional[threading.Event] = None,
        target_hands: Optional[Dict[str, Sequence[float]]] = None,
        apply_waist_pitch_comp: Optional[bool] = None,
    ) -> bool:
        """Smoothly interpolate arms (and optional Dex3-1 hands) with velocity cap & IMU/FSM watchdog."""
        target = np.asarray(target_q, dtype=np.float64).copy()
        if target.shape != (len(ARM_JOINTS),):
            raise ValueError(f"Expected {len(ARM_JOINTS)} joint angles, got {target.shape}")

        # Keep WaistYaw locked to the live standing angle rather than twisting unexpectedly
        if self._lock_waist_yaw_to_standing:
            target[-1] = self._waist_yaw_hold

        req_dur = float(duration_s if duration_s is not None else self.arm_cfg.get("default_move_duration_s", 2.5))
        kp_goal = self.clamp_kp if soft_clamp else self.default_kp

        if self.dry_run:
            extra = " + dex3" if target_hands else ""
            print(f"[DRY-RUN ARM] move_to (dur={req_dur:.2f}s, soft={soft_clamp}{extra}): {np.round(target, 3).tolist()}")
            time.sleep(min(0.4, req_dur))
            return True

        with self._lock:
            start_q = self._cmd_q.copy()
            start_kp = self._cmd_kp.copy()
            start_wrp = self._waist_rp_q.copy()
            goal_wrp = self._waist_rp_stand.copy()
            if apply_waist_pitch_comp is True:
                goal_wrp[1] += self.waist_pitch_comp_rad
            elif apply_waist_pitch_comp is None:
                goal_wrp = start_wrp.copy()
            start_hq = {s: self._hand_cmd_q[s].copy() for s in ("left", "right")}
            goal_hq = {}
            for side in ("left", "right"):
                if self._hand_active[side] and target_hands and side in target_hands:
                    goal_hq[side] = clamp_dex3_q(side, target_hands[side])
                else:
                    goal_hq[side] = start_hq[side]

        # Enforce smooth velocity ceiling: cosine peak velocity is (pi/2) * delta / dur
        max_delta = float(np.max(np.abs(target - start_q)))
        min_safe_dur = (0.5 * math.pi * max_delta) / max(self.max_joint_vel_rad_s, 0.15)
        dur = max(req_dur, min_safe_dur)
        if dur > req_dur + 0.15:
            print(f"[ARM] 限速保护：最大关节转角 {max_delta:.2f}rad，时间自动放缓 {req_dur:.1f}s -> {dur:.1f}s (<= {self.max_joint_vel_rad_s:.2f}rad/s)")

        steps = max(1, int(dur / self.dt))
        for k in range(1, steps + 1):
            if stop_event and stop_event.is_set():
                return False
            if k % 10 == 0:
                ok_safe, reason = self.check_safety()
                if not ok_safe:
                    print(f"[SAFETY] 机械臂运动中途触发保护中止：{reason}")
                    return False
            alpha = cosine_blend(k / steps)
            with self._lock:
                self._cmd_q = (1.0 - alpha) * start_q + alpha * target
                self._cmd_kp = (1.0 - alpha) * start_kp + alpha * kp_goal
                self._cmd_kd = self.default_kd.copy()
                self._waist_rp_q = (1.0 - alpha) * start_wrp + alpha * goal_wrp
                for side in ("left", "right"):
                    if self._hand_active[side]:
                        self._hand_cmd_q[side] = (1.0 - alpha) * start_hq[side] + alpha * goal_hq[side]
            time.sleep(self.dt)

        imu = self.get_imu_rpy_deg()
        wrp = self.get_current_waist_rp_q()
        if imu and wrp is not None:
            print(
                f"[ARM] 到位检查: IMU(r={imu[0]:+.1f},p={imu[1]:+.1f})deg | "
                f"Waist(R={wrp[0]:+.3f},P={wrp[1]:+.3f})rad"
            )
        return True

    def move_hands_to(
        self,
        target_hands: Dict[str, Sequence[float]],
        duration_s: float = 1.2,
        stop_event: Optional[threading.Event] = None,
    ) -> bool:
        """Smoothly move ONLY Dex3-1 fingers while keeping arm joints completely stationary."""
        if not self.dex3_enabled or not target_hands:
            return True
        if self.dry_run:
            print(f"[DRY-RUN DEX3] move_hands_to (dur={duration_s:.2f}s)")
            time.sleep(min(0.3, duration_s))
            return True

        with self._lock:
            if not (self._hand_active["left"] or self._hand_active["right"]):
                return True
            start_hq = {s: self._hand_cmd_q[s].copy() for s in ("left", "right")}
            goal_hq = {}
            for side in ("left", "right"):
                if self._hand_active[side] and side in target_hands:
                    goal_hq[side] = clamp_dex3_q(side, target_hands[side])
                else:
                    goal_hq[side] = start_hq[side]

        steps = max(1, int(duration_s / self.dt))
        for k in range(1, steps + 1):
            if stop_event and stop_event.is_set():
                return False
            if k % 15 == 0:
                ok_safe, reason = self.check_safety()
                if not ok_safe:
                    print(f"[SAFETY] 灵巧手运动中途触发保护中止：{reason}")
                    return False
            alpha = cosine_blend(k / steps)
            with self._lock:
                for side in ("left", "right"):
                    if self._hand_active[side]:
                        self._hand_cmd_q[side] = (1.0 - alpha) * start_hq[side] + alpha * goal_hq[side]
            time.sleep(self.dt)
        return True

    def move_hands_to_named(
        self,
        pose_name: str,
        duration_s: float = 1.2,
        stop_event: Optional[threading.Event] = None,
    ) -> bool:
        target_hands = self.dex3_poses.get(pose_name)
        if target_hands is None:
            return True
        return self.move_hands_to(target_hands, duration_s=duration_s, stop_event=stop_event)

    def move_to_named(
        self,
        pose_name: str,
        duration_s: Optional[float] = None,
        soft_clamp: bool = False,
        stop_event: Optional[threading.Event] = None,
        move_hands: bool = True,
    ) -> bool:
        if pose_name not in self.poses:
            raise KeyError(f"Pose '{pose_name}' not found in config['arm']['poses']")
        target_hands = self.dex3_poses.get(pose_name) if (self.dex3_enabled and move_hands) else None
        # Apply backward WaistPitch compensation smoothly when arms are raised, remove it when returning to home
        apply_comp = pose_name != "home"
        return self.move_to(
            self.poses[pose_name],
            duration_s=duration_s,
            soft_clamp=soft_clamp,
            stop_event=stop_event,
            target_hands=target_hands,
            apply_waist_pitch_comp=apply_comp,
        )

    def get_wide_lift_pose(self) -> np.ndarray:
        """Build a box-clearing wide-lift waypoint from 'pre_open' so rising arms NEVER sweep/push the box."""
        base = self.poses["pre_open"].copy()
        # ARM_JOINTS order: [0:L_ShPitch, 1:L_ShRoll, 2:L_ShYaw, 3:L_Elbow, ..., 7:R_ShPitch, 8:R_ShRoll, 9:R_ShYaw, ...]
        # On G1: +LeftShoulderRoll / -RightShoulderRoll abduct outward; +LeftShoulderYaw / -RightShoulderYaw open outward.
        base[1] = max(float(base[1]), 0.28)
        base[2] = max(float(base[2]), 0.18)
        base[8] = min(float(base[8]), -0.28)
        base[9] = min(float(base[9]), -0.18)
        return base

    def clamp_and_lift_sequence(self, stop_event: Optional[threading.Event] = None) -> bool:
        """Slow, clear staged grasp: wide lift (fingers closed) -> open fingers -> pre_open -> reach -> clamp -> lift_carry."""
        print("[ARM] 1/6 宽距慢速抬起双臂到箱子两侧上方（手指保持闭合，避开正面箱子）...")
        if not self.move_to(
            self.get_wide_lift_pose(),
            duration_s=3.5,
            soft_clamp=False,
            stop_event=stop_event,
            target_hands=None,
            apply_waist_pitch_comp=True,
        ):
            return False
        time.sleep(0.6)

        print("[DEX3] 2/6 双臂抬稳后，张开 Dex3-1 手指...")
        if not self.move_hands_to_named("pre_open", duration_s=1.5, stop_event=stop_event):
            return False
        time.sleep(0.5)

        seq = [
            ("pre_open", 2.4, False, 0.5, "3/6 双臂从外侧平稳对准预备位 (pre_open)"),
            ("reach", 2.8, False, 0.6, "4/6 慢速前伸到箱子左右两侧 (reach)"),
            ("clamp", 2.6, True, 0.8, "5/6 柔和慢速向内夹紧箱子 (clamp)"),
            ("lift_carry", 3.0, True, 0.6, "6/6 夹稳后慢速抬起抱箱 (lift_carry)"),
        ]
        for name, dur, soft, hold, label in seq:
            print(f"[ARM] {label} (dur>={dur}s, soft_clamp={soft})...")
            if not self.move_to_named(name, duration_s=dur, soft_clamp=soft, stop_event=stop_event):
                return False
            time.sleep(hold)
        return True

    def release_to_home_sequence(self, stop_event: Optional[threading.Event] = None) -> bool:
        """Open arms wide -> close fingers back to 'home' FIRST -> lower arms slowly to 'home'."""
        print("[ARM] 1/3 双臂宽距张开离开箱子...")
        if not self.move_to(
            self.get_wide_lift_pose(),
            duration_s=2.6,
            soft_clamp=False,
            stop_event=stop_event,
            target_hands=self.dex3_poses.get("pre_open") if self.dex3_enabled else None,
            apply_waist_pitch_comp=True,
        ):
            return False
        time.sleep(0.4)

        print("[DEX3] 2/3 回 home 前，先将 Dex3-1 手指归位闭合...")
        if not self.move_hands_to_named("home", duration_s=1.5, stop_event=stop_event):
            return False
        time.sleep(0.4)

        print("[ARM] 3/3 手指归位后，双臂慢速回到 home...")
        if not self.move_to_named("home", duration_s=3.2, soft_clamp=False, stop_event=stop_event, move_hands=False):
            return False
        time.sleep(0.4)
        return True

    def place_and_release_sequence(self, stop_event: Optional[threading.Event] = None) -> bool:
        """Lower to 'clamp' -> release to 'pre_open' -> close fingers to 'home' -> lower arms to 'home'."""
        print("[ARM] Lowering box to 'clamp' (dur=2.4s)...")
        if not self.move_to_named("clamp", duration_s=2.4, soft_clamp=True, stop_event=stop_event):
            return False
        time.sleep(0.4)
        return self.release_to_home_sequence(stop_event=stop_event)

    def release(self, ramp_s: Optional[float] = None) -> None:
        """Smoothly ramp arm_sdk weight -> 0 and relax Dex3-1 hands cleanly."""
        ramp = float(ramp_s if ramp_s is not None else self.arm_cfg.get("release_ramp_s", 1.5))
        if self.dry_run:
            print(f"[DRY-RUN ARM] release arm_sdk + dex3 over {ramp:.2f}s")
            return

        with self._lock:
            if not self._active:
                return
            start_w = self._weight
            start_hkp = dict(self._hand_cmd_kp)
            active_hands = dict(self._hand_active)

        steps = max(1, int(ramp / self.dt))
        for k in range(1, steps + 1):
            inv_blend = 1.0 - cosine_blend(k / steps)
            with self._lock:
                self._weight = start_w * inv_blend
                for side in ("left", "right"):
                    if active_hands.get(side, False):
                        self._hand_cmd_kp[side] = start_hkp[side] * inv_blend
            time.sleep(self.dt)

        with self._lock:
            self._weight = 0.0
            for side in ("left", "right"):
                self._hand_cmd_kp[side] = 0.0
                self._hand_cmd_kd[side] = 0.0
                self._hand_active[side] = False
            self._active = False

        # Send final zero-weight arm packets and zero-gain Dex3-1 release packets
        zero_q = np.zeros(DEX3_NUM_JOINTS, dtype=np.float64)
        for _ in range(15):
            self._low_cmd.motor_cmd[WEIGHT_JOINT_INDEX].q = 0.0
            self._low_cmd.crc = self._crc.Crc(self._low_cmd)
            self._pub.Write(self._low_cmd)
            for side in ("left", "right"):
                if active_hands.get(side, False):
                    self._write_hand_cmd(side, zero_q, kp=0.0, kd=0.0)
            time.sleep(self.dt)
