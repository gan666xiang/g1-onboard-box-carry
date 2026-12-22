#!/usr/bin/env python3
"""Full-automatic end-to-end box carrying for Unitree G1 in Factory High-Level Mode (FSM 501).

Zero manual Enter prompts from start to finish:
  1. Record origin pose (x0, y0, yaw0) via Mid-360 FAST-LIO2 (auto-starts if needed) & check FSM 501.
  2. Camera (ZED 2i) + Raw Mid-360 3D LiDAR fusion approach & front-face alignment -> stop at 0.30m.
  3. Confirm double-support standing settled (FSM_MODE == 0) + brief safety countdown -> 6-stage grasp & lift.
  4. Straight backup 0.35m away from table -> forward turn_and_walk + Phase C closure back to origin.
  5. Brief countdown at origin (default 5s so operator can catch box, or --place onto a table) ->
     wide open -> close Dex3-1 fingers -> slow lower to home -> smooth release of arm_sdk & Dex3-1.

Press Ctrl+C at ANY time for immediate safe stop and smooth arm release.
"""

import argparse
import importlib.util
import json
import math
from pathlib import Path
import signal
import threading
import time

from arm_controller import G1ArmController
from loco_odom import G1LocoOdom, WALKABLE_FSM_IDS
from vision import ZedArucoDetector


def _load_follow_fn():
    mod_path = Path(__file__).resolve().parent / "6_follow_and_carry.py"
    spec = importlib.util.spec_from_file_location("_g1_follow_carry_mod", str(mod_path))
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Cannot load {mod_path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.dynamic_follow_until_locked


def countdown_sleep(seconds: float, label: str, stop_event: threading.Event) -> bool:
    """Interruptible countdown with clear 1-second console ticks. Returns False if interrupted."""
    if seconds <= 0.0:
        return not stop_event.is_set()
    print(f"{label} ({seconds:.1f}s，随时按 Ctrl+C 安全中止)...", flush=True)
    rem = float(seconds)
    while rem > 0.0:
        if stop_event.is_set():
            return False
        if rem >= 1.0:
            print(f"  倒计时: {int(math.ceil(rem))}s...", flush=True)
            step = 1.0
        else:
            step = rem
        t_end = time.monotonic() + step
        while time.monotonic() < t_end:
            if stop_event.is_set():
                return False
            time.sleep(0.05)
        rem -= step
    return not stop_event.is_set()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config.json")
    parser.add_argument("--interface", type=str, default=None, help="DDS interface (default from config.json)")
    parser.add_argument("--dist", type=float, default=0.30, help="Target lock distance X in meters (default: 0.30m)")
    parser.add_argument("--hold-s", type=float, default=1.2, help="Seconds box must stay locked at 0.30m (default: 1.2s)")
    parser.add_argument("--grasp-delay", type=float, default=1.5, help="Auto-countdown before starting grasp (default: 1.5s)")
    parser.add_argument("--backup", type=float, default=0.35, help="Straight backup distance after lift (default: 0.35m)")
    parser.add_argument(
        "--release-wait",
        type=float,
        default=5.0,
        help="Seconds to count down at origin before auto-releasing arms (default: 5.0s, 0 for immediate)",
    )
    parser.add_argument(
        "--place",
        action="store_true",
        help="Lower box to 'clamp' height before opening arms at origin (use if there is a table at origin)",
    )
    parser.add_argument(
        "--hold-at-end",
        action="store_true",
        help="Keep holding the box at origin until Ctrl+C instead of auto-releasing",
    )
    parser.add_argument("--no-return", action="store_true", help="Stop after lifting box (do not return to origin)")
    parser.add_argument("--max-vx", type=float, default=0.28)
    parser.add_argument("--max-vx-back", type=float, default=0.18)
    parser.add_argument("--max-vy", type=float, default=0.15)
    parser.add_argument("--max-vyaw", type=float, default=0.45)
    parser.add_argument("--dry-run", action="store_true", help="Live sensors, print commands only, ZERO robot motion")
    args = parser.parse_args()

    if not (0.22 <= args.dist <= 1.50):
        raise SystemExit("--dist must be between 0.22m and 1.50m.")

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    if not args.dry_run and not cfg["arm"].get("poses_calibrated", False):
        raise SystemExit("安全拦截：arm.poses_calibrated 为 false，请先用 2_teach_arm_poses.py 示教录点！")

    dynamic_follow_until_locked = _load_follow_fn()

    iface = args.interface or cfg.get("network_interface", "eth0")
    stop_event = threading.Event()

    def _sig_handler(_signum, _frame):
        print("\n[SIGINT] 收到停止信号，立即安全停车并平滑释放控制...")
        stop_event.set()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(0, iface)

    detector = ZedArucoDetector(cfg, mode="aruco")
    loco = G1LocoOdom(dry_run=args.dry_run)
    arm = G1ArmController(cfg, dry_run=args.dry_run)

    print(
        f"=== 全自动搬箱流程启动 (interface={iface}, dist={args.dist:.2f}m, "
        f"backup={args.backup:.2f}m, release_wait={args.release_wait:.1f}s, dry_run={args.dry_run}) ==="
    )
    print("提示：全程无需按 Enter，随时按 Ctrl+C 立即安全停机并释放控制。")

    detector.open()
    loco.init()
    arm.init()
    arm.set_fsm_checker(loco.is_walkable_fsm)

    start_pose = loco.wait_for_odom(timeout_s=5.0)
    arm.wait_for_state(timeout_s=5.0)
    time.sleep(0.2)

    fsm = loco.get_fsm_id()
    fsm_mode = loco.get_fsm_mode()
    bms = arm.get_bms_summary()
    if start_pose.source == "mid360_lio":
        print("[定位源] Mid-360 激光雷达 FAST-LIO2（厘米级无漂移定位 + 原始点云近距接管）")
    else:
        print("[定位源] 警告：未检测到 Mid-360 激光定位，已降级为原厂腿部里程计。")

    print(
        f"=== [阶段 1] 已锁定原位起点: x={start_pose.x:+.3f}m, y={start_pose.y:+.3f}m, "
        f"yaw={math.degrees(start_pose.yaw):+.1f}deg | FSM_ID={fsm}, MODE={fsm_mode} | "
        f"BMS={f'{bms[0]}%({bms[1]:.1f}V)' if bms else 'N/A'} ==="
    )
    if bms and bms[0] <= 20:
        print(f"[WARN] 当前电量仅 {bms[0]}% ({bms[1]:.1f}V)，建议尽快充电！")

    if not args.dry_run and fsm not in WALKABLE_FSM_IDS:
        detector.close()
        raise SystemExit(
            f"安全拦截：当前 FSM_ID={fsm}，不在原厂运控站立/行走状态 {WALKABLE_FSM_IDS}！\n"
            "请先用遥控器切回原厂运控模式（如 R1+Y）后再运行。"
        )

    arm_engaged = False
    try:
        # Stage 2: Camera + Raw Mid-360 LiDAR fusion tracking & front-face alignment
        ok = dynamic_follow_until_locked(
            detector=detector,
            loco=loco,
            target_dist=args.dist,
            hold_s=args.hold_s,
            max_vx=args.max_vx,
            max_vx_back=args.max_vx_back,
            max_vy=args.max_vy,
            max_vyaw=args.max_vyaw,
            stop_event=stop_event,
            debug_img=Path("/tmp/g1_auto_carry_debug.jpg"),
        )
        if not ok or stop_event.is_set():
            return

        # Verify legs completely finished stepping (FSM_MODE == 0) before lifting arms
        settled, cur_fsm, cur_mode = loco.wait_until_settled(hold_s=1.0, timeout_s=6.0, stop_event=stop_event)
        if not settled:
            print(f"[ERROR] 无法确认双腿稳停 (FSM_ID={cur_fsm}, MODE={cur_mode})，安全中止夹取！")
            return

        imu = arm.get_imu_rpy_deg()
        imu_str = f"IMU(r={imu[0]:+.1f}°, p={imu[1]:+.1f}°)" if imu else ""
        if not args.dry_run:
            if not countdown_sleep(
                args.grasp_delay,
                f"\n[AUTO] 已对正箱子稳停 (FSM={cur_fsm}, MODE={cur_mode}, {imu_str})，即将自动开始夹取",
                stop_event,
            ):
                return

        # Stage 3: 6-stage wide-lift-first grasp & lift
        print("\n=== [阶段 3] 自动执行双臂与 Dex3-1 夹取并抱起箱子 ===")
        arm.enable()
        arm_engaged = True
        if not arm.clamp_and_lift_sequence(stop_event=stop_event):
            print("[ERROR] 夹箱/抬起被中断！")
            return

        # Brief settle check after lifting box before walking
        if not args.dry_run:
            if not countdown_sleep(1.0, "[AUTO] 已稳稳抱起箱子，检查姿态后即将自动后退并回原位", stop_event):
                return
            ok_safe, reason = arm.check_safety()
            if not ok_safe:
                print(f"[SAFETY] 抱起后安全检查未通过 ({reason})，中止行走！")
                return

        # Stage 4: Straight backup + Forward return to origin
        if not args.no_return:
            if args.backup > 0.01:
                print(f"\n=== [阶段 4a] 自动直线后退 {args.backup:.2f}m（远离桌面） ===")
                if not loco.backup_straight(dist_m=args.backup, speed=0.15, timeout_s=15.0, stop_event=stop_event):
                    if stop_event.is_set():
                        return
                    print("[WARN] 直线后退未完全达到目标距离，继续进入阶段 4b 回到原位...")

            print("\n=== [阶段 4b] 自动抱着箱子掉头正走回原位 ===")
            ret_cfg = cfg["return_home"]
            nav_mode = ret_cfg.get("mode", "turn_and_walk")
            ok = loco.walk_to_pose(
                goal_x=start_pose.x,
                goal_y=start_pose.y,
                goal_yaw=start_pose.yaw,
                mode=nav_mode,
                kp_vx=float(ret_cfg["kp_vx"]),
                kp_vy=float(ret_cfg["kp_vy"]),
                kp_vyaw=float(ret_cfg["kp_vyaw"]),
                max_vx=float(ret_cfg["max_vx"]),
                max_vy=float(ret_cfg["max_vy"]),
                max_vyaw=float(ret_cfg["max_vyaw"]),
                pos_tol=float(ret_cfg["pos_tol_m"]),
                yaw_tol_deg=float(ret_cfg["yaw_tol_deg"]),
                timeout_s=float(ret_cfg["timeout_s"]),
                stop_event=stop_event,
                log_csv_path=Path("/tmp/g1_return_log.csv"),
                extra_telemetry_fn=lambda: tuple(arm.get_current_waist_rp_q().tolist())
                if arm.get_current_waist_rp_q() is not None
                else (0.0, 0.0),
            )
            if ok:
                print("[DONE] 已成功抱着箱子回到原位！")
            else:
                print("[WARN] 返回原位未在超时内达到精度阈值，已停车保持抱箱。")

        if stop_event.is_set():
            return

        # Stage 5: Automatic end-of-mission release (or hold if --hold-at-end)
        if args.hold_at_end:
            print("\n[HOLD] 已保持抱箱待命状态（--hold-at-end），请随时按 Ctrl+C 结束并释放双臂...")
            while not stop_event.is_set():
                time.sleep(0.1)
        elif args.place:
            print("\n=== [阶段 5] 自动放下箱子、手指归位并收回双臂到 home ===")
            if not args.dry_run:
                if not countdown_sleep(1.5, "[AUTO-PLACE] 即将自动将箱子放落并张开双臂", stop_event):
                    return
            arm.place_and_release_sequence(stop_event=stop_event)
            print("[ALL DONE] 全自动搬箱任务已圆满完成！")
        else:
            print("\n=== [阶段 5] 自动释放箱子、手指归位并收回双臂到 home ===")
            if not args.dry_run:
                if not countdown_sleep(
                    args.release_wait,
                    "[AUTO-RELEASE] 请接住箱子！即将自动张开双臂、手指归位并回到 home",
                    stop_event,
                ):
                    return
            arm.release_to_home_sequence(stop_event=stop_event)
            print("[ALL DONE] 全自动搬箱任务已圆满完成！")
    finally:
        loco.stop()
        if arm_engaged:
            print("平滑释放 arm_sdk 与 Dex3-1...")
            arm.release()
        detector.close()
        print("所有设备已安全释放。")


if __name__ == "__main__":
    main()
