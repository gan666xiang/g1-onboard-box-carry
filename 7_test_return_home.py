#!/usr/bin/env python3
"""Standalone Return-Home test in factory high-level mode (FSM 500/501/801).

Tests closed-loop odometry navigation back to the recorded origin pose (x0, y0, yaw0) independently:
  - Default mode: records origin -> prompts you to walk the robot away with the remote -> press Enter -> auto return!
  - Auto-out mode (--auto-out 0.7): walks forward 0.7m automatically -> press Enter -> auto return!
  - Optional --backup 0.35: backs up straight before turning & walking home (simulating leaving a table).
  - Optional --with-carry-arms: after empty-handed return works, test returning while holding 'lift_carry' via rt/arm_sdk.

Press Ctrl+C at any time to immediately StopMove() and safely release.
"""

import argparse
import json
import math
from pathlib import Path
import signal
import threading
import time

from arm_controller import G1ArmController
from loco_odom import G1LocoOdom, WALKABLE_FSM_IDS, wrap_angle


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config.json")
    parser.add_argument("--interface", type=str, default=None)
    parser.add_argument("--auto-out", type=float, default=0.0, help="Auto walk forward N meters first (default 0 = use remote)")
    parser.add_argument("--out-dy", type=float, default=0.0, help="Optional lateral offset (m) when using --auto-out")
    parser.add_argument("--out-yaw-deg", type=float, default=0.0, help="Optional yaw turn (deg) when using --auto-out")
    parser.add_argument("--backup", type=float, default=0.0, help="Optional straight backup (m) before returning home")
    parser.add_argument("--mode", type=str, default=None, choices=["turn_and_walk", "direct_back", "smart_back"], help="Return path mode (default from config.json: turn_and_walk = face forward)")
    parser.add_argument("--no-lidar", action="store_true", help="Force fallback to leg odometry instead of Mid-360 LIO")
    parser.add_argument("--waist-kp", type=float, default=None, help="Override WaistRoll/Pitch lock kp (default 220.0)")
    parser.add_argument("--pitch-comp", type=float, default=None, help="Override WaistPitch backward comp rad (default -0.035)")
    parser.add_argument("--with-carry-arms", action="store_true", help="Hold 'lift_carry' pose via rt/arm_sdk while returning")
    parser.add_argument("--dry-run", action="store_true", help="Print commands only, ZERO motion")
    args = parser.parse_args()

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    if args.waist_kp is not None:
        cfg["arm"]["waist_rp_kp"] = [float(args.waist_kp), float(args.waist_kp)]
    if args.pitch_comp is not None:
        cfg["arm"]["waist_pitch_comp_rad"] = float(args.pitch_comp)
    iface = args.interface or cfg.get("network_interface", "eth0")

    stop_event = threading.Event()

    def _sig_handler(_signum, _frame):
        print("\n[SIGINT] 收到停止信号，立即安全停车...")
        stop_event.set()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(0, iface)
    loco = G1LocoOdom(dry_run=args.dry_run, prefer_lidar=not args.no_lidar)
    loco.init()

    arm = None
    if args.with_carry_arms:
        if not args.dry_run and not cfg["arm"].get("poses_calibrated", False):
            raise SystemExit("安全拦截：arm.poses_calibrated 为 false！")
        arm = G1ArmController(cfg, dry_run=args.dry_run)
        arm.init()
        arm.set_fsm_checker(loco.is_walkable_fsm)
        arm.wait_for_state(timeout_s=5.0)

    start_pose = loco.wait_for_odom(timeout_s=5.0)
    fsm = loco.get_fsm_id()
    fsm_mode = loco.get_fsm_mode()
    src = start_pose.source

    print("=== 原厂运控模式 · 独立回到原位测试 ===")
    if src == "mid360_lio":
        print("[定位源] Mid-360 激光雷达 FAST-LIO2（厘米级无滑移漂移定位 + 回环校正）")
    else:
        print("[定位源] 原厂腿部里程计 rt/odommodestate（注意：走 2~3m 易有脚底滑移漂移，建议先运行 ./start_lidar_odom.sh 启用激光雷达定位！）")
    print(
        f"[原位起点] x0={start_pose.x:+.3f}m, y0={start_pose.y:+.3f}m, "
        f"yaw0={math.degrees(start_pose.yaw):+.1f}deg | FSM_ID={fsm}, FSM_MODE={fsm_mode}"
    )
    if not args.dry_run and fsm not in WALKABLE_FSM_IDS:
        raise SystemExit(
            f"安全拦截：当前 FSM_ID={fsm}，不在原厂运控行走状态 {WALKABLE_FSM_IDS}！\n"
            "请先用遥控器进入原厂运控模式（如 R1+Y）后再运行。"
        )

    arm_engaged = False
    try:
        if abs(args.auto_out) > 0.01 or abs(args.out_dy) > 0.01 or abs(args.out_yaw_deg) > 1.0:
            ans = input(
                f"\n[阶段 1] 准备自动走出 (dx={args.auto_out:+.2f}m, dy={args.out_dy:+.2f}m, dyaw={args.out_yaw_deg:+.0f}deg)，"
                "按 Enter 开始 / q 退出: "
            ).strip().lower()
            if ans == "q" or stop_event.is_set():
                return
            ok = loco.walk_relative(
                dx_body=args.auto_out,
                dy_body=args.out_dy,
                dyaw=math.radians(args.out_yaw_deg),
                max_vx=0.20,
                max_vy=0.14,
                max_vyaw=0.35,
                pos_tol=0.06,
                yaw_tol_deg=6.0,
                stop_event=stop_event,
            )
            if not ok or stop_event.is_set():
                print("[ERROR] 自动走出未完成或被中断。")
                return
        else:
            print("\n[阶段 1] 原位起点已锁定！现在请用遥控器把机器人走开一段距离（例如前进 0.6~1.2m 并可带转向）。")
            if not args.dry_run:
                ans = input("走开并停稳后，按 Enter 让机器人自动走回原位起点（输入 q 退出）: ").strip().lower()
                if ans == "q" or stop_event.is_set():
                    return

        cur = loco.wait_for_odom(timeout_s=3.0)
        dx0 = cur.x - start_pose.x
        dy0 = cur.y - start_pose.y
        dist0 = math.hypot(dx0, dy0)
        dyaw0 = math.degrees(wrap_angle(cur.yaw - start_pose.yaw))
        print(
            f"\n[当前位置] x={cur.x:+.3f}m, y={cur.y:+.3f}m, yaw={math.degrees(cur.yaw):+.1f}deg | "
            f"距原位直线距离={dist0:.3f}m, 航向差={dyaw0:+.1f}deg"
        )

        if args.with_carry_arms and arm is not None:
            settled, cur_fsm, cur_mode = loco.wait_until_settled(hold_s=1.0, timeout_s=5.0, stop_event=stop_event)
            if not settled:
                print(f"[ERROR] 双腿未稳停 (FSM={cur_fsm}, MODE={cur_mode})，中止抬臂。")
                return
            if not args.dry_run:
                ans = input("按 Enter 抬臂进入抱箱姿态 (lift_carry)，随后再走回原位 / q 退出: ").strip().lower()
                if ans == "q" or stop_event.is_set():
                    return
            arm.enable()
            arm_engaged = True
            # Execute the full slow, wide-lift-first grasp sequence (never skip straight to clamp!)
            if not arm.clamp_and_lift_sequence(stop_event=stop_event):
                return
            time.sleep(0.5)

        if args.backup > 0.01:
            print(f"\n[阶段 2a] 先直线后退 {args.backup:.2f}m ...")
            if not loco.backup_straight(dist_m=args.backup, speed=0.15, timeout_s=15.0, stop_event=stop_event):
                if stop_event.is_set():
                    return
                print("[WARN] 后退未完全达到设定值，继续回原位...")

        if not args.dry_run and not stop_event.is_set():
            ans = input("\n[阶段 2b] 按 Enter 开始自动走回原位起点 (x0, y0, yaw0) / q 取消: ").strip().lower()
            if ans == "q" or stop_event.is_set():
                return

        ret_cfg = cfg["return_home"]
        nav_mode = args.mode or ret_cfg.get("mode", "turn_and_walk")
        log_path = Path("/tmp/g1_return_log.csv")

        def _waist_fn():
            if arm is None:
                return (0.0, 0.0)
            wrp = arm.get_current_waist_rp_q()
            return (float(wrp[0]), float(wrp[1])) if wrp is not None else (0.0, 0.0)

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
            log_csv_path=log_path,
            extra_telemetry_fn=_waist_fn,
        )
        print(f"[LOG] 本次返回轨迹与姿态波形已保存到 {log_path}")
        if ok:
            print("\n[OK] 独立回到原位测试成功！")
        else:
            print("\n[WARN] 未在超时内到达原位阈值或被中断，已安全停车。")

        if arm_engaged and arm is not None and not stop_event.is_set():
            if not args.dry_run:
                input("按 Enter 收回双臂到 home 并释放 arm_sdk...")
            arm.release_to_home_sequence(stop_event=stop_event)
    finally:
        loco.stop()
        if arm_engaged and arm is not None:
            print("平滑释放 rt/arm_sdk 与 Dex3-1...")
            arm.release()
        print("已安全停车并释放资源。")


if __name__ == "__main__":
    main()
