#!/usr/bin/env python3
"""Standalone grasp test in factory high-level mode (FSM 500/501/801): dual-arm + 3-DoF waist lock + Dex3-1.

Verifies that grasping works cleanly and stably in place in factory high-level walking mode without walking:
  1. Checks FSM_ID (500/501/801), waits until FSM_MODE==0 (standing still >= 1.0s), checks BMS & IMU
  2. Engages rt/arm_sdk with 3-DoF waist stiffness lock (WaistYaw 12 + WaistRoll 13 + WaistPitch 14)
  3. Executes exact arm/hand grasp sequence:
       raise arms to pre_open (fingers closed) -> open fingers -> reach -> soft clamp -> lift_carry
  4. Holds box at lift_carry until operator confirms, then:
       open arms to pre_open -> close fingers to home -> lower arms to home -> smooth release
"""

import argparse
import json
from pathlib import Path
import signal
import threading
import time

from arm_controller import G1ArmController
from loco_odom import G1LocoOdom, WALKABLE_FSM_IDS


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config.json")
    parser.add_argument("--interface", type=str, default=None)
    parser.add_argument("--dry-run", action="store_true", help="Print commands without sending rt/arm_sdk")
    parser.add_argument("--step-by-step", action="store_true", help="Wait for Enter before EVERY waypoint")
    parser.add_argument("--weight", type=float, default=None, help="Override rt/arm_sdk blend weight (default 1.0)")
    parser.add_argument("--waist-kp", type=float, default=None, help="Override WaistRoll/Pitch lock kp (default 80.0)")
    parser.add_argument("--allow-uncalibrated", action="store_true", help="Allow running placeholder poses (air test ONLY)")
    args = parser.parse_args()

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    if not cfg["arm"].get("poses_calibrated", False) and not args.allow_uncalibrated and not args.dry_run:
        raise SystemExit(
            "安全拦截：config.json 中 arm.poses_calibrated 为 false！\n"
            "请先用 2_teach_arm_poses.py 实机示教录点，或空旷处空手试跑时显式加 --allow-uncalibrated。"
        )
    if args.waist_kp is not None:
        cfg["arm"]["waist_rp_kp"] = [float(args.waist_kp), float(args.waist_kp)]

    iface = args.interface or cfg.get("network_interface", "eth0")
    stop_event = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop_event.set())
    signal.signal(signal.SIGTERM, lambda *_: stop_event.set())

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(0, iface)
    loco = G1LocoOdom(dry_run=args.dry_run)
    arm = G1ArmController(cfg, dry_run=args.dry_run)
    loco.init()
    arm.init()
    arm.set_fsm_checker(loco.is_walkable_fsm)

    arm.wait_for_state(timeout_s=5.0)
    time.sleep(0.2)

    fsm = loco.get_fsm_id()
    fsm_mode = loco.get_fsm_mode()
    imu = arm.get_imu_rpy_deg()
    bms = arm.get_bms_summary()
    wrp = arm.get_current_waist_rp_q()
    print("=== 原厂运控模式 · 独立夹取测试 ===")
    print(
        f"当前状态: FSM_ID={fsm}, FSM_MODE={fsm_mode} | "
        f"IMU={f'({imu[0]:+.1f},{imu[1]:+.1f})deg' if imu else 'N/A'} | "
        f"Waist(R,P)={f'({wrp[0]:+.3f},{wrp[1]:+.3f})rad' if wrp is not None else 'N/A'} | "
        f"BMS={f'{bms[0]}% ({bms[1]:.1f}V)' if bms else 'N/A'}"
    )
    if bms and bms[0] <= 20:
        print(f"[WARN] 当前电量仅 {bms[0]}%，建议尽快充电后再做大负载测试！")

    if not args.dry_run and fsm not in WALKABLE_FSM_IDS:
        raise SystemExit(
            f"安全拦截：当前 FSM_ID={fsm}，不在原厂运控站立/行走状态 {WALKABLE_FSM_IDS}！\n"
            "请先用遥控器切回原厂运控站立模式（如 R1+Y）后再运行。"
        )

    print("提示：确保机器人处于原厂运控稳态站立，且前方箱子位置合适（不会挡住抬臂路径）。")
    ans = input("按 Enter 确认开始「独立夹取测试」（输入 q 退出，随时 Ctrl+C 安全释放）: ").strip().lower()
    if ans == "q" or stop_event.is_set():
        return

    settled, fsm, fsm_mode = loco.wait_until_settled(hold_s=1.0, timeout_s=5.0, stop_event=stop_event)
    if not settled:
        raise SystemExit(f"安全中止：未能确认双腿稳停 (FSM_ID={fsm}, FSM_MODE={fsm_mode})。")

    arm_engaged = False
    try:
        arm.enable(weight=args.weight)
        arm_engaged = True
        grasp_steps = [
            ("wide_lift", "wide_lift", 3.5, False, "1/6 宽距慢速抬起双臂到箱子两侧上方（手指保持闭合，避免推开箱子）"),
            ("hands_only", "pre_open", 1.5, False, "2/6 手臂抬稳后，张开 Dex3-1 手指"),
            ("both", "pre_open", 2.4, False, "3/6 双臂从外侧平稳对准预备位 (pre_open)"),
            ("both", "reach", 2.8, False, "4/6 慢速前伸到箱子左右两侧 (reach)"),
            ("both", "clamp", 2.6, True, "5/6 柔和慢速向内夹紧箱子 (clamp)"),
            ("both", "lift_carry", 3.0, True, "6/6 夹稳后慢速抬起抱箱 (lift_carry)"),
        ]
        completed_grasp = True
        for kind, name, dur, soft, label in grasp_steps:
            if stop_event.is_set():
                completed_grasp = False
                break
            if args.step_by_step:
                ans = input(f"\n下一步 -> {label}，按 Enter 执行 / q 提前收手退出: ").strip().lower()
                if ans == "q":
                    completed_grasp = False
                    break
            print(f"[GRASP TEST] -> {label} (dur>={dur}s)")
            if kind == "wide_lift":
                ok = arm.move_to(
                    arm.get_wide_lift_pose(),
                    duration_s=dur,
                    soft_clamp=False,
                    stop_event=stop_event,
                    target_hands=None,
                    apply_waist_pitch_comp=True,
                )
            elif kind == "hands_only":
                ok = arm.move_hands_to_named(name, duration_s=dur, stop_event=stop_event)
            elif kind == "arm_only":
                ok = arm.move_to_named(name, duration_s=dur, soft_clamp=soft, stop_event=stop_event, move_hands=False)
            else:
                ok = arm.move_to_named(name, duration_s=dur, soft_clamp=soft, stop_event=stop_event, move_hands=True)
            if not ok:
                completed_grasp = False
                break
            time.sleep(0.6)

        if completed_grasp and not stop_event.is_set():
            print("\n[OK] 已完成「抬臂 -> 张手 -> 前伸 -> 夹紧 -> 抬起抱箱」！")
            if not args.dry_run:
                input("机器人正在原地稳稳抱箱！请人工接住箱子后，按 Enter 执行「放开 -> 闭手 -> 回 home」...")

        if not stop_event.is_set():
            release_steps = [
                ("wide_open", "pre_open", 2.6, False, "1/3 双臂宽距张开离开箱子"),
                ("hands_only", "home", 1.5, False, "2/3 回 home 前，先将 Dex3-1 手指归位闭合"),
                ("arm_only", "home", 3.2, False, "3/3 手指归位后，双臂慢速回到 home"),
            ]
            for kind, name, dur, soft, label in release_steps:
                if stop_event.is_set():
                    break
                if args.step_by_step:
                    ans = input(f"\n下一步 -> {label}，按 Enter 执行 / q 直接平滑释放: ").strip().lower()
                    if ans == "q":
                        break
                print(f"[GRASP TEST] -> {label} (dur>={dur}s)")
                if kind == "wide_open":
                    ok = arm.move_to(
                        arm.get_wide_lift_pose(),
                        duration_s=dur,
                        soft_clamp=False,
                        stop_event=stop_event,
                        target_hands=arm.dex3_poses.get("pre_open") if arm.dex3_enabled else None,
                        apply_waist_pitch_comp=True,
                    )
                elif kind == "hands_only":
                    ok = arm.move_hands_to_named(name, duration_s=dur, stop_event=stop_event)
                elif kind == "arm_only":
                    ok = arm.move_to_named(name, duration_s=dur, soft_clamp=soft, stop_event=stop_event, move_hands=False)
                else:
                    ok = arm.move_to_named(name, duration_s=dur, soft_clamp=soft, stop_event=stop_event, move_hands=True)
                if not ok:
                    break
                time.sleep(0.4)
    finally:
        if arm_engaged:
            print("\n正在平滑退出 rt/arm_sdk 与 Dex3-1...")
            arm.release()
        print("完成。")


if __name__ == "__main__":
    main()
