#!/usr/bin/env python3
"""Step 4: End-to-end Unitree G1 visual box pickup & return-to-origin controller.

Pipeline:
  1. Record start pose from rt/odommodestate
  2. Detect ArUco ID 0 on the box with ZED 2i (/dev/video0)
  3. Visually servo with LocoClient.Move to standoff pose in front of box
  4. Short odom-closed final creep to exact table edge grasping distance
  5. Engage arm_sdk -> pre_open -> reach -> clamp -> lift_carry
  6. Back straight away from table (backup_dist_m) while holding box
  7. Walk back to start pose (x0, y0, yaw0) via rt/odommodestate
  8. Hold box safely at start pose (wait for operator, or place down with --place-at-start)
"""

import argparse
import json
import math
from pathlib import Path
import signal
import threading
import time

import cv2
import numpy as np

from arm_controller import G1ArmController
from loco_odom import G1LocoOdom, apply_deadband_min, clamp
from vision import BoxDetection, ZedArucoDetector


def wait_gate(step_by_step: bool, prompt: str, stop_event: threading.Event) -> bool:
    if stop_event.is_set():
        return False
    if not step_by_step:
        return True
    ans = input(f"\n[确认] {prompt} (按 Enter 继续 / q 中止): ").strip().lower()
    if ans == "q":
        stop_event.set()
        return False
    return True


def visual_approach(
    detector: ZedArucoDetector,
    loco: G1LocoOdom,
    cfg: dict,
    allow_search_spin: bool,
    stop_event: threading.Event,
    debug_img: Path,
) -> bool:
    ap = cfg["approach"]
    standoff_m = float(ap["vision_stop_dist_m"])
    lat_off_m = float(ap.get("lateral_offset_m", 0.0))
    tol_x = float(ap["pos_tol_x_m"])
    tol_y = float(ap["pos_tol_y_m"])
    tol_yaw = math.radians(float(ap["yaw_tol_deg"]))
    stable_req = int(ap.get("stable_frames_required", 5))
    lost_timeout = float(ap.get("lost_marker_timeout_s", 2.5))
    total_timeout = float(ap.get("approach_timeout_s", 45.0))

    kp_vx, kp_vy, kp_vyaw = float(ap["kp_vx"]), float(ap["kp_vy"]), float(ap["kp_vyaw"])
    max_vx, max_vy, max_vyaw = float(ap["max_vx"]), float(ap["max_vy"]), float(ap["max_vyaw"])
    min_vx, min_vy, min_vyaw = float(ap["min_vx"]), float(ap["min_vy"]), float(ap["min_vyaw"])

    t0 = time.time()
    last_seen = 0.0
    ever_seen = False
    aligned_count = 0
    smooth_dx = None
    smooth_dy = None
    smooth_yaw = None
    alpha = 0.45
    last_log = 0.0

    print(f"\n=== [阶段 2] 视觉识别并走向箱子（目标距箱正面 {standoff_m:.2f}m） ===")
    try:
        while not stop_event.is_set():
            now = time.time()
            if now - t0 > total_timeout:
                print("[ERROR] 走近箱子超时！")
                return False

            frame = detector.read_left_frame()
            if frame is None:
                time.sleep(0.03)
                continue

            det: BoxDetection = detector.detect_in_frame(
                frame, standoff_dist_m=standoff_m, lateral_offset_m=lat_off_m
            )

            if det is None:
                aligned_count = 0
                if not ever_seen:
                    if allow_search_spin:
                        loco.move(0.0, 0.0, 0.22)
                        if now - last_log > 1.0:
                            print("[SEARCH] 未检测到 ArUco，原地慢速旋转搜寻中...")
                            last_log = now
                    else:
                        loco.stop()
                        if now - last_log > 1.0:
                            print("[SEARCH] 等待在镜头视野内看到 ArUco ID 0...")
                            last_log = now
                else:
                    loco.stop()
                    if now - last_seen > lost_timeout:
                        print("[ERROR] 视觉追踪丢失箱子超过阈值，已停车中止！")
                        return False
                time.sleep(0.05)
                continue

            ever_seen = True
            last_seen = now
            dx = float(det.standoff_xy[0])
            dy = float(det.standoff_xy[1])
            eyaw = float(det.box_yaw_rad)

            if smooth_dx is None:
                smooth_dx, smooth_dy, smooth_yaw = dx, dy, eyaw
            else:
                smooth_dx = alpha * dx + (1.0 - alpha) * smooth_dx
                smooth_dy = alpha * dy + (1.0 - alpha) * smooth_dy
                smooth_yaw = alpha * eyaw + (1.0 - alpha) * smooth_yaw

            if abs(smooth_dx) <= tol_x and abs(smooth_dy) <= tol_y and abs(smooth_yaw) <= tol_yaw:
                loco.stop()
                aligned_count += 1
                print(
                    f"[APPROACH] 达标 {aligned_count}/{stable_req} | "
                    f"Box=({det.pos_body[0]:+.2f},{det.pos_body[1]:+.2f})m | "
                    f"Err: dX={smooth_dx:+.3f}m dY={smooth_dy:+.3f}m yaw={math.degrees(smooth_yaw):+.1f}deg"
                )
                if aligned_count >= stable_req:
                    print("[APPROACH] 视觉对准达标，已稳停在箱子正前方！")
                    return True
                time.sleep(0.05)
                continue

            aligned_count = 0
            # Prioritize angular alignment if heading error is large
            if abs(smooth_yaw) > math.radians(14.0):
                vx = 0.0
                vy = 0.0
                vyaw = apply_deadband_min(kp_vyaw * smooth_yaw, kp_vyaw * tol_yaw, min_vyaw, max_vyaw)
            else:
                vx = 0.0 if abs(smooth_dx) <= tol_x else apply_deadband_min(kp_vx * smooth_dx, 0.0, min_vx, max_vx)
                vy = 0.0 if abs(smooth_dy) <= tol_y else apply_deadband_min(kp_vy * smooth_dy, 0.0, min_vy, max_vy)
                vyaw = 0.0 if abs(smooth_yaw) <= tol_yaw else apply_deadband_min(kp_vyaw * smooth_yaw, 0.0, min_vyaw, max_vyaw)

            rc = loco.move(vx, vy, vyaw)

            if now - last_log > 0.35:
                print(
                    f"[APPROACH] Box=({det.pos_body[0]:+.2f},{det.pos_body[1]:+.2f})m | "
                    f"Err: dX={smooth_dx:+.3f}m dY={smooth_dy:+.3f}m yaw={math.degrees(smooth_yaw):+.1f}deg | "
                    f"cmd=({vx:+.2f},{vy:+.2f},{vyaw:+.2f}) rc={rc}"
                )
                cv2.imwrite(str(debug_img), detector.annotate(frame, det), [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                last_log = now

            # In dry-run mode, exit visual approach cleanly once marker is stably detected
            if loco.dry_run:
                if now - t0 > 3.0:
                    print("[DRY-RUN] 视觉识别与控制量计算正常，跳过实际行走等待。")
                    return True

            time.sleep(0.06)
        return False
    finally:
        loco.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config.json")
    parser.add_argument("--interface", type=str, default=None)
    parser.add_argument("--dry-run", action="store_true", help="Live sensors, print commands only, ZERO motion")
    parser.add_argument("--step-by-step", action="store_true", help="Require Enter confirmation before each phase")
    parser.add_argument("--vision-approach-only", action="store_true", help="Only walk up to box and stop (no arm motion)")
    parser.add_argument("--allow-search-spin", action="store_true", help="Slowly spin in place if marker not initially visible")
    parser.add_argument("--place-at-start", action="store_true", help="Lower and release box at start pose (only if table exists there)")
    parser.add_argument("--allow-uncalibrated", action="store_true", help="Bypass poses_calibrated safety check")
    args = parser.parse_args()

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    if (
        not args.vision_approach_only
        and not args.dry_run
        and not args.allow_uncalibrated
        and not cfg["arm"].get("poses_calibrated", False)
    ):
        raise SystemExit(
            "安全拦截：config.json 中 arm.poses_calibrated 为 false！\n"
            "请先执行:\n"
            "  1) python3 1_test_vision.py            # 确认识别箱子 ArUco\n"
            "  2) python3 2_teach_arm_poses.py        # 针对 75.5cm 桌面示教录好 5 个臂姿\n"
            "  3) python3 3_test_arm_sequence.py --step-by-step\n"
            "或先用 --vision-approach-only 单独测试「识别箱子 -> 走到跟前」。"
        )

    iface = args.interface or cfg.get("network_interface", "eth0")
    stop_event = threading.Event()

    def _sig_handler(signum, frame):
        print("\n[SIGINT] 收到停止信号，正在安全停车...")
        stop_event.set()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(0, iface)

    detector = ZedArucoDetector(cfg)
    loco = G1LocoOdom(dry_run=args.dry_run)
    arm = G1ArmController(cfg, dry_run=args.dry_run)

    print(f"初始化设备 (interface={iface}, dry_run={args.dry_run})...")
    detector.open()
    loco.init()
    arm.init()

    start_pose = loco.wait_for_odom(timeout_s=5.0)
    arm.wait_for_state(timeout_s=5.0)
    print(
        f"=== [阶段 1] 已记录原位起点: x={start_pose.x:+.3f}m, y={start_pose.y:+.3f}m, "
        f"yaw={math.degrees(start_pose.yaw):+.1f}deg ==="
    )

    arm_engaged = False
    try:
        if not wait_gate(args.step_by_step, "开始视觉识别并走向箱子", stop_event):
            return

        ok = visual_approach(
            detector=detector,
            loco=loco,
            cfg=cfg,
            allow_search_spin=args.allow_search_spin,
            stop_event=stop_event,
            debug_img=Path("/tmp/g1_box_approach_debug.jpg"),
        )
        if not ok or stop_event.is_set():
            return

        # Optional short odom-closed final creep to exact table edge
        creep_m = float(cfg["approach"].get("final_creep_m", 0.0))
        if abs(creep_m) > 0.005:
            if not wait_gate(args.step_by_step, f"向前贴近桌面 {creep_m*100:.1f} cm", stop_event):
                return
            print(f"\n=== [阶段 2b] 里程计闭环贴近桌面 ({creep_m:+.3f}m) ===")
            if not loco.walk_relative(dx_body=creep_m, max_vx=0.14, pos_tol=0.02, stop_event=stop_event):
                print("[ERROR] 贴近桌面失败或被中断！")
                return

        if args.vision_approach_only:
            print("\n[--vision-approach-only] 已到达箱子前并停稳，流程结束。")
            return

        # Clamp and lift box
        if not wait_gate(args.step_by_step, "启用 arm_sdk 并执行「张开 -> 前伸 -> 夹紧 -> 抬起」", stop_event):
            return
        print("\n=== [阶段 3] 双臂夹住并搬起箱子 ===")
        arm.enable()
        arm_engaged = True
        if not arm.clamp_and_lift_sequence(stop_event=stop_event):
            print("[ERROR] 夹箱/搬起被中断！")
            return

        # Back up straight away from the table first so the box clears the table edge
        ret_cfg = cfg["return_home"]
        backup_m = float(ret_cfg.get("backup_dist_m", 0.35))
        if not wait_gate(args.step_by_step, f"抱着箱子直线后退 {backup_m*100:.0f} cm 离开桌面", stop_event):
            return
        print(f"\n=== [阶段 4a] 直线后退 {backup_m:.2f}m 远离桌面 ===")
        if not loco.walk_relative(dx_body=-backup_m, max_vx=0.16, pos_tol=0.04, stop_event=stop_event):
            print("[ERROR] 后退离开桌面失败或被中断！")
            return

        # Walk back to original starting pose
        if not wait_gate(args.step_by_step, "抱着箱子回到原位", stop_event):
            return
        print("\n=== [阶段 4b] 回到原位 ===")
        turn_first = ret_cfg.get("mode", "turn_and_walk") == "turn_and_walk"
        ok = loco.walk_to_pose(
            goal_x=start_pose.x,
            goal_y=start_pose.y,
            goal_yaw=start_pose.yaw,
            turn_first=turn_first,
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
        )
        if not ok:
            print("[WARN] 返回原位未在超时内达到精度阈值，已停车保持抱箱。")
        else:
            print("[DONE] 已成功抱着箱子回到原位！")

        # Stage 5: Hold or place
        if args.place_at_start:
            if wait_gate(args.step_by_step, "放下箱子并收回双臂", stop_event):
                arm.place_and_release_sequence(stop_event=stop_event)
        else:
            if not args.dry_run and not stop_event.is_set():
                input("\n已回到原位并保持抱箱姿态。请人工接住箱子后按 Enter 张开双臂、手指归位并释放 arm_sdk...")
                arm.release_to_home_sequence(stop_event=stop_event)
    finally:
        loco.stop()
        if arm_engaged:
            print("平滑释放 arm_sdk...")
            arm.release()
        detector.close()
        print("所有设备已安全释放。")


if __name__ == "__main__":
    main()
