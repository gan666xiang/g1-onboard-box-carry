#!/usr/bin/env python3
"""Combined end-to-end pipeline in factory high-level mode (FSM 500/501/801):
Dynamic omnidirectional box tracking -> Manual confirmation at 0.30m -> Grasp & Lift -> Return Home.

Pipeline:
  1. Verify FSM_ID in (500, 501, 801) and record origin pose (x0, y0, yaw0) via rt/odommodestate
  2. Dynamically track the ArUco ID=0 box anywhere inside the ZED 2i FOV (front / front-left / front-right / back)
     until stably locked at --dist (default 0.30m ≈ 22cm chest distance) for --hold-s seconds
  3. Stop walking, wait until FSM_MODE==0 (double-support standing settled >= 1.0s), then ALWAYS alert & wait
     for operator manual confirmation before engaging arms (Enter/y = grasp, r = re-track, q = exit)
  4. Engage rt/arm_sdk (with 3-DoF waist stiffness lock + smooth velocity limit + IMU/FSM watchdog) and execute:
       raise arms to pre_open (fingers closed) -> open Dex3-1 fingers -> reach -> soft clamp -> lift_carry
  5. Optional return home (asks manual confirmation before walking back unless --auto-return; disable with --no-return):
       back up straight (--backup, default 0.35m) -> walk back to origin (x0, y0, yaw0)
  6. Hold box safely until operator catches it and presses Enter:
       open arms to pre_open -> close Dex3-1 fingers to home -> lower arms to home -> smooth release

Press Ctrl+C at any time for immediate safe StopMove() and smooth arm_sdk + Dex3-1 release.
"""

import argparse
import json
import math
from pathlib import Path
import signal
import threading
import time

import cv2

from arm_controller import G1ArmController
from loco_odom import G1LocoOdom, WALKABLE_FSM_IDS, clamp
from vision import ZedArucoDetector


def wait_gate(enabled: bool, prompt: str, stop_event: threading.Event) -> bool:
    if stop_event.is_set():
        return False
    if not enabled:
        return True
    ans = input(f"\n[确认] {prompt} (按 Enter 继续 / q 中止): ").strip().lower()
    if ans == "q":
        stop_event.set()
        return False
    return True


def axis_cmd_with_floor(err: float, kp: float, tol: float, min_cmd: float, max_pos: float, max_neg: float) -> float:
    if abs(err) <= tol:
        return 0.0
    raw = kp * err
    if raw > 0.0:
        return min(max_pos, max(min_cmd, raw))
    return -min(max_neg, max(min_cmd, -raw))


def slew_limit(target: float, prev: float, max_delta: float) -> float:
    if target == 0.0:
        return 0.0
    # Jump cleanly out of standstill so G1 doesn't stall below stepping threshold on re-acquisition
    if prev == 0.0:
        return target
    delta = target - prev
    if abs(delta) <= max_delta:
        return target
    return prev + math.copysign(max_delta, delta)


def dynamic_follow_until_locked(
    detector: ZedArucoDetector,
    loco: G1LocoOdom,
    target_dist: float,
    hold_s: float,
    max_vx: float,
    max_vx_back: float,
    max_vy: float,
    max_vyaw: float,
    stop_event: threading.Event,
    debug_img: Path,
) -> bool:
    stop_tol_x = 0.035
    stop_tol_y = 0.038
    stop_tol_yaw = math.radians(5.5)

    wake_tol_x = 0.055
    wake_tol_y = 0.060
    wake_tol_yaw = math.radians(9.0)

    min_vx, min_vy, min_vyaw = 0.12, 0.13, 0.18
    kp_x, kp_y, kp_yaw = 0.85, 0.65, 1.15
    lost_stop_s = 0.35
    alpha = 0.45

    smooth_x = None
    smooth_y = None
    last_seen = 0.0
    settled = False
    settled_since = 0.0
    was_lost = True
    prev_vx, prev_vy, prev_vyaw = 0.0, 0.0, 0.0
    last_log = 0.0
    last_fsm_check = 0.0
    last_t = time.monotonic()
    t_start = last_t

    print(
        f"\n=== [阶段 2] 相机+雷达融合动态跟踪箱子（目标 X={target_dist:.2f}m / 胸距约 {(target_dist-0.08)*100:.0f}cm，正对箱面稳停 {hold_s:.1f}s 后提醒确认夹取） ==="
    )
    loco.clear_lidar_box_hint()
    last_cam_x = 9.9
    last_cam_seen = 0.0

    try:
        while not stop_event.is_set():
            now = time.monotonic()
            dt = max(0.02, min(0.20, now - last_t))
            last_t = now

            if not loco.dry_run and (now - last_fsm_check) > 0.6:
                ok_fsm, fsm = loco.is_walkable_fsm()
                if not ok_fsm:
                    print(f"[SAFETY] 跟踪中途检测到机器人 FSM 变为 {fsm}，已停止跟踪！")
                    return False
                last_fsm_check = now

            frame = detector.read_left_frame()
            if frame is None:
                time.sleep(0.02)
                continue

            det = detector.detect_in_frame(frame, standoff_dist_m=target_dist)

            box_src = None
            bx_raw = by_raw = bz_raw = 0.0
            lidar_pts = 0
            face_yaw_err = 0.0
            face_yaw_valid = False

            lb_now = loco.get_lidar_box(max_age_s=0.5)
            if lb_now is not None and lb_now.get("face_yaw_valid"):
                fy = float(lb_now.get("face_yaw_err", 0.0))
                if abs(fy) <= math.radians(26.0):
                    face_yaw_err = fy
                    face_yaw_valid = True

            if det is not None:
                bx_raw = float(det.pos_body[0])
                by_raw = float(det.pos_body[1])
                bz_raw = float(det.pos_body[2])
                box_src = "CAM"
                last_cam_x = bx_raw
                last_cam_seen = now
                edge_margin = None
                if det.corners_px is not None:
                    h_img, w_img = frame.shape[:2]
                    c_xy = det.corners_px.reshape(-1, 2)
                    edge_margin = float(
                        min(c_xy[:, 0].min(), w_img - 1 - c_xy[:, 0].max(), c_xy[:, 1].min(), h_img - 1 - c_xy[:, 1].max())
                    )
                # Continuously feed camera box pose + front-face normal to Mid-360 bridge
                loco.send_camera_box_hint(
                    bx_raw,
                    by_raw,
                    bz_raw,
                    face_yaw_rad=float(det.box_yaw_rad),
                    reproj_err=float(det.reproj_error_px),
                    normal_z=float(det.normal_body[2]),
                    edge_margin_px=edge_margin,
                )
            else:
                # Close-range Camera+LiDAR handoff: live raw Mid-360 cloud has NO 10s timeout;
                # blind FAST-LIO2 anchor expires after 8.0s if even LiDAR loses the box.
                if lb_now is not None and last_cam_x <= 0.85:
                    src_tag = lb_now.get("source", "")
                    if src_tag == "mid360_cloud" or (now - last_cam_seen) <= 8.0:
                        lx, ly, lz = float(lb_now["x"]), float(lb_now["y"]), float(lb_now["z"])
                        if 0.16 <= lx <= 0.95 and abs(ly) <= 0.45:
                            bx_raw, by_raw, bz_raw = lx, ly, lz
                            lidar_pts = int(lb_now.get("pts", 0))
                            box_src = "LIDAR-CLOUD" if src_tag == "mid360_cloud" else "LIDAR-LIO"

            if box_src is None:
                if (now - last_seen) >= lost_stop_s:
                    if not was_lost or (now - last_log) > 1.2:
                        loco.stop()
                        prev_vx, prev_vy, prev_vyaw = 0.0, 0.0, 0.0
                        smooth_x, smooth_y = None, None
                        settled = False
                        print("[WAIT] 未检测到 ArUco ID=0（近距雷达也未锁定），原地安全待命...")
                        last_log = now
                        was_lost = True
                time.sleep(0.02)
                continue

            was_lost = False
            last_seen = now

            if smooth_x is None:
                smooth_x, smooth_y = bx_raw, by_raw
            else:
                a = 0.60 if box_src == "LIDAR-LIO" else alpha
                smooth_x = a * bx_raw + (1.0 - a) * smooth_x
                smooth_y = a * by_raw + (1.0 - a) * smooth_y

            bearing = math.atan2(smooth_y, max(smooth_x, 0.10))
            close_zone = smooth_x <= 0.48

            # At close range (X <= 0.72m), square the robot up to the box's front-face normal
            # so both arms reach the box symmetrically (instead of arriving crooked from an oblique walk!)
            use_face_align = face_yaw_valid and smooth_x <= 0.72
            if use_face_align:
                err_x = smooth_x - target_dist * math.cos(face_yaw_err)
                err_y = smooth_y - target_dist * math.sin(face_yaw_err)
                yaw_err = face_yaw_err
                yaw_label = "face"
                eff_stop_tol_yaw = math.radians(6.0)
                eff_wake_tol_yaw = math.radians(10.0)
            else:
                err_x = smooth_x - target_dist
                err_y = smooth_y
                yaw_err = bearing
                yaw_label = "brg"
                eff_stop_tol_yaw = math.radians(18.0) if close_zone else stop_tol_yaw
                eff_wake_tol_yaw = math.radians(24.0) if close_zone else wake_tol_yaw

            eff_stop_tol_y = 0.075 if smooth_x > 0.72 else 0.042
            eff_wake_tol_y = 0.080 if close_zone else wake_tol_y

            if settled:
                if (now - settled_since) >= 0.45:
                    if abs(err_x) > wake_tol_x or abs(err_y) > eff_wake_tol_y or abs(yaw_err) > eff_wake_tol_yaw:
                        settled = False
            else:
                if abs(err_x) <= stop_tol_x and abs(err_y) <= eff_stop_tol_y and abs(yaw_err) <= eff_stop_tol_yaw:
                    settled = True
                    settled_since = now

            if settled:
                rc = loco.stop()
                prev_vx, prev_vy, prev_vyaw = 0.0, 0.0, 0.0
                held = now - settled_since
                if now - last_log > 0.30:
                    extra_pts = f" pts={lidar_pts}" if box_src == "LIDAR-CLOUD" else ""
                    print(
                        f"[LOCKED-{box_src} {held:.1f}/{hold_s:.1f}s] Box=({smooth_x:+.3f},{smooth_y:+.3f},{bz_raw:+.2f})m | "
                        f"{yaw_label}={math.degrees(yaw_err):+.1f}deg{extra_pts} (rc={rc})"
                    )
                    if debug_img and det is not None:
                        cv2.imwrite(str(debug_img), detector.annotate(frame, det), [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                    last_log = now
                if held >= hold_s:
                    print(
                        f"[LOCKED-{box_src}] 已识别箱子并正对稳停在 X={smooth_x:.2f}m"
                        f"（Y={smooth_y:+.2f}m, {yaw_label}={math.degrees(yaw_err):+.1f}deg）！"
                    )
                    return True
                time.sleep(0.03)
                continue

            eff_max_vy = 0.14 if close_zone else max(max_vy, 0.16)
            eff_max_vyaw = min(max_vyaw, 0.22) if close_zone else max_vyaw
            near_max_vx = min(max_vx, 0.15) if smooth_x <= 0.52 else max_vx

            # Decouple yaw and lateral vy at close range to prevent bipedal stepping limit-cycle bounce
            if close_zone:
                yaw_gate = math.radians(7.0) if use_face_align else math.radians(22.0)
                if abs(yaw_err) > yaw_gate:
                    vyaw_cmd = axis_cmd_with_floor(yaw_err, kp_yaw, eff_stop_tol_yaw, min_vyaw, eff_max_vyaw, eff_max_vyaw)
                    vy_cmd = 0.0
                else:
                    vyaw_cmd = 0.0
                    vy_cmd = axis_cmd_with_floor(err_y, kp_y, eff_stop_tol_y, min_vy, eff_max_vy, eff_max_vy)
            else:
                vyaw_cmd = axis_cmd_with_floor(yaw_err, kp_yaw, eff_stop_tol_yaw, min_vyaw, eff_max_vyaw, eff_max_vyaw)
                vy_cmd = axis_cmd_with_floor(err_y, kp_y, eff_stop_tol_y, min_vy, eff_max_vy, eff_max_vy)

            if abs(bearing) > math.radians(38.0) and err_x > 0.0:
                vx_cmd = 0.0
            else:
                fwd_scale = math.cos(bearing) if err_x > 0.0 else 1.0
                vx_cmd = axis_cmd_with_floor(err_x * fwd_scale, kp_x, stop_tol_x, min_vx, near_max_vx, max_vx_back)

            vx = clamp(slew_limit(vx_cmd, prev_vx, 0.65 * dt), near_max_vx)
            vy = clamp(slew_limit(vy_cmd, prev_vy, 0.55 * dt), eff_max_vy)
            vyaw = clamp(slew_limit(vyaw_cmd, prev_vyaw, 1.20 * dt), eff_max_vyaw)
            prev_vx, prev_vy, prev_vyaw = vx, vy, vyaw

            rc = loco.move(vx, vy, vyaw, duration=0.35)

            if now - last_log > 0.25:
                extra_pts = f" pts={lidar_pts}" if box_src == "LIDAR-CLOUD" else ""
                print(
                    f"[FOLLOW-{box_src}] Box=({smooth_x:+.2f},{smooth_y:+.2f},{bz_raw:+.2f})m | "
                    f"dX={err_x:+.3f}m dY={err_y:+.3f}m {yaw_label}={math.degrees(yaw_err):+.1f}deg{extra_pts} | "
                    f"cmd=({vx:+.2f},{vy:+.2f},{vyaw:+.2f}) rc={rc}"
                )
                if debug_img and det is not None:
                    cv2.imwrite(str(debug_img), detector.annotate(frame, det), [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                last_log = now

            if loco.dry_run and (now - t_start) > 3.0:
                print("[DRY-RUN] 动态跟踪与控制指令正常，跳过实际行走等待。")
                return True

            time.sleep(0.03)
        return False
    finally:
        loco.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config.json")
    parser.add_argument("--interface", type=str, default=None, help="DDS interface (default from config.json)")
    parser.add_argument("--dist", type=float, default=0.30, help="Visual lock distance X in meters (default: 0.30m)")
    parser.add_argument("--creep", type=float, default=0.0, help="Optional odom forward creep after visual lock (default: 0.0m)")
    parser.add_argument("--hold-s", type=float, default=1.2, help="Seconds box must stay locked before alert (default: 1.2s)")
    parser.add_argument("--backup", type=float, default=0.35, help="Straight backup distance before returning home (default: 0.35m)")
    parser.add_argument("--max-vx", type=float, default=0.28)
    parser.add_argument("--max-vx-back", type=float, default=0.18)
    parser.add_argument("--max-vy", type=float, default=0.15)
    parser.add_argument("--max-vyaw", type=float, default=0.45)
    parser.add_argument("--step-by-step", action="store_true", help="Also confirm before tracking and before every arm stage")
    parser.add_argument("--auto-grasp", action="store_true", help="Skip manual confirmation at 0.30m (NOT recommended during testing)")
    parser.add_argument("--auto-return", action="store_true", help="Skip manual confirmation before returning home")
    parser.add_argument("--no-return", action="store_true", help="Do not walk back to origin after lifting the box")
    parser.add_argument("--place-at-start", action="store_true", help="Lower and release box automatically at start pose")
    parser.add_argument("--dry-run", action="store_true", help="Live sensors, print commands only, ZERO motion")
    args = parser.parse_args()

    if not (0.22 <= args.dist <= 1.50):
        raise SystemExit("--dist must be between 0.22m and 1.50m.")

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    if not args.dry_run and not cfg["arm"].get("poses_calibrated", False):
        raise SystemExit("安全拦截：arm.poses_calibrated 为 false，请先用 2_teach_arm_poses.py 示教录点！")

    iface = args.interface or cfg.get("network_interface", "eth0")
    stop_event = threading.Event()

    def _sig_handler(_signum, _frame):
        print("\n[SIGINT] 收到停止信号，立即安全停车并释放控制...")
        stop_event.set()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(0, iface)

    detector = ZedArucoDetector(cfg, mode="aruco")
    loco = G1LocoOdom(dry_run=args.dry_run)
    arm = G1ArmController(cfg, dry_run=args.dry_run)

    print(f"初始化设备 (interface={iface}, dist={args.dist:.2f}m, creep={args.creep:.2f}m, dry_run={args.dry_run})...")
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
        print("[定位源] Mid-360 激光雷达 FAST-LIO2（厘米级无漂移定位）")
    else:
        print("[定位源] 原厂腿部里程计（如需高精度回原位，请先运行 ./start_lidar_odom.sh 启用 Mid-360 激光雷达定位）")
    print(
        f"=== [阶段 1] 已记录原位起点: x={start_pose.x:+.3f}m, y={start_pose.y:+.3f}m, "
        f"yaw={math.degrees(start_pose.yaw):+.1f}deg | FSM_ID={fsm}, MODE={fsm_mode} | "
        f"BMS={f'{bms[0]}%({bms[1]:.1f}V)' if bms else 'N/A'} ==="
    )
    if not args.dry_run and fsm not in WALKABLE_FSM_IDS:
        detector.close()
        raise SystemExit(
            f"安全拦截：当前 FSM_ID={fsm}，不在原厂运控站立/行走状态 {WALKABLE_FSM_IDS}！\n"
            "请先用遥控器切回原厂运控模式（如 R1+Y）后再运行。"
        )

    arm_engaged = False
    try:
        if not wait_gate(args.step_by_step, f"开始动态跟踪箱子（稳停在 {args.dist:.2f}m）", stop_event):
            return

        # Loop allows operator to press 'r' to re-track if box position needs fine adjustment
        while not stop_event.is_set():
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
                debug_img=Path("/tmp/g1_follow_carry_debug.jpg"),
            )
            if not ok or stop_event.is_set():
                return

            if abs(args.creep) > 0.005:
                if not wait_gate(args.step_by_step, f"向前贴近 {args.creep*100:.1f} cm", stop_event):
                    return
                print(f"\n=== [阶段 2b] 里程计闭环贴近 ({args.creep:+.3f}m) ===")
                if not loco.walk_relative(dx_body=args.creep, max_vx=0.16, pos_tol=0.025, stop_event=stop_event):
                    print("[ERROR] 贴近失败或被中断！")
                    return

            # Wait until legs finish stepping and torso settles in double-support standing
            settled, cur_fsm, cur_mode = loco.wait_until_settled(hold_s=1.0, timeout_s=6.0, stop_event=stop_event)
            if not settled:
                print(f"[ERROR] 无法确认机器人双腿已稳停 (FSM_ID={cur_fsm}, FSM_MODE={cur_mode})，中止夹取！")
                return

            if args.auto_grasp or args.dry_run:
                break

            imu = arm.get_imu_rpy_deg()
            imu_str = f"IMU(roll={imu[0]:+.1f}°, pitch={imu[1]:+.1f}°)" if imu else ""
            print("\n" + "=" * 66)
            print(f"【提醒】已识别到箱子在 {args.dist:.2f}m 处并稳停！(FSM_ID={cur_fsm}, MODE={cur_mode} {imu_str})")
            print("即将进入夹取操作：抬臂(闭手) → 张开手指 → 前伸 → 柔性夹紧 → 抬起抱箱")
            print("请确认箱子已对正胸口且不挡抬臂路径，周围安全。")
            ans = input("请输入 y 或按 Enter 开始夹取 | 输入 r 重新跟踪对准 | 输入 q 安全退出: ").strip().lower()
            print("=" * 66)
            if ans == "r":
                print("[RE-TRACK] 重新进入动态跟踪对准...")
                continue
            if ans == "q":
                print("[ABORT] 操作员取消夹取，安全退出。")
                return
            # Re-verify standing settled right before engaging arm_sdk
            settled, cur_fsm, cur_mode = loco.wait_until_settled(hold_s=0.6, timeout_s=4.0, stop_event=stop_event)
            if not settled:
                print(f"[ERROR] 确认后检测到站立状态异常 (FSM_ID={cur_fsm}, MODE={cur_mode})，中止夹取！")
                return
            break

        print("\n=== [阶段 3] 双臂与 Dex3-1 夹住并抬起箱子 ===")
        arm.enable()
        arm_engaged = True
        if not arm.clamp_and_lift_sequence(stop_event=stop_event):
            print("[ERROR] 夹箱/抬起被中断！")
            return

        if not args.no_return:
            if not wait_gate(
                not args.auto_return and not args.dry_run,
                f"已抱起箱子！确认开始「后退 {args.backup*100:.0f}cm 并走回原位起点」",
                stop_event,
            ):
                return

            if args.backup > 0.01:
                if not wait_gate(args.step_by_step, f"抱着箱子直线后退 {args.backup*100:.0f} cm", stop_event):
                    return
                print(f"\n=== [阶段 4a] 直线后退 {args.backup:.2f}m（远离桌面/操作员，不横移纠偏） ===")
                if not loco.backup_straight(dist_m=args.backup, speed=0.15, timeout_s=15.0, stop_event=stop_event):
                    if stop_event.is_set():
                        return
                    print("[WARN] 直线后退未完全达到 35cm，继续进入阶段 4b 回到原位...")

            if not wait_gate(args.step_by_step, "抱着箱子走回原位起点", stop_event):
                return
            print("\n=== [阶段 4b] 抱着箱子回到原位 ===")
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
                extra_telemetry_fn=lambda: tuple(arm.get_current_waist_rp_q().tolist()) if arm.get_current_waist_rp_q() is not None else (0.0, 0.0),
            )
            if ok:
                print("[DONE] 已成功抱着箱子回到原位！")
            else:
                print("[WARN] 返回原位未在超时内达到精度阈值，已停车保持抱箱。")

        if args.place_at_start and not args.no_return:
            if wait_gate(args.step_by_step, "放下箱子并收回双臂与手指", stop_event):
                arm.place_and_release_sequence(stop_event=stop_event)
        else:
            if not args.dry_run and not stop_event.is_set():
                input("\n已稳稳抱住箱子！请人工接住箱子后按 Enter 张开双臂、手指归位并回到 home...")
                arm.release_to_home_sequence(stop_event=stop_event)
    finally:
        loco.stop()
        if arm_engaged:
            print("平滑释放 arm_sdk 与 Dex3-1...")
            arm.release()
        detector.close()
        print("所有设备已安全释放。")


if __name__ == "__main__":
    main()
