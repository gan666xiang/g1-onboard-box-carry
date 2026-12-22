#!/usr/bin/env python3
"""Real-time omnidirectional dynamic box follower for Unitree G1 (ZED 2i ArUco + LocoClient).

Tracks a handheld or tabletop box anywhere inside the ZED 2i camera FOV (~±45 deg):
  - Moves forward, backward, front-left, front-right (combined vx + vy + vyaw)
  - Smoothly turns to keep the box centered in the camera frame
  - Stops stably at target distance (default 0.30m from head LiDAR ≈ 22cm from chest)
    using dual-threshold Schmitt-trigger hysteresis so it never oscillates in place
  - Immediately stops safely if the marker leaves camera view, and resumes as soon as it reappears

Press Ctrl+C at any time for immediate safe StopMove().
"""

import argparse
import json
import math
from pathlib import Path
import signal
import threading
import time

import cv2

from loco_odom import G1LocoOdom, clamp
from vision import ZedArucoDetector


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
    delta = target - prev
    if abs(delta) <= max_delta:
        return target
    return prev + math.copysign(max_delta, delta)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config.json")
    parser.add_argument("--interface", type=str, default=None, help="DDS network interface (default from config.json)")
    parser.add_argument("--dist", type=float, default=0.30, help="Target stop distance X in meters (default: 0.30m ≈ 22cm chest)")
    parser.add_argument("--max-vx", type=float, default=0.28, help="Max forward speed m/s (default: 0.28)")
    parser.add_argument("--max-vx-back", type=float, default=0.18, help="Max backward speed m/s (default: 0.18)")
    parser.add_argument("--max-vy", type=float, default=0.15, help="Max lateral strafe speed m/s (default: 0.15)")
    parser.add_argument("--max-vyaw", type=float, default=0.45, help="Max yaw turn speed rad/s (default: 0.45)")
    parser.add_argument("--dry-run", action="store_true", help="Live vision, print commands only, ZERO robot motion")
    parser.add_argument("--stop-on-arrive", action="store_true", help="Exit once stably stopped at target distance")
    parser.add_argument("--save", type=Path, default=Path("/tmp/g1_follow_debug.jpg"), help="Latest debug frame path")
    args = parser.parse_args()

    if not (0.22 <= args.dist <= 1.50):
        raise SystemExit("--dist must be between 0.22m and 1.50m for safety.")

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    iface = args.interface or cfg.get("network_interface", "eth0")

    stop_event = threading.Event()

    def _sig_handler(_signum, _frame):
        print("\n[SIGINT] 收到停止信号，立即安全停车...")
        stop_event.set()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(0, iface)

    # Use fast ArUco mode (~20-30Hz) for low-latency dynamic tracking without background false positives
    detector = ZedArucoDetector(cfg, mode="aruco")
    loco = G1LocoOdom(dry_run=args.dry_run)

    print(f"初始化动态跟踪 (interface={iface}, target_dist={args.dist:.2f}m, dry_run={args.dry_run})...")
    detector.open()
    loco.init()
    if loco.get_pose_source() == "mid360_lio":
        print("[传感器状态] ZED 2i 相机 + Mid-360 3D 激光雷达融合已就绪！")
    else:
        print("[传感器状态] 仅 ZED 2i 相机（未检测到 Mid-360 激光定位，近距丢码时将无法雷达接管）")

    # Dual-threshold hysteresis to prevent in-place stepping oscillation around target_dist
    stop_tol_x = 0.035         # stop once within ±3.5 cm
    stop_tol_y = 0.045         # stop once within ±4.5 cm laterally
    stop_tol_yaw = math.radians(6.5)

    wake_tol_x = 0.065         # stay still until box moves > 6.5 cm
    wake_tol_y = 0.085         # > stopping coast step (~5cm) so robot never bounces after stop
    wake_tol_yaw = math.radians(12.0)

    # Minimum effective velocities above G1 FSM 501 stepping deadzone
    min_vx = 0.12
    min_vy = 0.13              # 0.10 m/s is near G1 lateral deadzone; 0.13 steps cleanly
    min_vyaw = 0.18

    kp_x = 0.85
    kp_y = 0.60
    kp_yaw = 1.05

    lost_stop_s = 0.35
    alpha = 0.40               # responsive EMA filter smoothing bipedal step sway

    smooth_x = None
    smooth_y = None
    last_seen = 0.0
    settled = False
    settled_since = 0.0
    was_lost = True
    prev_vx, prev_vy, prev_vyaw = 0.0, 0.0, 0.0
    last_log = 0.0
    last_t = time.monotonic()

    print(
        f"=== 相机+雷达融合动态箱子跟踪已启动（目标距离 X={args.dist:.2f}m / 胸距约 {(args.dist-0.08)*100:.0f}cm）===\n"
        f"提示：远距由 ZED 2i 识别，近距（<0.45m 移出相机下沿）自动由原始 Mid-360 点云持续实时跟踪（无超时），精准停稳不晃动。\n"
        f"随时按 Ctrl+C 立即稳停退出。"
    )
    loco.clear_lidar_box_hint()
    last_cam_x = 9.9
    last_cam_seen = 0.0

    try:
        while not stop_event.is_set():
            now = time.monotonic()
            dt = max(0.02, min(0.20, now - last_t))
            last_t = now

            frame = detector.read_left_frame()
            if frame is None:
                time.sleep(0.02)
                continue

            det = detector.detect_in_frame(frame, standoff_dist_m=args.dist)

            box_src = None
            bx_raw = by_raw = bz_raw = 0.0
            lidar_pts = 0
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
                lb = loco.get_lidar_box(max_age_s=0.5)
                if lb is not None and last_cam_x <= 0.85:
                    src_tag = lb.get("source", "")
                    # Live raw Mid-360 cloud has NO 10s timeout! Only blind LIO memory anchor expires after 8.0s.
                    if src_tag == "mid360_cloud" or (now - last_cam_seen) <= 8.0:
                        lx, ly, lz = float(lb["x"]), float(lb["y"]), float(lb["z"])
                        if 0.16 <= lx <= 0.95 and abs(ly) <= 0.45:
                            bx_raw, by_raw, bz_raw = lx, ly, lz
                            lidar_pts = int(lb.get("pts", 0))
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

            err_x = smooth_x - args.dist
            err_y = smooth_y
            bearing = math.atan2(smooth_y, max(smooth_x, 0.10))

            # At close range (X <= 0.48m), bearing = atan2(Y, X) amplifies tiny 5cm steps into ~10deg!
            # Decouple vy and vyaw at close range: use ONLY gentle vy for |brg| <= 22deg (zero spin oscillation!).
            close_zone = smooth_x <= 0.48
            eff_stop_tol_yaw = math.radians(18.0) if close_zone else stop_tol_yaw
            eff_wake_tol_yaw = math.radians(24.0) if close_zone else wake_tol_yaw
            eff_stop_tol_y = 0.075 if smooth_x > 0.65 else stop_tol_y

            # Schmitt-trigger settled logic with 0.60s post-stop coast grace window
            if settled:
                if (now - settled_since) >= 0.60:
                    if abs(err_x) > wake_tol_x or abs(err_y) > wake_tol_y or abs(bearing) > eff_wake_tol_yaw:
                        settled = False
            else:
                if abs(err_x) <= stop_tol_x and abs(err_y) <= stop_tol_y and abs(bearing) <= eff_stop_tol_yaw:
                    settled = True
                    settled_since = now

            if settled:
                rc = loco.stop()
                prev_vx, prev_vy, prev_vyaw = 0.0, 0.0, 0.0
                if now - last_log > 0.45:
                    extra_pts = f" pts={lidar_pts}" if box_src == "LIDAR-CLOUD" else ""
                    print(
                        f"[LOCKED-{box_src} @ {smooth_x:.2f}m] Box=({smooth_x:+.3f},{smooth_y:+.3f},{bz_raw:+.2f})m | "
                        f"bearing={math.degrees(bearing):+.1f}deg{extra_pts} | 已稳停等待移动 (rc={rc})"
                    )
                    if args.save and det is not None:
                        cv2.imwrite(str(args.save), detector.annotate(frame, det), [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                    last_log = now
                if args.stop_on_arrive and (now - settled_since) >= 1.5:
                    print(f"[DONE] 已稳停在目标距离 {args.dist:.2f}m，退出。")
                    break
                time.sleep(0.04)
                continue

            # Omnidirectional tracking:
            # - Close range (X <= 0.48m): decouple vy vs vyaw so bipedal stepping lag NEVER oscillates!
            #   * |brg| <= 22deg: gentle lateral vy only (vyaw = 0)
            #   * |brg| >  22deg: gentle yaw turn (<= 0.25 rad/s, vy = 0)
            # - Far range (X > 0.48m): smooth combined forward + diagonal tracking
            eff_max_vy = 0.14 if close_zone else max(args.max_vy, 0.16)
            eff_max_vyaw = min(args.max_vyaw, 0.25) if close_zone else args.max_vyaw
            near_max_vx = min(args.max_vx, 0.15) if smooth_x <= 0.52 else args.max_vx

            if close_zone:
                if abs(bearing) > math.radians(22.0):
                    vyaw_cmd = axis_cmd_with_floor(bearing, kp_yaw, math.radians(18.0), min_vyaw, eff_max_vyaw, eff_max_vyaw)
                    vy_cmd = 0.0
                else:
                    vyaw_cmd = 0.0
                    vy_cmd = axis_cmd_with_floor(err_y, kp_y, stop_tol_y, min_vy, eff_max_vy, eff_max_vy)
            else:
                vyaw_cmd = axis_cmd_with_floor(bearing, kp_yaw, eff_stop_tol_yaw, min_vyaw, eff_max_vyaw, eff_max_vyaw)
                vy_cmd = axis_cmd_with_floor(err_y, kp_y, eff_stop_tol_y, min_vy, eff_max_vy, eff_max_vy)

            if abs(bearing) > math.radians(38.0) and err_x > 0.0:
                vx_cmd = 0.0
            else:
                fwd_scale = math.cos(bearing) if err_x > 0.0 else 1.0
                vx_cmd = axis_cmd_with_floor(
                    err_x * fwd_scale, kp_x, stop_tol_x, min_vx, near_max_vx, args.max_vx_back
                )

            vx = clamp(slew_limit(vx_cmd, prev_vx, 0.65 * dt), near_max_vx)
            vy = clamp(slew_limit(vy_cmd, prev_vy, 0.55 * dt), eff_max_vy)
            vyaw = clamp(slew_limit(vyaw_cmd, prev_vyaw, 1.20 * dt), eff_max_vyaw)
            prev_vx, prev_vy, prev_vyaw = vx, vy, vyaw

            rc = loco.move(vx, vy, vyaw, duration=0.35)

            if now - last_log > 0.25:
                extra_pts = f" pts={lidar_pts}" if box_src == "LIDAR-CLOUD" else ""
                print(
                    f"[FOLLOW-{box_src}] Box=({smooth_x:+.2f},{smooth_y:+.2f},{bz_raw:+.2f})m | "
                    f"dX={err_x:+.3f}m dY={err_y:+.3f}m brg={math.degrees(bearing):+.1f}deg{extra_pts} | "
                    f"cmd=({vx:+.2f},{vy:+.2f},{vyaw:+.2f}) rc={rc}"
                )
                if args.save and det is not None:
                    cv2.imwrite(str(args.save), detector.annotate(frame, det), [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                last_log = now

            time.sleep(0.03)
    finally:
        loco.stop()
        detector.close()
        print("已安全停车并释放相机。")


if __name__ == "__main__":
    main()
