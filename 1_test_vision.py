#!/usr/bin/env python3
"""Step 1: Live ZED 2i box pose verification (ArUco + markerless stereo 3D, zero robot motion)."""

import argparse
import json
import math
from pathlib import Path
import time

import cv2

from vision import ZedArucoDetector


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config.json")
    parser.add_argument(
        "--mode",
        choices=["auto", "aruco", "stereo_box"],
        default=None,
        help="Detection mode (default from config.json, typically 'auto')",
    )
    parser.add_argument("--duration", type=float, default=15.0, help="Run time in seconds (0 = infinite)")
    parser.add_argument("--save", type=Path, default=Path("/tmp/box_detect_debug.jpg"), help="Save latest annotated frame")
    parser.add_argument("--show", action="store_true", help="Open GUI window (requires X11/display)")
    args = parser.parse_args()

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    approach = cfg["approach"]
    detector = ZedArucoDetector(cfg, mode=args.mode)
    detector.open()
    print(
        f"ZED 2i opened (mode={detector.mode}, stereo_ready={detector.stereo_ready}). "
        f"ArUco={cfg['aruco']['dictionary']} ID={cfg['aruco']['marker_id']} ({cfg['aruco']['marker_size_m']*1000:.0f}mm)..."
    )

    t0 = time.time()
    last_print = 0.0
    saved_any_det = False
    det_count = 0
    frame_count = 0
    try:
        while True:
            if args.duration > 0 and (time.time() - t0) > args.duration:
                break
            stereo = detector.read_stereo_frame()
            if stereo is None:
                time.sleep(0.03)
                continue
            frame_count += 1
            left = stereo[:, : stereo.shape[1] // 2]

            t_det = time.perf_counter()
            det = detector.detect_in_frame(
                left,
                standoff_dist_m=float(approach["vision_stop_dist_m"]),
                lateral_offset_m=float(approach.get("lateral_offset_m", 0.0)),
                stereo_bgr=stereo,
            )
            dt_ms = (time.perf_counter() - t_det) * 1000.0
            if det is not None:
                det_count += 1

            now = time.time()
            if now - last_print >= 0.35:
                if det is None:
                    print(f"[VISION] Box NOT detected ({dt_ms:.0f}ms)")
                elif det.method == "aruco":
                    print(
                        f"[VISION:ARUCO] Box body: X={det.pos_body[0]:+.3f}m (fwd) "
                        f"Y={det.pos_body[1]:+.3f}m (left) Z={det.pos_body[2]:+.3f}m | "
                        f"Standoff err: dX={det.standoff_xy[0]:+.3f}m dY={det.standoff_xy[1]:+.3f}m "
                        f"yaw={math.degrees(det.box_yaw_rad):+.1f}deg | reproj={det.reproj_error_px:.2f}px"
                    )
                else:
                    w_cm, d_cm, h_cm = (s * 100.0 for s in det.box_size_m) if det.box_size_m else (0, 0, 0)
                    print(
                        f"[VISION:STEREO_BOX] Front: X={det.pos_body[0]:+.3f}m (fwd) "
                        f"Y={det.pos_body[1]:+.3f}m (left) Z={det.pos_body[2]:+.3f}m | "
                        f"Size={w_cm:.1f}x{d_cm:.1f}x{h_cm:.1f}cm | "
                        f"Standoff: dX={det.standoff_xy[0]:+.3f}m dY={det.standoff_xy[1]:+.3f}m "
                        f"yaw={math.degrees(det.box_yaw_rad):+.1f}deg ({dt_ms:.0f}ms)"
                    )
                last_print = now

            if args.save and (det is not None or not saved_any_det):
                vis = detector.annotate(left, det)
                cv2.imwrite(str(args.save), vis, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
                if det is not None:
                    saved_any_det = True

            if args.show:
                vis = detector.annotate(left, det)
                cv2.imshow("G1 ZED Box Detection", vis)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        detector.close()
        if args.show:
            cv2.destroyAllWindows()
        print(f"Summary: detected in {det_count}/{frame_count} frames.")
        if args.save:
            print(f"Latest annotated frame saved to: {args.save}")


if __name__ == "__main__":
    main()
