#!/usr/bin/env python3
"""ZED 2i UVC + ArUco / Markerless Stereo 3D box pose estimator in G1 robot body frame.

Supports two detection backends (selectable via mode="auto" | "aruco" | "stereo_box"):
  1. ArUco mode: SOLVEPNP_IPPE_SQUARE on calibrated left camera (if ArUco marker is attached).
  2. Stereo-Box mode: Calibrated ZED 2i stereo rectification + StereoSGBM metric 3D point cloud
     + kraft cardboard segmentation + local support-plane desk removal + 3D front-face PCA pose.

Robot body frame convention (matches Unitree LocoClient.Move):
  +X : forward
  +Y : left
  +Z : up (origin at Livox Mid-360 frame + optional body_xy_offset_from_lidar_m)
"""

from dataclasses import dataclass
import math
import os
import time
from typing import Optional, Tuple

import cv2
import numpy as np


ARUCO_DICT_MAP = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_6X6_50": cv2.aruco.DICT_6X6_50,
    "DICT_APRILTAG_36h11": cv2.aruco.DICT_APRILTAG_36h11,
}


@dataclass
class BoxDetection:
    marker_id: int
    timestamp: float
    # Box front-face center in robot body frame (meters): +X fwd, +Y left, +Z up
    pos_body: np.ndarray
    # Unit normal pointing OUT of the box front face (toward robot) in body frame
    normal_body: np.ndarray
    # Heading error (rad): yaw of robot needed to face straight into box (-normal)
    box_yaw_rad: float
    # Standoff point in body XY at `standoff_dist_m` in front of box face: [err_x, err_y]
    standoff_xy: np.ndarray
    # Raw camera optical frame translation & rotation vector for ArUco drawing (zeros for stereo_box)
    tvec_cam: np.ndarray
    rvec_cam: np.ndarray
    corners_px: np.ndarray
    reproj_error_px: float
    # Extended fields for markerless stereo 3D box detection
    method: str = "aruco"
    center_body: Optional[np.ndarray] = None
    box_size_m: Optional[Tuple[float, float, float]] = None  # (width_front, depth_side, height)
    bbox_px: Optional[Tuple[int, int, int, int]] = None  # in rectified image coords
    contour_px: Optional[np.ndarray] = None  # in rectified image coords
    support_z_m: Optional[float] = None
    rect_bgr: Optional[np.ndarray] = None
    depth_m: Optional[np.ndarray] = None


def _build_aruco_detector(dict_name: str):
    if dict_name not in ARUCO_DICT_MAP:
        raise ValueError(f"Unsupported ArUco dictionary: {dict_name}")
    aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_MAP[dict_name])
    if hasattr(cv2.aruco, "DetectorParameters"):
        params = cv2.aruco.DetectorParameters()
    else:
        params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.adaptiveThreshWinSizeMin = 5
    params.adaptiveThreshWinSizeMax = 35
    params.adaptiveThreshWinSizeStep = 6
    params.minMarkerPerimeterRate = 0.015
    params.errorCorrectionRate = 0.8
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        return detector, aruco_dict, params
    return None, aruco_dict, params


class ZedArucoDetector:
    def __init__(self, cfg: dict, mode: Optional[str] = None):
        cam_cfg = cfg["camera"]
        aruco_cfg = cfg["aruco"]
        sb_cfg = cfg.get("stereo_box", {})

        self.mode = (mode or sb_cfg.get("mode", "auto")).lower()
        if self.mode not in ("auto", "aruco", "stereo_box"):
            raise ValueError(f"Unsupported detection mode: {self.mode}")

        self.device_primary = cam_cfg["device"]
        self.device_fallback = cam_cfg.get("fallback_device", "/dev/video0")
        self.stereo_w = int(cam_cfg.get("stereo_width", 2560))
        self.stereo_h = int(cam_cfg.get("stereo_height", 720))
        self.fps = int(cam_cfg.get("fps", 30))

        self.K = np.asarray(cam_cfg["left_K"], dtype=np.float64)
        self.D = np.asarray(cam_cfg["left_D"], dtype=np.float64).reshape(-1, 1)

        T_lidar_from_cam = np.asarray(cam_cfg["T_lidar_from_camera"], dtype=np.float64)
        # On this G1 installation, livox_frame has +X forward, +Y right, +Z down.
        # Robot body frame has +X forward, +Y left, +Z up => flip Y and Z.
        flip_yz = np.diag([1.0, -1.0, -1.0, 1.0])
        T_body_from_cam = flip_yz @ T_lidar_from_cam

        yaw_trim = math.radians(float(cam_cfg.get("camera_yaw_trim_deg", 0.0)))
        c, s = math.cos(yaw_trim), math.sin(yaw_trim)
        R_trim = np.array(
            [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
        )
        T_body_from_cam = R_trim @ T_body_from_cam
        off_xy = cam_cfg.get("body_xy_offset_from_lidar_m", [0.0, 0.0])
        T_body_from_cam[0, 3] += float(off_xy[0])
        T_body_from_cam[1, 3] += float(off_xy[1])

        self.T_body_from_cam = T_body_from_cam
        self.R_body_from_cam = T_body_from_cam[:3, :3]
        self.t_body_from_cam = T_body_from_cam[:3, 3]

        # ArUco setup
        self.dict_name = aruco_cfg.get("dictionary", "DICT_4X4_50")
        self.target_id = int(aruco_cfg.get("marker_id", 0))
        self.marker_size_m = float(aruco_cfg.get("marker_size_m", 0.070))
        self.box_dims = aruco_cfg.get(
            "box_dimensions_m",
            {"length_side": 0.267, "width_front": 0.225, "height": 0.095, "table_height": 0.755},
        )

        half = self.marker_size_m / 2.0
        self.obj_points = np.array(
            [
                [-half, half, 0.0],
                [half, half, 0.0],
                [half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=np.float64,
        )
        self.detector, self.aruco_dict, self.aruco_params = _build_aruco_detector(self.dict_name)

        # Stereo calibration & SGBM setup (optional if right_K present)
        self.sb_cfg = sb_cfg
        self.stereo_ready = False
        if "right_K" in cam_cfg and "right_D" in cam_cfg and "stereo_rvec" in cam_cfg and "stereo_t_m" in cam_cfg:
            self._init_stereo(cam_cfg)

        self.cap: Optional[cv2.VideoCapture] = None
        self._last_stereo: Optional[np.ndarray] = None
        self._last_rect_bgr: Optional[np.ndarray] = None
        self._last_depth_m: Optional[np.ndarray] = None

    def _init_stereo(self, cam_cfg: dict) -> None:
        raw_w = self.stereo_w // 2
        raw_h = self.stereo_h
        rect_w, rect_h = cam_cfg.get("stereo_rect_size", [640, 360])
        self.rect_size = (int(rect_w), int(rect_h))

        K_l = np.asarray(cam_cfg["left_K"], dtype=np.float64).reshape(3, 3)
        D_l = np.asarray(cam_cfg["left_D"], dtype=np.float64).reshape(-1)
        K_r = np.asarray(cam_cfg["right_K"], dtype=np.float64).reshape(3, 3)
        D_r = np.asarray(cam_cfg["right_D"], dtype=np.float64).reshape(-1)
        R_rl, _ = cv2.Rodrigues(np.asarray(cam_cfg["stereo_rvec"], dtype=np.float64).reshape(3))
        t_rl = np.asarray(cam_cfg["stereo_t_m"], dtype=np.float64).reshape(3, 1)

        R1, R2, P1, P2, _Q, _roi1, _roi2 = cv2.stereoRectify(
            K_l,
            D_l,
            K_r,
            D_r,
            (raw_w, raw_h),
            R_rl,
            t_rl,
            flags=cv2.CALIB_ZERO_DISPARITY,
            alpha=0.0,
            newImageSize=self.rect_size,
        )
        self.map1_l, self.map2_l = cv2.initUndistortRectifyMap(
            K_l, D_l, R1, P1, self.rect_size, cv2.CV_16SC2
        )
        self.map1_r, self.map2_r = cv2.initUndistortRectifyMap(
            K_r, D_r, R2, P2, self.rect_size, cv2.CV_16SC2
        )
        self.rect_fx = float(P1[0, 0])
        self.rect_fy = float(P1[1, 1])
        self.rect_cx = float(P1[0, 2])
        self.rect_cy = float(P1[1, 2])
        self.baseline_m = float(-P2[0, 3] / P2[0, 0])

        T_cam_from_rect = np.eye(4, dtype=np.float64)
        T_cam_from_rect[:3, :3] = R1.T
        self.T_body_from_rect = self.T_body_from_cam @ T_cam_from_rect
        self.R_body_from_rect = self.T_body_from_rect[:3, :3]
        self.t_body_from_rect = self.T_body_from_rect[:3, 3]

        u_grid, v_grid = np.meshgrid(
            np.arange(self.rect_size[0], dtype=np.float32),
            np.arange(self.rect_size[1], dtype=np.float32),
        )
        self._ray_x = (u_grid - self.rect_cx) / self.rect_fx
        self._ray_y = (v_grid - self.rect_cy) / self.rect_fy

        block = 5
        self.sgbm = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=128,
            blockSize=block,
            P1=8 * block * block,
            P2=32 * block * block,
            disp12MaxDiff=2,
            uniquenessRatio=8,
            speckleWindowSize=100,
            speckleRange=2,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
        )
        self.stereo_ready = True

    def open(self, warmup_frames: int = 12) -> None:
        candidates = [self.device_primary, self.device_fallback, "/dev/video0", "/dev/video1"]
        cap = None
        for attempt in range(3):
            for dev in candidates:
                if not dev or not os.path.exists(dev):
                    continue
                c = cv2.VideoCapture(dev, cv2.CAP_V4L2)
                if c.isOpened():
                    c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
                    c.set(cv2.CAP_PROP_FRAME_WIDTH, self.stereo_w)
                    c.set(cv2.CAP_PROP_FRAME_HEIGHT, self.stereo_h)
                    c.set(cv2.CAP_PROP_FPS, self.fps)
                    c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    ok, test_frame = c.read()
                    if ok and test_frame is not None and test_frame.shape[1] >= 1280:
                        cap = c
                        break
                    c.release()
            if cap is not None:
                break
            time.sleep(0.5)

        if cap is None:
            raise RuntimeError(
                f"Failed to open ZED 2i camera ({self.device_primary} / {self.device_fallback})"
            )

        self.cap = cap
        for _ in range(warmup_frames):
            self.cap.read()
            time.sleep(0.03)

    def close(self) -> None:
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def read_stereo_frame(self) -> Optional[np.ndarray]:
        if self.cap is None:
            raise RuntimeError("Camera is not opened. Call open() first.")
        ret, stereo = self.cap.read()
        if not ret or stereo is None:
            return None
        self._last_stereo = stereo
        return stereo

    def read_left_frame(self) -> Optional[np.ndarray]:
        stereo = self.read_stereo_frame()
        if stereo is None:
            return None
        w = stereo.shape[1]
        return stereo[:, : w // 2].copy()

    def _detect_markers_gray(self, gray: np.ndarray):
        if self.detector is not None:
            return self.detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)

    def _detect_aruco(
        self,
        left_bgr: np.ndarray,
        standoff_dist_m: float,
        lateral_offset_m: float,
    ) -> Optional[BoxDetection]:
        gray = cv2.cvtColor(left_bgr, cv2.COLOR_BGR2GRAY)
        corners_list, ids, _ = self._detect_markers_gray(gray)

        img_pts = None
        if ids is not None and self.target_id in ids.flatten().tolist():
            idx = ids.flatten().tolist().index(self.target_id)
            img_pts = corners_list[idx].reshape(4, 2).astype(np.float64)
        else:
            # Fast 2x upscale fallback covering handheld & tabletop heights for distant markers
            h_g, w_g = gray.shape
            y_off = int(h_g * 0.10)
            roi = gray[y_off:, :]
            roi_2x = cv2.resize(roi, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
            c2, ids2, _ = self._detect_markers_gray(roi_2x)
            if ids2 is not None and self.target_id in ids2.flatten().tolist():
                idx = ids2.flatten().tolist().index(self.target_id)
                pts = c2[idx].reshape(4, 2).astype(np.float64) / 2.0
                pts[:, 1] += float(y_off)
                img_pts = pts

        if img_pts is None:
            return None

        pnp_flag = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
        best_sol = None
        if hasattr(cv2, "solvePnPGeneric") and pnp_flag == getattr(cv2, "SOLVEPNP_IPPE_SQUARE", -1):
            n_sol, rvecs, tvecs, _errs = cv2.solvePnPGeneric(
                self.obj_points, img_pts, self.K, self.D, flags=pnp_flag
            )
            if n_sol and n_sol > 0:
                candidates = []
                for rv, tv in zip(rvecs, tvecs):
                    p_cam_i = tv.reshape(3)
                    if p_cam_i[2] <= 0.05:
                        continue
                    proj_i, _ = cv2.projectPoints(self.obj_points, rv, tv, self.K, self.D)
                    reproj_i = float(np.linalg.norm(proj_i.reshape(4, 2) - img_pts, axis=1).mean())
                    R_i, _ = cv2.Rodrigues(rv)
                    n_cam_i = R_i[:, 2]
                    if float(np.dot(n_cam_i, -p_cam_i)) < 0.0:
                        n_cam_i = -n_cam_i
                    n_body_i = self.R_body_from_cam @ n_cam_i
                    # Box faces are either vertical (|nz| ~ 0) or horizontal top (|nz| ~ 1).
                    # Ghost IPPE mirror solutions tilt obliquely (~45-55 deg), so minimizing distance to {0, 1}
                    # cleanly disambiguates both front-mounted and top-mounted markers.
                    nz_abs = abs(float(n_body_i[2]))
                    axis_align_err = min(nz_abs, abs(1.0 - nz_abs))
                    candidates.append((reproj_i, axis_align_err, rv, tv, n_cam_i))
                if candidates:
                    min_reproj = min(c[0] for c in candidates)
                    plausible = [c for c in candidates if c[0] <= max(min_reproj * 4.0, min_reproj + 1.5)]
                    best_sol = min(plausible, key=lambda c: c[1])

        if best_sol is not None:
            reproj_err, _nz, rvec, tvec, n_cam = best_sol
            p_cam = tvec.reshape(3)
            R_cam_from_marker, _ = cv2.Rodrigues(rvec)
        else:
            ok, rvec, tvec = cv2.solvePnP(
                self.obj_points, img_pts, self.K, self.D, flags=pnp_flag
            )
            if not ok:
                return None
            proj, _ = cv2.projectPoints(self.obj_points, rvec, tvec, self.K, self.D)
            reproj_err = float(np.linalg.norm(proj.reshape(4, 2) - img_pts, axis=1).mean())
            R_cam_from_marker, _ = cv2.Rodrigues(rvec)
            p_cam = tvec.reshape(3)
            n_cam = R_cam_from_marker[:, 2]
            if float(np.dot(n_cam, -p_cam)) < 0.0:
                n_cam = -n_cam

        pos_body = self.R_body_from_cam @ p_cam + self.t_body_from_cam
        normal_body = self.R_body_from_cam @ n_cam

        # Line-of-sight vector pointing from box back toward robot origin in XY
        los_xy = -pos_body[:2].copy()
        los_norm = float(np.linalg.norm(los_xy))
        los_xy = los_xy / los_norm if los_norm > 1e-6 else np.array([-1.0, 0.0], dtype=np.float64)

        if abs(float(normal_body[2])) >= 0.65:
            # Horizontal (top-mounted) marker: normal points up/down, so pick whichever of the
            # marker's 4 horizontal in-plane axes points closest toward the robot.
            R_body_from_marker = self.R_body_from_cam @ R_cam_from_marker
            ax_x = R_body_from_marker[:2, 0]
            ax_y = R_body_from_marker[:2, 1]
            cand_axes = []
            for a in (ax_x, -ax_x, ax_y, -ax_y):
                an = float(np.linalg.norm(a))
                if an > 1e-6:
                    cand_axes.append(a / an)
            n_xy = max(cand_axes, key=lambda a: float(np.dot(a, los_xy))) if cand_axes else los_xy
        else:
            n_xy = normal_body[:2].copy()
            n_norm = float(np.linalg.norm(n_xy))
            if n_norm < 1e-6:
                n_xy = los_xy
            else:
                n_xy /= n_norm
            # Hard safety guard: front-face normal MUST point toward the robot (never place standoff behind box)
            if float(np.dot(n_xy, los_xy)) < 0.0:
                n_xy = -n_xy

        box_yaw_rad = math.atan2(-n_xy[1], -n_xy[0])
        left_xy = np.array([n_xy[1], -n_xy[0]], dtype=np.float64)
        standoff_xy = pos_body[:2] + standoff_dist_m * n_xy + lateral_offset_m * left_xy

        return BoxDetection(
            marker_id=self.target_id,
            timestamp=time.time(),
            pos_body=pos_body,
            normal_body=normal_body,
            box_yaw_rad=box_yaw_rad,
            standoff_xy=standoff_xy,
            tvec_cam=tvec.reshape(3),
            rvec_cam=rvec.reshape(3),
            corners_px=img_pts,
            reproj_error_px=reproj_err,
            method="aruco",
        )

    def detect_stereo_box(
        self,
        stereo_bgr: np.ndarray,
        standoff_dist_m: float = 0.48,
        lateral_offset_m: float = 0.0,
    ) -> Optional[BoxDetection]:
        if not self.stereo_ready or stereo_bgr is None:
            return None

        raw_w = stereo_bgr.shape[1] // 2
        left_r = cv2.remap(stereo_bgr[:, :raw_w], self.map1_l, self.map2_l, cv2.INTER_LINEAR)
        right_r = cv2.remap(stereo_bgr[:, raw_w:], self.map1_r, self.map2_r, cv2.INTER_LINEAR)

        g_l = cv2.cvtColor(left_r, cv2.COLOR_BGR2GRAY)
        g_r = cv2.cvtColor(right_r, cv2.COLOR_BGR2GRAY)
        disp = self.sgbm.compute(g_l, g_r).astype(np.float32) / 16.0

        ws_x = self.sb_cfg.get("workspace_x_m", [0.35, 3.20])
        ws_y = self.sb_cfg.get("workspace_y_m", [-1.20, 1.20])
        ws_z = self.sb_cfg.get("workspace_z_m", [-1.30, 0.15])

        valid = disp > 2.0
        z_cam = np.where(valid, self.rect_fx * self.baseline_m / np.maximum(disp, 1e-6), np.nan)
        valid &= (z_cam >= 0.30) & (z_cam <= float(ws_x[1]) + 0.5)

        self._last_rect_bgr = left_r
        self._last_depth_m = np.where(valid, z_cam, np.nan)

        pts_rect = np.stack([self._ray_x * z_cam, self._ray_y * z_cam, z_cam], axis=-1)
        pts_body = pts_rect @ self.R_body_from_rect.T + self.t_body_from_rect

        hsv = cv2.cvtColor(left_r, cv2.COLOR_BGR2HSV)
        lab = cv2.cvtColor(left_r, cv2.COLOR_BGR2LAB)
        hsv_lo = np.array(self.sb_cfg.get("hsv_lower", [15, 35, 78]), dtype=np.uint8)
        hsv_hi = np.array(self.sb_cfg.get("hsv_upper", [36, 145, 255]), dtype=np.uint8)
        lab_lo = np.array(self.sb_cfg.get("lab_lower", [78, 114, 139]), dtype=np.uint8)
        lab_hi = np.array(self.sb_cfg.get("lab_upper", [255, 135, 172]), dtype=np.uint8)

        mask_color = cv2.bitwise_and(cv2.inRange(hsv, hsv_lo, hsv_hi), cv2.inRange(lab, lab_lo, lab_hi))
        mask_3d = (
            valid
            & (pts_body[:, :, 0] >= float(ws_x[0]))
            & (pts_body[:, :, 0] <= float(ws_x[1]))
            & (pts_body[:, :, 1] >= float(ws_y[0]))
            & (pts_body[:, :, 1] <= float(ws_y[1]))
            & (pts_body[:, :, 2] >= float(ws_z[0]))
            & (pts_body[:, :, 2] <= float(ws_z[1]))
        )
        mask = cv2.bitwise_and(mask_color, mask_3d.astype(np.uint8) * 255)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)))

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        h_img, w_img = mask.shape
        min_area = float(self.sb_cfg.get("min_area_px", 300))
        min_sol = float(self.sb_cfg.get("min_solidity", 0.60))
        w_lim = self.sb_cfg.get("size_width_m", [0.12, 0.40])
        d_lim = self.sb_cfg.get("size_depth_m", [0.12, 0.45])
        h_lim = self.sb_cfg.get("size_height_m", [0.04, 0.28])
        support_margin = float(self.sb_cfg.get("support_margin_m", 0.020))

        exp_w = float(self.box_dims.get("width_front", 0.225))
        exp_d = float(self.box_dims.get("length_side", 0.267))
        exp_h = float(self.box_dims.get("height", 0.095))

        best = None
        for cnt in contours:
            if cv2.contourArea(cnt) < min_area:
                continue

            c_mask = np.zeros((h_img, w_img), dtype=np.uint8)
            cv2.drawContours(c_mask, [cnt], -1, 255, -1)
            raw_pts = pts_body[(c_mask > 0) & valid]
            if len(raw_pts) < 100:
                continue

            # Estimate local tabletop/support surface strictly beside the candidate (not below table edge)
            x, y, w, h = cv2.boundingRect(cnt)
            ring = np.zeros((h_img, w_img), dtype=np.uint8)
            y_ring0 = max(0, y + int(h * 0.45))
            y_ring1 = min(h_img, y + h)
            x_ring0 = max(0, x - 30)
            x_ring1 = min(w_img, x + w + 30)
            ring[y_ring0:y_ring1, x_ring0:x_ring1] = 255
            ring[cv2.dilate(c_mask, np.ones((7, 7), np.uint8)) > 0] = 0

            med_x_raw = float(np.median(raw_pts[:, 0]))
            ring_pts = pts_body[(ring > 0) & valid]
            ring_near = ring_pts[np.abs(ring_pts[:, 0] - med_x_raw) < 0.25]
            if len(ring_near) >= 30:
                # Filter out points way higher than candidate bottom (e.g. neighbor objects)
                cand_z_low = float(np.percentile(raw_pts[:, 2], 15))
                ring_low = ring_near[ring_near[:, 2] <= cand_z_low + 0.04]
                if len(ring_low) >= 20:
                    z_support = float(np.percentile(ring_low[:, 2], 70))
                else:
                    z_support = float(np.percentile(raw_pts[:, 2], 5))
            else:
                z_support = float(np.percentile(raw_pts[:, 2], 5))

            # Strip flat desk-bleed pixels using 3D height above local support plane
            elevated = (c_mask > 0) & valid & (pts_body[:, :, 2] >= z_support + support_margin)
            num_lbl, lbls, stats, _ = cv2.connectedComponentsWithStats(
                elevated.astype(np.uint8), connectivity=8
            )
            if num_lbl <= 1:
                continue
            best_lbl = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            clean_elev = (lbls == best_lbl).astype(np.uint8) * 255
            if int(stats[best_lbl, cv2.CC_STAT_AREA]) < min_area * 0.5:
                continue

            # Restore bottom strip only inside elevated box X-columns so full front face is kept
            _ys_e, xs_e = np.where(clean_elev > 0)
            col_min, col_max = int(xs_e.min()), int(xs_e.max())
            full_mask = c_mask.copy()
            full_mask[:, :col_min] = 0
            full_mask[:, col_max + 1 :] = 0

            c2s, _ = cv2.findContours(full_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not c2s:
                continue
            cnt2 = max(c2s, key=cv2.contourArea)
            area2 = cv2.contourArea(cnt2)
            if area2 < min_area:
                continue
            hull2 = cv2.convexHull(cnt2)
            hull_area = cv2.contourArea(hull2)
            solidity = area2 / max(hull_area, 1.0)
            if solidity < min_sol:
                continue

            # Use filled convex hull so a white sticker/tape in the middle of the front face doesn't bias Y
            filled_mask = np.zeros_like(full_mask)
            cv2.drawContours(filled_mask, [hull2], -1, 255, -1)
            eroded = cv2.erode(filled_mask, np.ones((3, 3), np.uint8))
            pts = pts_body[(eroded > 0) & valid]
            if len(pts) < 80:
                pts = pts_body[(filled_mask > 0) & valid]
            if len(pts) < 60:
                continue

            med_x = float(np.median(pts[:, 0]))
            inliers = pts[np.abs(pts[:, 0] - med_x) < 0.25]
            if len(inliers) < 60:
                continue

            z_top = float(np.percentile(inliers[:, 2], 96))
            z_bot = min(z_support, float(np.percentile(inliers[:, 2], 5)))
            box_h = z_top - z_bot

            # Extract front vertical face points for robust yaw & front distance
            x_p10 = float(np.percentile(inliers[:, 0], 10))
            front_pts = inliers[(inliers[:, 0] <= x_p10 + 0.045) & (inliers[:, 2] <= z_top - 0.015)]
            if len(front_pts) < 20:
                front_pts = inliers[inliers[:, 0] <= x_p10 + 0.055]

            fxy = front_pts[:, :2]
            if len(fxy) >= 10:
                _, _, vt = np.linalg.svd(fxy - fxy.mean(axis=0), full_matrices=False)
                tangent = vt[0]
                n_xy = np.array([-tangent[1], tangent[0]], dtype=np.float64)
            else:
                n_xy = np.array([-1.0, 0.0], dtype=np.float64)

            box_xy_med = np.median(inliers[:, :2], axis=0)
            if float(np.dot(n_xy, -box_xy_med)) < 0.0:
                n_xy = -n_xy
            n_norm = float(np.linalg.norm(n_xy))
            n_xy = n_xy / n_norm if n_norm > 1e-6 else np.array([-1.0, 0.0], dtype=np.float64)
            tangent = np.array([-n_xy[1], n_xy[0]], dtype=np.float64)

            proj_t = inliers[:, :2] @ tangent
            proj_n = inliers[:, :2] @ n_xy
            width_m = float(np.percentile(proj_t, 97) - np.percentile(proj_t, 3))
            depth_m = float(np.percentile(proj_n, 97) - np.percentile(proj_n, 3))

            if not (
                float(w_lim[0]) <= width_m <= float(w_lim[1])
                and float(d_lim[0]) <= depth_m <= float(d_lim[1])
                and float(h_lim[0]) <= box_h <= float(h_lim[1])
            ):
                continue

            # Size matching score (allow either orientation of length_side vs width_front)
            err_orient1 = abs(width_m - exp_w) + abs(depth_m - exp_d)
            err_orient2 = abs(width_m - exp_d) + abs(depth_m - exp_w)
            size_err = min(err_orient1, err_orient2) + abs(box_h - exp_h)
            score = solidity * 2.0 - size_err * 3.5 - 0.12 * abs(float(box_xy_med[1]))

            if best is None or score > best[0]:
                front_center = np.array(
                    [
                        float(np.median(front_pts[:, 0])),
                        float(np.median(front_pts[:, 1])),
                        0.5 * (z_bot + z_top),
                    ],
                    dtype=np.float64,
                )
                center_body = np.array(
                    [
                        float(np.median(inliers[:, 0])),
                        float(np.median(inliers[:, 1])),
                        0.5 * (z_bot + z_top),
                    ],
                    dtype=np.float64,
                )
                normal_body = np.array([n_xy[0], n_xy[1], 0.0], dtype=np.float64)
                box_yaw_rad = math.atan2(-n_xy[1], -n_xy[0])
                left_xy = np.array([n_xy[1], -n_xy[0]], dtype=np.float64)
                standoff_xy = front_center[:2] + standoff_dist_m * n_xy + lateral_offset_m * left_xy
                bbox = cv2.boundingRect(cnt2)
                best = (
                    score,
                    BoxDetection(
                        marker_id=-1,
                        timestamp=time.time(),
                        pos_body=front_center,
                        normal_body=normal_body,
                        box_yaw_rad=box_yaw_rad,
                        standoff_xy=standoff_xy,
                        tvec_cam=np.zeros(3, dtype=np.float64),
                        rvec_cam=np.zeros(3, dtype=np.float64),
                        corners_px=np.zeros((4, 2), dtype=np.float64),
                        reproj_error_px=0.0,
                        method="stereo_box",
                        center_body=center_body,
                        box_size_m=(width_m, depth_m, box_h),
                        bbox_px=bbox,
                        contour_px=cnt2,
                        support_z_m=z_support,
                        rect_bgr=left_r,
                        depth_m=self._last_depth_m,
                    ),
                )

        return best[1] if best is not None else None

    def detect_in_frame(
        self,
        left_bgr: np.ndarray,
        standoff_dist_m: float = 0.48,
        lateral_offset_m: float = 0.0,
        stereo_bgr: Optional[np.ndarray] = None,
    ) -> Optional[BoxDetection]:
        if self.mode in ("auto", "aruco"):
            det = self._detect_aruco(left_bgr, standoff_dist_m, lateral_offset_m)
            if det is not None or self.mode == "aruco":
                return det

        sbs = stereo_bgr if stereo_bgr is not None else self._last_stereo
        if sbs is not None and self.stereo_ready:
            return self.detect_stereo_box(sbs, standoff_dist_m, lateral_offset_m)
        return None

    def _project_body_to_rect(self, p_body: np.ndarray) -> Optional[Tuple[int, int]]:
        p_rect = (p_body - self.t_body_from_rect) @ self.R_body_from_rect
        if p_rect[2] <= 0.05:
            return None
        u = int(round(self.rect_fx * p_rect[0] / p_rect[2] + self.rect_cx))
        v = int(round(self.rect_fy * p_rect[1] / p_rect[2] + self.rect_cy))
        return (u, v)

    def annotate(self, left_bgr: np.ndarray, det: Optional[BoxDetection]) -> np.ndarray:
        if det is None:
            vis = left_bgr.copy()
            overlay = vis.copy()
            cv2.rectangle(overlay, (0, 0), (vis.shape[1], 56), (0, 0, 0), -1)
            vis = cv2.addWeighted(overlay, 0.55, vis, 0.45, 0)
            cv2.putText(
                vis,
                f"BOX ({self.mode}): NOT FOUND",
                (20, 38),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.9,
                (0, 80, 255),
                2,
            )
            return vis

        if det.method == "aruco":
            vis = left_bgr.copy()
            pts = det.corners_px.astype(np.int32).reshape((-1, 1, 2))
            cv2.polylines(vis, [pts], True, (0, 255, 0), 2)
            if hasattr(cv2, "drawFrameAxes"):
                cv2.drawFrameAxes(
                    vis, self.K, self.D, det.rvec_cam, det.tvec_cam, self.marker_size_m * 0.7
                )
            lines = [
                f"[ARUCO] ID={det.marker_id} reproj={det.reproj_error_px:.2f}px",
                f"Box body (m): X={det.pos_body[0]:+.3f} (fwd) Y={det.pos_body[1]:+.3f} (left) Z={det.pos_body[2]:+.3f}",
                f"Standoff err: dX={det.standoff_xy[0]:+.3f}m dY={det.standoff_xy[1]:+.3f}m yaw={math.degrees(det.box_yaw_rad):+.1f}deg",
            ]
            overlay = vis.copy()
            cv2.rectangle(overlay, (0, 0), (vis.shape[1], 118), (0, 0, 0), -1)
            vis = cv2.addWeighted(overlay, 0.55, vis, 0.45, 0)
            for i, text in enumerate(lines):
                cv2.putText(
                    vis, text, (20, 34 + i * 32), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2
                )
            return vis

        # Stereo 3D box visualization rendered cleanly at 1280x720
        base = det.rect_bgr if det.rect_bgr is not None else left_bgr
        scale_x = 1280.0 / base.shape[1]
        scale_y = 720.0 / base.shape[0]
        vis = cv2.resize(base, (1280, 720), interpolation=cv2.INTER_LINEAR)

        if det.contour_px is not None:
            cnt_hi = det.contour_px.astype(np.float64).copy()
            cnt_hi[:, :, 0] *= scale_x
            cnt_hi[:, :, 1] *= scale_y
            cv2.drawContours(vis, [cnt_hi.astype(np.int32)], -1, (0, 255, 255), 2)

        if det.bbox_px is not None:
            x, y, w, h = det.bbox_px
            x1, y1 = int(round(x * scale_x)), int(round(y * scale_y))
            x2, y2 = int(round((x + w) * scale_x)), int(round((y + h) * scale_y))
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 3)
            cv2.putText(
                vis,
                f"BOX {det.pos_body[0]:.2f}m",
                (x1, max(24, y1 - 10)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.75,
                (0, 255, 0),
                2,
            )

        pt_c = self._project_body_to_rect(det.pos_body)
        if pt_c is not None:
            uc, vc = int(round(pt_c[0] * scale_x)), int(round(pt_c[1] * scale_y))
            cv2.circle(vis, (uc, vc), 7, (0, 0, 255), -1)
            p_tip = det.pos_body + det.normal_body * 0.20
            pt_t = self._project_body_to_rect(p_tip)
            if pt_t is not None:
                ut, vt = int(round(pt_t[0] * scale_x)), int(round(pt_t[1] * scale_y))
                cv2.arrowedLine(vis, (uc, vc), (ut, vt), (255, 140, 0), 3, tipLength=0.25)

        # Subtle depth thumbnail inset in bottom-right corner
        if det.depth_m is not None:
            d = det.depth_m
            d_norm = np.clip((3.0 - np.nan_to_num(d, nan=3.0)) / 2.6, 0.0, 1.0)
            d_u8 = (d_norm * 255).astype(np.uint8)
            d_color = cv2.applyColorMap(d_u8, cv2.COLORMAP_TURBO)
            d_color[np.isnan(d)] = (20, 20, 20)
            thumb = cv2.resize(d_color, (320, 180), interpolation=cv2.INTER_NEAREST)
            cv2.rectangle(thumb, (0, 0), (319, 179), (220, 220, 220), 1)
            cv2.putText(thumb, "ZED 2i Stereo Depth", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            vis[720 - 180 - 14 : 720 - 14, 1280 - 320 - 14 : 1280 - 14] = thumb

        w_cm, d_cm, h_cm = (s * 100.0 for s in det.box_size_m) if det.box_size_m else (0.0, 0.0, 0.0)
        lines = [
            f"[STEREO_BOX] Front body: X={det.pos_body[0]:+.3f}m (fwd)  Y={det.pos_body[1]:+.3f}m (left)  Z={det.pos_body[2]:+.3f}m",
            f"3D Size (WxDxH): {w_cm:.1f} x {d_cm:.1f} x {h_cm:.1f} cm  |  Yaw: {math.degrees(det.box_yaw_rad):+.1f} deg",
            f"Standoff err: dX={det.standoff_xy[0]:+.3f}m  dY={det.standoff_xy[1]:+.3f}m  (support Z={det.support_z_m:+.3f}m)",
        ]
        overlay = vis.copy()
        cv2.rectangle(overlay, (0, 0), (vis.shape[1], 116), (0, 0, 0), -1)
        vis = cv2.addWeighted(overlay, 0.62, vis, 0.38, 0)
        colors = [(0, 255, 0), (0, 255, 255), (255, 220, 120)]
        for i, (text, col) in enumerate(zip(lines, colors)):
            cv2.putText(vis, text, (20, 34 + i * 32), cv2.FONT_HERSHEY_SIMPLEX, 0.72, col, 2)
        return vis
