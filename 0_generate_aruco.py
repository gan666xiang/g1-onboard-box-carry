#!/usr/bin/env python3
"""Generate an exact-scale 300-DPI printable A4 ArUco sheet (ID 0, DICT_4X4_50, 70mm black / 90mm cut box).

Supports single or tiled multi-copy layout on one A4 sheet (210mm x 297mm):
- Default 2x3 grid = 6 markers per A4 page (each 90mm x 90mm cut box, 70mm x 70mm black square, 10mm white quiet border)
- Fits comfortably inside standard printer margins (12mm left/right, 12mm top, 15mm bottom) with a 0-10cm verification ruler
- Exports both 300-DPI PNG (with pHYs DPI metadata) and exact 1:1 A4 PDF for reliable 100% printing.
"""

import argparse
from pathlib import Path
import struct
import zlib

import numpy as np


def _write_png_with_dpi(path: Path, gray: np.ndarray, dpi: int = 300) -> None:
    """Write an 8-bit grayscale PNG with an explicit pHYs DPI chunk so printers respect 100% scale."""
    h, w = gray.shape
    raw = b"".join(b"\x00" + gray[y].tobytes() for y in range(h))

    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0)
    ppm = int(round(dpi / 0.0254))
    phys = struct.pack(">IIB", ppm, ppm, 1)
    idat = zlib.compress(raw, level=9)

    png = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", ihdr)
        + chunk(b"pHYs", phys)
        + chunk(b"IDAT", idat)
        + chunk(b"IEND", b"")
    )
    path.write_bytes(png)


def _write_a4_pdf(path: Path, gray: np.ndarray, width_mm: float = 210.0, height_mm: float = 297.0) -> None:
    """Write a minimal spec-compliant 1-page PDF placing the grayscale image at exact physical mm size."""
    h, w = gray.shape
    w_pt = width_mm * 72.0 / 25.4
    h_pt = height_mm * 72.0 / 25.4
    img_stream = zlib.compress(gray.tobytes(), level=9)
    content = f"q\n{w_pt:.4f} 0 0 {h_pt:.4f} 0 0 cm\n/Im0 Do\nQ\n".encode("ascii")

    objects = [
        b"1 0 obj\n<< /Type /Catalog /Pages 2 0 R >>\nendobj\n",
        b"2 0 obj\n<< /Type /Pages /Kids [3 0 R] /Count 1 >>\nendobj\n",
        (
            f"3 0 obj\n<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {w_pt:.4f} {h_pt:.4f}] "
            f"/Resources << /XObject << /Im0 4 0 R >> >> /Contents 5 0 R >>\nendobj\n"
        ).encode("ascii"),
        (
            f"4 0 obj\n<< /Type /XObject /Subtype /Image /Width {w} /Height {h} "
            f"/ColorSpace /DeviceGray /BitsPerComponent 8 /Filter /FlateDecode "
            f"/Length {len(img_stream)} >>\nstream\n"
        ).encode("ascii")
        + img_stream
        + b"\nendstream\nendobj\n",
        (
            f"5 0 obj\n<< /Length {len(content)} >>\nstream\n"
        ).encode("ascii")
        + content
        + b"endstream\nendobj\n",
    ]

    buf = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offsets = [0]
    for obj in objects:
        offsets.append(len(buf))
        buf.extend(obj)

    xref_pos = len(buf)
    buf.extend(f"xref\n0 {len(objects) + 1}\n".encode("ascii"))
    buf.extend(b"0000000000 65535 f \n")
    for off in offsets[1:]:
        buf.extend(f"{off:010d} 00000 n \n".encode("ascii"))
    buf.extend(
        f"trailer\n<< /Size {len(objects) + 1} /Root 1 0 R >>\nstartxref\n{xref_pos}\n%%EOF\n".encode("ascii")
    )
    path.write_bytes(bytes(buf))


def _draw_dashed_rect(img: np.ndarray, x0: int, y0: int, x1: int, y1: int, color: int = 165, thickness: int = 2, dash: int = 18, gap: int = 12) -> None:
    import cv2

    # Top and bottom edges
    for y in (y0, y1):
        x = x0
        while x < x1:
            cv2.line(img, (x, y), (min(x + dash, x1), y), color, thickness)
            x += dash + gap
    # Left and right edges
    for x in (x0, x1):
        y = y0
        while y < y1:
            cv2.line(img, (x, y), (x, min(y + dash, y1)), color, thickness)
            y += dash + gap


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--id", type=int, default=0, help="ArUco marker ID (default: 0)")
    parser.add_argument("--size-mm", type=float, default=70.0, help="Black square width/height in mm (default: 70)")
    parser.add_argument("--border-mm", type=float, default=10.0, help="White quiet-zone border in mm (default: 10)")
    parser.add_argument("--cols", type=int, default=2, help="Number of marker columns on A4 (default: 2)")
    parser.add_argument("--rows", type=int, default=3, help="Number of marker rows on A4 (default: 3)")
    parser.add_argument("--col-gap-mm", type=float, default=6.0, help="Horizontal gap between columns in mm (default: 6)")
    parser.add_argument("--row-gap-mm", type=float, default=0.0, help="Vertical gap between rows in mm (default: 0, shared cut line)")
    parser.add_argument("--dpi", type=int, default=300, help="Print DPI (default: 300)")
    parser.add_argument(
        "--out",
        type=Path,
        default=Path(__file__).resolve().parent / "aruco_id0_70mm_A4_6up.png",
        help="Output PNG path",
    )
    parser.add_argument(
        "--pdf",
        type=Path,
        default=None,
        help="Output exact-scale A4 PDF path (defaults to same stem as --out with .pdf)",
    )
    args = parser.parse_args()

    import cv2

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    px_per_mm = args.dpi / 25.4
    marker_px = int(round(args.size_mm * px_per_mm))
    border_px = int(round(args.border_mm * px_per_mm))
    tile_mm = args.size_mm + 2.0 * args.border_mm
    tile_px = marker_px + 2 * border_px

    if hasattr(cv2.aruco, "generateImageMarker"):
        marker = cv2.aruco.generateImageMarker(aruco_dict, args.id, marker_px)
    else:
        marker = cv2.aruco.drawMarker(aruco_dict, args.id, marker_px)

    a4_w_mm, a4_h_mm = 210.0, 297.0
    a4_w = int(round(a4_w_mm * px_per_mm))
    a4_h = int(round(a4_h_mm * px_per_mm))
    canvas = np.full((a4_h, a4_w), 255, dtype=np.uint8)

    col_gap_px = int(round(args.col_gap_mm * px_per_mm))
    row_gap_px = int(round(args.row_gap_mm * px_per_mm))
    grid_w_px = args.cols * tile_px + (args.cols - 1) * col_gap_px
    grid_h_px = args.rows * tile_px + (args.rows - 1) * row_gap_px

    if grid_w_px > a4_w or grid_h_px > a4_h:
        raise ValueError(
            f"Grid ({args.cols}x{args.rows} of {tile_mm:.1f}mm) exceeds A4 size ({a4_w_mm}x{a4_h_mm}mm)"
        )

    start_x = (a4_w - grid_w_px) // 2
    # Slightly shift up by 1.5mm to leave comfortable room for bottom 0-10cm verification ruler
    start_y = max(int(round(11.0 * px_per_mm)), (a4_h - grid_h_px) // 2 - int(round(1.5 * px_per_mm)))

    count = args.cols * args.rows
    header = (
        f"Unitree G1 ArUco DICT_4X4_50 ID={args.id} (x{count}) | "
        f"Black={args.size_mm:.0f}mm, Cut={tile_mm:.0f}mm | Print A4 100% Actual Size"
    )
    (tw, _th), _ = cv2.getTextSize(header, cv2.FONT_HERSHEY_SIMPLEX, 0.82, 2)
    cv2.putText(
        canvas,
        header,
        ((a4_w - tw) // 2, int(round(8.2 * px_per_mm))),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.82,
        60,
        2,
    )

    for r in range(args.rows):
        for c in range(args.cols):
            x0 = start_x + c * (tile_px + col_gap_px)
            y0 = start_y + r * (tile_px + row_gap_px)
            mx0 = x0 + border_px
            my0 = y0 + border_px
            canvas[my0 : my0 + marker_px, mx0 : mx0 + marker_px] = marker
            _draw_dashed_rect(canvas, x0, y0, x0 + tile_px, y0 + tile_px, color=160, thickness=2)

            # Subtle UP marker strictly near top cut line (leaves >7.4mm pure white quiet zone above black square)
            up_txt = "^ UP"
            (uw, _uh), _ = cv2.getTextSize(up_txt, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
            cv2.putText(
                canvas,
                up_txt,
                (x0 + (tile_px - uw) // 2, y0 + int(round(2.3 * px_per_mm))),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                130,
                2,
            )

    # Bottom 0-10cm scale verification ruler
    ry = start_y + grid_h_px + int(round(4.5 * px_per_mm))
    ruler_px = int(round(100.0 * px_per_mm))
    rx0 = (a4_w - ruler_px) // 2
    cv2.line(canvas, (rx0, ry), (rx0 + ruler_px, ry), 0, 3)
    for cm in range(11):
        tx = rx0 + int(round(cm * 10.0 * px_per_mm))
        tick_h = 20 if cm % 5 == 0 else 12
        cv2.line(canvas, (tx, ry - tick_h), (tx, ry + tick_h), 0, 2)
        cv2.putText(
            canvas,
            f"{cm}cm" if cm == 10 else str(cm),
            (tx - 10, ry + 48),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.72,
            0,
            2,
        )

    _write_png_with_dpi(args.out, canvas, dpi=args.dpi)
    pdf_path = args.pdf if args.pdf is not None else args.out.with_suffix(".pdf")
    _write_a4_pdf(pdf_path, canvas, width_mm=a4_w_mm, height_mm=a4_h_mm)
    print(
        f"Saved {count}-up A4 marker sheet ({args.cols}x{args.rows}, tile={tile_mm:.1f}mm, black={args.size_mm:.1f}mm):\n"
        f"  PNG: {args.out}\n"
        f"  PDF: {pdf_path}"
    )


if __name__ == "__main__":
    main()
