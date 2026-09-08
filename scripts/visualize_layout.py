#!/usr/bin/env python3
"""
AprilTag array layout visualization & printable sheet generator.

Reads tag_config.txt, generates two outputs:
  1) tag_layout_visualization.png   - annotated layout with axes/grid/labels
  2) tag_layout_printable.png       - 300 DPI printable sheet (A4), tags only, no text overlap

Usage:
  python visualize_layout.py              # both outputs
  python visualize_layout.py --preview    # show preview window
"""

import os
import math
import argparse
import numpy as np
import cv2

# ---------------------------------------------------------------------------
# 1. Read config
# ---------------------------------------------------------------------------

def read_tag_config(path="config/tag_config.txt"):
    tags = []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.split("#")[0].strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) < 8:
                continue
            tags.append({
                "id": int(parts[0]),
                "tag_size": float(parts[1]),
                "x": float(parts[2]),
                "y": float(parts[3]),
                "z": float(parts[4]),
                "roll": float(parts[5]),
                "pitch": float(parts[6]),
                "yaw": float(parts[7]),
            })
    return tags


# ---------------------------------------------------------------------------
# 2. Generate real AprilTag marker image
# ---------------------------------------------------------------------------

_dict_cache = None


def _get_dict():
    global _dict_cache
    if _dict_cache is None:
        _dict_cache = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36H11)
    return _dict_cache


def generate_tag_image(tag_id, pixel_size):
    """Render a real tag36h11 as an 8-bit grayscale image."""
    marker = cv2.aruco.generateImageMarker(_get_dict(), tag_id, pixel_size)
    return marker


# ---------------------------------------------------------------------------
# 3. Preview / annotated layout
# ---------------------------------------------------------------------------

def build_preview(tags, margin=80):
    """Annotated top-down view with grid, axes, ID labels."""
    xs = [t["x"] for t in tags]
    ys = [t["y"] for t in tags]
    half = [t["tag_size"] / 2 for t in tags]

    x_min = min(x - s for x, s in zip(xs, half))
    x_max = max(x + s for x, s in zip(xs, half))
    y_min = min(y - s for y, s in zip(ys, half))
    y_max = max(y + s for y, s in zip(ys, half))

    extent = max(x_max - x_min, y_max - y_min)
    scale = max(400, min(1200, int(800 / max(extent, 0.5))))

    W = int(extent * scale + 2 * margin)
    H = W  # square

    canvas = np.ones((H, W, 3), dtype=np.uint8) * 255

    def to_px(wx, wy):
        cx = margin + (wx - x_min) * scale
        cy = margin + (y_max - wy) * scale  # flip Y
        return int(cx), int(cy)

    # Grid (10 cm)
    grid = 0.1
    gx = math.floor(x_min / grid) * grid
    while gx <= x_max:
        px, _ = to_px(gx, 0)
        cv2.line(canvas, (px, 0), (px, H), (233, 233, 233), 1)
        gx += grid
    gy = math.floor(y_min / grid) * grid
    while gy <= y_max:
        _, py = to_px(0, gy)
        cv2.line(canvas, (0, py), (W, py), (233, 233, 233), 1)
        gy += grid

    # Origin cross
    ox, oy = to_px(0, 0)
    cv2.line(canvas, (ox - 20, oy), (ox + 20, oy), (180, 180, 180), 2)
    cv2.line(canvas, (ox, oy - 20), (ox, oy + 20), (180, 180, 180), 2)
    cv2.circle(canvas, (ox, oy), 4, (120, 120, 120), -1)

    # Axes (wall convention: X=right, Y=up)
    axl = int(0.2 * scale)
    ax_x = (ox + axl, oy)  # X points RIGHT in image
    cv2.arrowedLine(canvas, (ox, oy), ax_x, (0, 0, 255), 3, tipLength=0.25)
    cv2.putText(canvas, "X (right)", (ax_x[0] + 6, ax_x[1] + 6),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
    ax_y = (ox, oy - axl)  # Y points UP in image
    cv2.arrowedLine(canvas, (ox, oy), ax_y, (0, 150, 0), 3, tipLength=0.25)
    cv2.putText(canvas, "Y (up)", (ax_y[0] + 6, ax_y[1] + 6),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 150, 0), 2)

    # Tags
    for tag in tags:
        ts = tag["tag_size"]
        px, py = to_px(tag["x"], tag["y"])
        half_px = max(int(ts * scale) // 2, 4)

        gray = generate_tag_image(tag["id"], half_px * 2)
        rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        x1, y1 = px - half_px, py - half_px
        x2, y2 = x1 + half_px * 2, y1 + half_px * 2
        # Clip
        x1c, y1c = max(0, x1), max(0, y1)
        x2c, y2c = min(W, x2), min(H, y2)
        sx, sy = x1c - x1, y1c - y1
        ex, ey = sx + (x2c - x1c), sy + (y2c - y1c)
        if ex > sx and ey > sy:
            canvas[y1c:y2c, x1c:x2c] = rgb[sy:ey, sx:ex]

        cv2.rectangle(canvas, (x1, y1), (x2, y2), (50, 50, 50), 1)

        # ID label BELOW tag (outside tag area)
        label = f"ID{tag['id']} ({ts*100:.0f}cm)"
        fs = max(0.3, min(0.55, half_px / 60))
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, fs, 1)
        lx = px - tw // 2
        ly = y1 + half_px * 2 + th + 6
        cv2.rectangle(canvas, (lx - 3, ly - th - 3), (lx + tw + 3, ly + 3),
                      (255, 255, 255), -1)
        cv2.putText(canvas, label, (lx, ly), cv2.FONT_HERSHEY_SIMPLEX, fs,
                    (0, 0, 0), 1)

    # Title
    title = f"AprilTag Wall Array  |  {len(tags)} tags  |  0.1 m grid  |  X=right  Y=up"
    cv2.putText(canvas, title, (W // 2 - 280, 35),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (60, 60, 60), 2)

    return canvas


# ---------------------------------------------------------------------------
# 4. Printable sheet (A4, 300 DPI, no text or graphics on tag area)
# ---------------------------------------------------------------------------

def build_printable(tags, dpi=300, page_mm=(210, 297)):
    """
    Create a print-ready image of the tag array.

    - Tags are placed at real-world coordinates, scaled to fit A4
    - All text labels are safely outside the tag bounding boxes
    - Includes crop marks, scale bar, alignment targets
    - Saved at 'dpi' resolution

    Returns (BGR image, scale_factor).
    """
    # Physical extent of the tag array
    xs = [t["x"] for t in tags]
    ys = [t["y"] for t in tags]
    half = [t["tag_size"] / 2 for t in tags]

    x_min = min(x - s for x, s in zip(xs, half))
    x_max = max(x + s for x, s in zip(xs, half))
    y_min = min(y - s for y, s in zip(ys, half))
    y_max = max(y + s for y, s in zip(ys, half))

    extent_m = max(x_max - x_min, y_max - y_min)

    # A4 printable area (margin 12 mm)
    margin_mm = 12
    printable_w_mm = page_mm[0] - 2 * margin_mm   # landscape? no, we use portrait or auto-fit
    printable_h_mm = page_mm[1] - 2 * margin_mm

    # Decide orientation based on layout shape
    phys_w = x_max - x_min
    phys_h = y_max - y_min
    aspect = phys_w / phys_h

    if aspect > 1:
        # wider than tall -> landscape
        pw_mm, ph_mm = printable_h_mm, printable_w_mm  # swapped
    else:
        pw_mm, ph_mm = printable_w_mm, printable_h_mm

    # Scale to fit within printable area (leaving room for labels)
    label_budget_mm = 8  # reserve 8 mm at edges for ID labels
    usable_w_mm = pw_mm - 2 * label_budget_mm
    usable_h_mm = ph_mm - 2 * label_budget_mm

    mm_per_m = min(usable_w_mm / phys_w, usable_h_mm / phys_h)

    # Pixel dimensions
    px_per_mm = dpi / 25.4
    scale = mm_per_m * px_per_mm  # pixels per real meter

    # Canvas size (pixels), keeping it square-ish around the layout
    array_w_px = int(phys_w * scale)
    array_h_px = int(phys_h * scale)

    # Margins for labels + crop marks
    lm = int(12 * px_per_mm)   # left margin
    rm = int(12 * px_per_mm)   # right
    tm = int(12 * px_per_mm)   # top
    bm = int(30 * px_per_mm)   # bottom (extra for scale bar + legend)

    canvas_w = array_w_px + lm + rm
    canvas_h = array_h_px + tm + bm

    # Center the array on canvas
    offset_x = lm + max(0, (canvas_w - array_w_px) // 2 - lm)
    offset_y = tm + max(0, (canvas_h - array_h_px) // 2 - tm)

    def to_px(wx, wy):
        """Physical (wx, wy) -> pixel on canvas."""
        cx = offset_x + (wx - x_min) * scale
        cy = offset_y + (y_max - wy) * scale  # flip Y for image coords
        return int(cx), int(cy)

    canvas = np.ones((canvas_h, canvas_w, 3), dtype=np.uint8) * 255

    # ── Draw crop marks at corners ──
    crop = 10  # px extension
    corners = [
        (lm, tm), (canvas_w - rm, tm),
        (lm, canvas_h - bm), (canvas_w - rm, canvas_h - bm),
    ]
    for cx_, cy_ in corners:
        for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            x1 = cx_ + dx * crop if dx != 0 else cx_ - crop
            y1 = cy_ + dy * crop if dy != 0 else cy_ - crop
            x2 = cx_ + dx * crop if dx != 0 else cx_ + crop
            y2 = cy_ + dy * crop if dy != 0 else cy_ + crop
            cv2.line(canvas, (x1, y1), (x2, y2), (0, 0, 0), 1)

    # ── Draw alignment targets at corners (cross-in-circle) ──
    for tag in [tags[0], tags[-1]]:
        # Actually, draw this near the array corners
        for cx_, cy_ in corners:
            cv2.circle(canvas, (cx_ + 3, cy_ + 3), 3, (0, 0, 0), 1)
            cv2.line(canvas, (cx_ - 2, cy_ + 3), (cx_ + 8, cy_ + 3), (0, 0, 0), 1)
            cv2.line(canvas, (cx_ + 3, cy_ - 2), (cx_ + 3, cy_ + 8), (0, 0, 0), 1)

    # ── Draw tags ──
    for tag in tags:
        ts = tag["tag_size"]
        px, py = to_px(tag["x"], tag["y"])
        half_px = max(int(ts * scale) // 2, 4)
        diag = half_px * 2

        gray = generate_tag_image(tag["id"], diag)
        rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        x1, y1 = px - half_px, py - half_px
        x2, y2 = x1 + diag, y1 + diag
        x1c, y1c = max(0, x1), max(0, y1)
        x2c, y2c = min(canvas_w, x2), min(canvas_h, y2)
        sx, sy = x1c - x1, y1c - y1
        ex, ey = sx + (x2c - x1c), sy + (y2c - y1c)
        if ex > sx and ey > sy:
            canvas[y1c:y2c, x1c:x2c] = rgb[sy:ey, sx:ex]

        # Thin cut line around each tag
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 0, 0), 1)

        # ID label: placed to the RIGHT of the tag (aligned to tag top edge)
        # so it NEVER overlaps the tag pattern
        label = f"ID{tag['id']}"
        fs = max(1.0, half_px / 50)
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, fs, 2)
        gap = 6

        label_x = x2 + gap
        label_y = y1 + th + 2

        # Only draw label if within canvas
        if label_x + tw < canvas_w - 5:
            cv2.rectangle(canvas,
                          (label_x - 2, label_y - th - 2),
                          (label_x + tw + 2, label_y + 2),
                          (255, 255, 255), -1)
            cv2.putText(canvas, label, (label_x, label_y),
                        cv2.FONT_HERSHEY_SIMPLEX, fs, (0, 0, 0), 2)

            # Tag size below ID
            sz_label = f"{ts*100:.0f}cm"
            fs2 = max(0.6, half_px / 70)
            (sw, sh), _ = cv2.getTextSize(sz_label, cv2.FONT_HERSHEY_SIMPLEX, fs2, 1)
            sy2 = label_y + sh + 4
            cv2.rectangle(canvas,
                          (label_x - 2, sy2 - sh - 2),
                          (label_x + sw + 2, sy2 + 2),
                          (255, 255, 255), -1)
            cv2.putText(canvas, sz_label, (label_x, sy2),
                        cv2.FONT_HERSHEY_SIMPLEX, fs2, (80, 80, 80), 1)

    # ── Scale bar (20 cm) ──
    sb_real_m = 0.20
    sb_px = int(sb_real_m * scale)
    sb_x = lm
    sb_y = canvas_h - bm + int(10 * px_per_mm)
    cv2.line(canvas, (sb_x, sb_y), (sb_x + sb_px, sb_y), (0, 0, 0), 3)
    cv2.line(canvas, (sb_x, sb_y - 4), (sb_x, sb_y + 4), (0, 0, 0), 2)
    cv2.line(canvas, (sb_x + sb_px, sb_y - 4), (sb_x + sb_px, sb_y + 4), (0, 0, 0), 2)
    cv2.putText(canvas, "20 cm", (sb_x + sb_px // 2 - 20, sb_y - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)

    # Info line
    info = f"AprilTag 36h11 array  |  {len(tags)} tags  |  Scale: 1:{1000/mm_per_m:.0f}"
    cv2.putText(canvas, info, (sb_x, sb_y + 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (100, 100, 100), 1)

    return canvas, scale / px_per_mm  # image + mm_per_m scale factor


# ---------------------------------------------------------------------------
# 5. Main
# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--preview", action="store_true", help="Show preview window")
    args = ap.parse_args()

    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_dir = os.path.normpath(os.path.join(script_dir, ".."))
    config_path = os.path.join(project_dir, "config", "tag_config.txt")

    if not os.path.exists(config_path):
        print(f"[ERROR] Config not found: {config_path}")
        return

    tags = read_tag_config(config_path)
    if not tags:
        print("[ERROR] No tags loaded.")
        return

    # Output directory for layout images
    output_dir = os.path.join(project_dir, "output", "layout")
    os.makedirs(output_dir, exist_ok=True)

    # ── 1. Preview / annotated view ──
    preview = build_preview(tags)
    prev_path = os.path.join(output_dir, "tag_layout_visualization.png")
    cv2.imwrite(prev_path, preview)
    print(f"[OK] Preview: {prev_path}")

    # ── 2. Printable sheet ──
    printable, m_per_mm = build_printable(tags, dpi=300)
    print_path = os.path.join(output_dir, "tag_layout_printable.png")
    cv2.imwrite(print_path, printable)
    h, w = printable.shape[:2]
    print(f"[OK] Printable: {print_path} ({w}x{h} px @ 300 DPI = {w/300*25.4:.0f}x{h/300*25.4:.0f} mm)")
    print(f"[OK] Scale: 1:{1000/m_per_mm:.0f}  ({m_per_mm*10:.1f} mm per 1 cm on page)")

    # ── Show preview (optional) ──
    if args.preview:
        cv2.namedWindow("AprilTag Preview", cv2.WINDOW_NORMAL)
        cv2.imshow("AprilTag Preview", preview)
        print("[INFO] Press any key to exit.")
        cv2.waitKey(0)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
