"""Standalone single-file YOLO dataset capture tool for MaixCAM / MaixCAM Pro.

Zero local imports — safe to run directly as a single file in MaixVision
(even when MaixVision copies it to /tmp/maixpy_run/main.py).

Saved layout on device:
  /root/rescue_dataset/pos/{far|near}_{ts_ms}_{seq:04d}.jpg
  /root/rescue_dataset/neg/{far|near}_{ts_ms}_{seq:04d}.jpg

Right-side touchscreen buttons:
  MODE:NEG / POS    - switch between negative and positive save folders
  FAR 640 / NEAR 320- switch pitch tag & save resolution (FAR=640x480, NEAR=320x224)
  SHOT              - save one clean raw frame immediately (green border flash)
  AUTO:OFF/2HZ      - toggle continuous capture every 0.5 s
  UNDO              - delete the most recently saved image in this session
"""
from __future__ import annotations

from pathlib import Path
import time

# ---- Quick user settings ----
FAR_W, FAR_H = 640, 480     # High-res for distant targets (VIEW:FAR)
NEAR_W, NEAR_H = 320, 224   # NPU-native size for close-up corral/ramp (VIEW:NEAR)
CAM_W, CAM_H = max(FAR_W, NEAR_W), max(FAR_H, NEAR_H)
AUTO_INTERVAL_S = 0.5
SAVE_BASE_DIR = Path("/root/rescue_dataset")


def _count_jpgs(directory: Path) -> int:
    return sum(1 for _ in directory.glob("*.jpg"))


def run_capture(
    base_dir: Path = SAVE_BASE_DIR,
    far_size: tuple[int, int] = (FAR_W, FAR_H),
    near_size: tuple[int, int] = (NEAR_W, NEAR_H),
    auto_interval_s: float = AUTO_INTERVAL_S,
) -> None:
    from maix import app, camera, display, image, touchscreen

    pos_dir = base_dir / "pos"
    neg_dir = base_dir / "neg"
    pos_dir.mkdir(parents=True, exist_ok=True)
    neg_dir.mkdir(parents=True, exist_ok=True)

    cam_w = max(far_size[0], near_size[0])
    cam_h = max(far_size[1], near_size[1])
    # Open camera once at high resolution so toggling FAR/NEAR never stalls or glitches VI/VPSS.
    cam = camera.Camera(cam_w, cam_h)
    disp = display.Display()
    ts = touchscreen.TouchScreen()

    dw, dh = disp.width(), disp.height()
    panel_w = max(148, int(dw * 0.27))
    px = dw - panel_w
    top_h = 38
    pad = 8
    btn_h = max(44, (dh - top_h - 6 * pad) // 5)
    bw = panel_w - 2 * pad

    buttons = (
        ("kind", px + pad, top_h + pad, bw, btn_h),
        ("view", px + pad, top_h + 2 * pad + btn_h, bw, btn_h),
        ("shot", px + pad, top_h + 3 * pad + 2 * btn_h, bw, btn_h),
        ("auto", px + pad, top_h + 4 * pad + 3 * btn_h, bw, btn_h),
        ("undo", px + pad, top_h + 5 * pad + 4 * btn_h, bw, btn_h),
    )

    c_white = image.Color.from_rgb(245, 245, 245)
    c_bg = image.Color.from_rgb(22, 26, 34)
    c_green = image.Color.from_rgb(38, 175, 86)
    c_blue = image.Color.from_rgb(38, 110, 235)
    c_amber = image.Color.from_rgb(225, 152, 24)
    c_red = image.Color.from_rgb(205, 55, 55)
    c_purple = image.Color.from_rgb(138, 72, 215)
    c_dim = image.Color.from_rgb(66, 74, 88)

    sample_kind = "neg"  # Start on NEG for negative collection; tap top button for POS
    view_tag = "far"
    auto_mode = False
    last_pressed = False
    last_auto_s = 0.0
    flash_until_s = 0.0
    flash_color = c_green

    counts = {
        "pos": _count_jpgs(pos_dir),
        "neg": _count_jpgs(neg_dir),
    }
    seq = counts["pos"] + counts["neg"]
    history: list[tuple[str, Path]] = []

    def _target_size() -> tuple[int, int]:
        return far_size if view_tag == "far" else near_size

    def _save(raw_img, now_s: float) -> None:
        nonlocal seq, flash_until_s, flash_color
        seq += 1
        target_dir = pos_dir if sample_kind == "pos" else neg_dir
        save_w, save_h = _target_size()
        out_img = raw_img if (save_w == cam_w and save_h == cam_h) else raw_img.resize(save_w, save_h)
        ts_ms = int(time.time() * 1000)
        fname = target_dir / f"{sample_kind}_{view_tag}_{ts_ms}_{seq:04d}.jpg"
        out_img.save(str(fname))
        counts[sample_kind] += 1
        history.append((sample_kind, fname))
        flash_color = c_green
        flash_until_s = now_s + 0.14

    def _undo(now_s: float) -> None:
        nonlocal flash_until_s, flash_color
        while history:
            kind, path = history.pop()
            if path.exists():
                path.unlink()
                counts[kind] = max(0, counts[kind] - 1)
                flash_color = c_red
                flash_until_s = now_s + 0.18
                return

    while not app.need_exit():
        now_s = time.monotonic()
        raw = cam.read()
        if raw is None:
            continue

        tx, ty, pressed = ts.read()
        rising = bool(pressed) and not last_pressed
        last_pressed = bool(pressed)

        if rising:
            for bid, bx, by, bw_i, bh_i in buttons:
                if bx <= tx <= bx + bw_i and by <= ty <= by + bh_i:
                    if bid == "kind":
                        sample_kind = "pos" if sample_kind == "neg" else "neg"
                    elif bid == "view":
                        view_tag = "near" if view_tag == "far" else "far"
                    elif bid == "shot":
                        _save(raw, now_s)
                    elif bid == "auto":
                        auto_mode = not auto_mode
                        last_auto_s = now_s
                    elif bid == "undo":
                        _undo(now_s)
                    break

        if auto_mode and (now_s - last_auto_s >= auto_interval_s):
            last_auto_s = now_s
            _save(raw, now_s)

        # Draw UI only after any save has completed; reuse buffer if native screen size matches.
        disp_img = raw if (dw == cam_w and dh == cam_h) else raw.resize(dw, dh)
        if now_s < flash_until_s:
            disp_img.draw_rect(0, top_h, px - 1, dh - top_h - 1, color=flash_color, thickness=4)

        save_w, save_h = _target_size()
        disp_img.draw_rect(0, 0, dw, top_h, color=c_bg, thickness=-1)
        hdr_text = (
            f"{save_w}x{save_h} | {sample_kind.upper()} {view_tag.upper()} | "
            f"POS:{counts['pos']} NEG:{counts['neg']}"
        )
        disp_img.draw_string(8, 10, hdr_text, color=c_white, scale=1.0)

        for bid, bx, by, bw_i, bh_i in buttons:
            if bid == "kind":
                label = "MODE:NEG" if sample_kind == "neg" else "MODE:POS"
                col = c_purple if sample_kind == "neg" else c_green
            elif bid == "view":
                label = f"FAR {far_size[0]}" if view_tag == "far" else f"NEAR {near_size[0]}"
                col = c_blue
            elif bid == "shot":
                label = "SHOT"
                col = c_green
            elif bid == "auto":
                label = "AUTO:2HZ" if auto_mode else "AUTO:OFF"
                col = c_amber if auto_mode else c_dim
            else:
                label = "UNDO" if history else "UNDO(-)"
                col = c_red if history else c_dim

            disp_img.draw_rect(bx, by, bw_i, bh_i, color=col, thickness=-1)
            disp_img.draw_rect(bx, by, bw_i, bh_i, color=c_white, thickness=1)
            disp_img.draw_string(bx + 10, by + max(8, (bh_i - 16) // 2), label, color=c_white, scale=1.0)

        disp.show(disp_img)


if __name__ == "__main__":
    run_capture()
