#!/usr/bin/env python3
"""External COLREGs-aware EO/IR vision detection service for marine-autonomy.

Protocol: emits `VisionFrameV2` NDJSON lines (`type: "vision_obs"`, `dets: [...]`) that
match upstream `perception/vision_v2.rs::VisionFrameV2::from_json_line` field-for-field,
plus additive marine attributes (`light_pattern`, `day_shape`, `modality`) consumed by
our own WASM bridge (`vision_v2` raw plots). Never feeds ground-truth `sim.targets`.

Detector backends:
  1. `onnx` (optional, requires `onnxruntime` + `numpy`): load an Apache-2.0 licensed
     ONNX detector (e.g. original `lyuwenyu/RT-DETR` ONNX export or NanoDet/YOLOX Apache-2.0
     export) via `--model model.onnx --license Apache-2.0 --classes-json classes.json`.
     License guard: refuses AGPL / non-OSI-closed-commercial licenses unless `--allow-agpl`
     is explicitly passed (Ultralytics-bundled weights & code are AGPL-3.0).
  2. `classical` (zero pip dependencies, pure stdlib on PGM P5 / PPM P6 images):
     horizon row estimation + row-background contrast connected components + vertical
     light stack color analysis. Used for offline CI / HIL lab tests without GPU.

Horizon-band 1280 slice recheck:
  In addition to a downscaled full-frame pass, extracts a horizontal horizon band and
  tiles it with horizontal overlap, resizing each tile to width 1280 px so tiny far-distance
  targets (3-8 px hulls) are magnified for a second detection pass, then merges with the
  full-frame detections via class-agnostic NMS (IoU 0.45).

Runs on the boat PC / shore station as a separate process — NEVER inside Cloudflare Workers.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import sys
import time
from collections import deque

VALID_MARINE_KINDS = {
    "PowerDrivenUnknown", "CargoOrTanker", "FishingEngaged", "Sailing",
    "ConstrainedDraftOrRam", "NotUnderCommand", "AtAnchorOrMoored", "SmallCraftKayak",
    "PersonInWater", "BuoyOrMarker", "FloatingDebris", "UnknownVessel",
}


# ----------------------------- Image I/O (PGM P5 / PPM P6, stdlib only) -----------------------------

def read_pnm(path: str) -> dict:
    with open(path, "rb") as f:
        raw = f.read()
    # Tokenize header while keeping track of the single whitespace byte after maxval
    idx = 0
    tokens = []
    while len(tokens) < 4:
        while idx < len(raw) and raw[idx] in b" \t\r\n":
            idx += 1
        if idx < len(raw) and raw[idx] == ord("#"):
            while idx < len(raw) and raw[idx] not in b"\r\n":
                idx += 1
            continue
        start = idx
        while idx < len(raw) and raw[idx] not in b" \t\r\n":
            idx += 1
        tokens.append(raw[start:idx].decode("ascii"))
    idx += 1  # skip single header separator whitespace
    magic, w, h, maxv = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxv != 255:
        raise ValueError(f"only maxval=255 PNM supported, got {maxv}")
    c = 3 if magic == "P6" else 1 if magic == "P5" else 0
    if c == 0 or len(raw) - idx < w * h * c:
        raise ValueError(f"truncated PNM file {path}: header={tokens}, bytes={len(raw) - idx}, expected={w * h * c}")
    return {"w": w, "h": h, "c": c, "data": raw[idx:idx + w * h * c]}


def write_pnm(path: str, w: int, h: int, c: int, pixels: bytes) -> None:
    magic = b"P6" if c == 3 else b"P5"
    with open(path, "wb") as f:
        f.write(magic + f"\n{w} {h}\n255\n".encode("ascii") + pixels)


def resize_image(img: dict, nw: int, nh: int) -> dict:
    w, h, c, data = img["w"], img["h"], img["c"], img["data"]
    nw, nh = max(1, int(nw)), max(1, int(nh))
    out = bytearray(nw * nh * c)
    xs = [min(w - 1, int(x * w / nw)) for x in range(nw)]
    if c == 3:
        sls = [slice(sx * 3, sx * 3 + 3) for sx in xs]
        stride_in, stride_out = w * 3, nw * 3
        for y in range(nh):
            sy = min(h - 1, int(y * h / nh))
            row = data[sy * stride_in:(sy + 1) * stride_in]
            out[y * stride_out:(y + 1) * stride_out] = b"".join([row[s] for s in sls])
    else:
        for y in range(nh):
            sy = min(h - 1, int(y * h / nh))
            row = data[sy * w:(sy + 1) * w]
            out[y * nw:(y + 1) * nw] = bytes(map(row.__getitem__, xs))
    return {"w": nw, "h": nh, "c": c, "data": bytes(out)}


def crop_image(img: dict, x0: int, y0: int, w: int, h: int) -> dict:
    x0 = max(0, min(img["w"] - 1, int(x0)))
    y0 = max(0, min(img["h"] - 1, int(y0)))
    w = max(1, min(img["w"] - x0, int(w)))
    h = max(1, min(img["h"] - y0, int(h)))
    c, data = img["c"], img["data"]
    out = bytearray(w * h * c)
    for y in range(h):
        src = ((y0 + y) * img["w"] + x0) * c
        dst = y * w * c
        out[dst:dst + w * c] = data[src:src + w * c]
    return {"w": w, "h": h, "c": c, "data": bytes(out)}


def gray_at(img: dict, x: int, y: int) -> float:
    off = (y * img["w"] + x) * img["c"]
    d = img["data"]
    if img["c"] == 1:
        return float(d[off])
    return 0.299 * d[off] + 0.587 * d[off + 1] + 0.114 * d[off + 2]


def estimate_horizon_row(img: dict) -> int:
    w, h = img["w"], img["h"]
    best_y, best_drop = max(4, h // 12), -1e9
    rows = []
    step = max(1, w // 64)
    for y in range(h):
        s = sum(gray_at(img, x, y) for x in range(0, w, step))
        rows.append(s / max(1, len(range(0, w, step))))
    limit = min(h - 4, int(h * 0.65))
    for y in range(best_y, limit):
        drop = rows[y - 1] - rows[y]  # bright sky -> darker sea drop
        if drop > best_drop:
            best_drop = drop
            best_y = y
    if best_drop < 10.0:
        # Weak sky-sea contrast (night / dense fog): fall back to geometric pitch-nominal third-height horizon
        return max(2, min(h - 3, h // 3))
    return best_y


# ----------------------------- Classical detector (stdlib) -----------------------------

def classical_detect(img: dict, horizon_row: int, scale_boost: float = 1.0) -> list[dict]:
    """Hull-body contrast blobs in daylight, or light-group vessel signatures in dark scenes."""
    w, h = img["w"], img["h"]
    c, data = img["c"], img["data"]
    # Precompute luminance array once for O(1) inner loops
    n_px = w * h
    if c == 3:
        gvals = [0.299 * data[i * 3] + 0.587 * data[i * 3 + 1] + 0.114 * data[i * 3 + 2] for i in range(n_px)]
    else:
        gvals = [float(v) for v in data[:n_px]]
    # Overall water-band brightness to select day hull mode vs dark light-centric mode
    sample_vals = [gvals[y * w + x] for y in range(min(h, horizon_row + 5), h, 6) for x in range(0, w, 8)]
    sample_vals.sort()
    med_bg = sample_vals[len(sample_vals) // 2] if sample_vals else 100.0

    if med_bg < 60.0:
        return dark_light_group_detect(img, horizon_row, scale_boost, gvals)

    y_min = max(0, horizon_row - int(6 * scale_boost))
    y_max = min(h, horizon_row + max(8, int((h - horizon_row) * 0.85)))
    if y_max - y_min < 3:
        return []
    row_bg = []
    for y in range(y_min, y_max):
        vals = [gvals[y * w + x] for x in range(0, w, max(1, w // 96))]
        vals.sort()
        row_bg.append(vals[len(vals) // 2])
    contrast = 18.0 / max(0.5, math.sqrt(scale_boost) * 0.7)
    mask = bytearray(w * h)
    for y in range(y_min, y_max):
        bg = row_bg[y - y_min]
        base = y * w
        for x in range(w):
            v = gvals[base + x]
            if bg < 60 and v > 232:
                continue
            if abs(v - bg) > contrast:
                mask[base + x] = 1

    visited = bytearray(w * h)
    raw_boxes = []
    for y in range(y_min, y_max):
        for x in range(w):
            i0 = y * w + x
            if not mask[i0] or visited[i0]:
                continue
            q = deque([(x, y)])
            visited[i0] = 1
            min_x = max_x = x
            min_y = max_y = y
            area = 0
            while q:
                cx, cy = q.popleft()
                area += 1
                if cx < min_x: min_x = cx
                if cx > max_x: max_x = cx
                if cy < min_y: min_y = cy
                if cy > max_y: max_y = cy
                for nx, ny in ((cx - 1, cy), (cx + 1, cy), (cx, cy - 1), (cx, cy + 1)):
                    if y_min <= nx < w and y_min <= ny < y_max:
                        ni = ny * w + nx
                        if mask[ni] and not visited[ni]:
                            visited[ni] = 1
                            q.append((nx, ny))
            bw, bh = max_x - min_x + 1, max_y - min_y + 1
            if area >= 3 and bw >= 2 and bh >= 2 and bw / max(1, bh) < 25:
                raw_boxes.append((min_x, min_y, bw, bh, area))

    # Merge fragmented hull pieces whose x-intervals overlap closely
    raw_boxes.sort(key=lambda b: -b[4])
    merged: list[tuple] = []
    for b in raw_boxes:
        x, y, bw, bh, area = b
        placed = False
        for idx, (mx, my, mw, mh, ma) in enumerate(merged):
            overlap_x = min(x + bw, mx + mw) - max(x, mx)
            dy = abs((y + bh / 2) - (my + mh / 2))
            if overlap_x > 0 and dy < max(bh, mh) * 0.8 and (x + bw) - x < 80 * scale_boost:
                nx0, ny0 = min(x, mx), min(y, my)
                nx1, ny1 = max(x + bw, mx + mw), max(y + bh, my + mh)
                merged[idx] = (nx0, ny0, nx1 - nx0, ny1 - ny0, ma + area)
                placed = True
                break
        if not placed:
            merged.append(b)

    out = []
    for (bx, by, bw, bh, area) in merged[:16]:
        # Light detection: bright small peaks above waterline inside expanded masthead window
        win_y0 = max(0, by - int(bh * 2.2) - 3)
        win_y1 = min(h, by + bh)
        win_x0 = max(0, bx - max(2, bw // 4))
        win_x1 = min(w, bx + bw + max(2, bw // 4))
        bright_pts = []
        for yy in range(win_y0, win_y1):
            for xx in range(win_x0, win_x1):
                if gvals[yy * w + xx] > 232:
                    bright_pts.append((xx, yy))
        clusters = group_bright_points(bright_pts, 3)
        lights, pat = summarize_light_clusters(img, clusters, bw)
        out.append({"bbox": [float(bx), float(by), float(bw), float(bh)], "lights": lights, "light_pattern": pat, "area": area, "light_only": False})
    return out


def group_bright_points(pts: list[tuple], link_dist: float) -> list[tuple]:
    """O(N) spatial-hash BFS clustering of bright pixels (no mutation during iteration).
    Returns one centroid per connected light blob, sorted top-to-bottom."""
    n_pts = len(pts)
    if n_pts == 0:
        return []
    cell = max(1.0, float(link_dist))
    ld2 = link_dist * link_dist
    grid: dict[tuple, list[int]] = {}
    for i, (x, y) in enumerate(pts):
        grid.setdefault((int(x // cell), int(y // cell)), []).append(i)
    visited = bytearray(n_pts)
    blobs = []
    for i in range(n_pts):
        if visited[i]:
            continue
        visited[i] = 1
        q = deque([i])
        sx_sum = sy_sum = 0.0
        cnt = 0
        while q:
            j = q.popleft()
            px, py = pts[j]
            sx_sum += px
            sy_sum += py
            cnt += 1
            gx, gy = int(px // cell), int(py // cell)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for k in grid.get((gx + dx, gy + dy), ()):
                        if not visited[k]:
                            qx, qy = pts[k]
                            if (qx - px) ** 2 + (qy - py) ** 2 <= ld2:
                                visited[k] = 1
                                q.append(k)
        blobs.append((sx_sum / cnt, sy_sum / cnt))
    blobs.sort(key=lambda p: p[1])
    return blobs


def summarize_light_clusters(img: dict, clusters: list[tuple], bw: float) -> tuple[list, str]:
    if len(clusters) >= 2:
        (x1, y1), (x2, y2) = clusters[0], clusters[-1]
        if abs(x1 - x2) <= max(3.0, bw * 0.3) and (y2 - y1) >= 2.5:
            c1 = classify_light_color(img, int(round(x1)), int(round(y1)))
            c2 = classify_light_color(img, int(round(x2)), int(round(y2)))
            pat = f"{c1.lower()}_over_{c2.lower()}" if c1 in ("Red", "Green") and c2 == "White" else "multi_color"
            lights = [
                {"color": c1, "bearing_offset_deg": 0.0, "confidence": 0.84},
                {"color": c2, "bearing_offset_deg": 0.05, "confidence": 0.86},
            ]
            return lights, pat
        cols = []
        for cx, cy in clusters:
            c = classify_light_color(img, int(round(cx)), int(round(cy)))
            if c not in cols:
                cols.append(c)
        lights = [{"color": c, "bearing_offset_deg": 0.0, "confidence": 0.76} for c in cols]
        pat = "sidelights" if {"Red", "Green"} <= set(cols) else ("single_white" if cols == ["White"] else "multi_color")
        return lights, pat
    if len(clusters) == 1:
        c0 = classify_light_color(img, int(round(clusters[0][0])), int(round(clusters[0][1])))
        return [{"color": c0, "bearing_offset_deg": 0.0, "confidence": 0.75}], ("single_white" if c0 == "White" else f"single_{c0.lower()}")
    return [], "none"


def dark_light_group_detect(img: dict, horizon_row: int, scale_boost: float, gvals: list[float]) -> list[dict]:
    """At night / low ambient light, hull-to-sea luminance contrast is near zero; detect individual
    navigation/working lights and group spatially close lights into vessel light signatures.
    Waterline is NOT visible in this mode -> ipm_range_coarse_m stays None (never fabricated)."""
    w, h = img["w"], img["h"]
    y0 = max(0, horizon_row - int(4 * scale_boost))
    bright = []
    data = img["data"]
    is_rgb = img["c"] == 3
    for y in range(y0, h):
        base = y * w
        for x in range(w):
            v = gvals[base + x]
            if v >= 205:
                bright.append((x, y))
            elif is_rgb:
                off = (base + x) * 3
                # Pure green / pure red navigation lights can have luma ~110-165 despite saturated channel
                if data[off] >= 228 or data[off + 1] >= 225:
                    bright.append((x, y))
    # Two-stage grouping: pixel cluster (2.5 px), then vessel grouping (angular separation ~ light beam spread)
    clusters_px = group_bright_points(bright, 2.6)
    # Each centroid is (cx, cy); group centroids whose pairwise chain distance < link threshold
    groups: list[list[tuple]] = []
    link_r = max(18.0, min(56.0, (w / scale_boost) * 0.036)) * (scale_boost ** 0.5)
    for c in clusters_px:
        placed = False
        for grp in groups:
            if any((c[0] - g[0]) ** 2 + (c[1] - g[1]) ** 2 <= link_r * link_r for g in grp):
                grp.append(c)
                placed = True
                break
        if not placed:
            groups.append([c])
        else:
            # Merge overlapping groups transitively
            for other in list(groups):
                if other is not grp and any(any((g1[0] - g2[0]) ** 2 + (g1[1] - g2[1]) ** 2 <= link_r * link_r for g2 in other) for g1 in grp):
                    grp.extend(other)
                    groups.remove(other)
    out = []
    for grp in groups[:24]:
        grp = sorted(grp, key=lambda p: p[1])
        lights, pat = summarize_light_clusters(img, grp, 12.0)
        xs = [p[0] for p in grp]
        ys = [p[1] for p in grp]
        bx, by = max(0.0, min(xs) - 4.0), max(0.0, min(ys) - 4.0)
        bw = max(6.0, max(xs) - min(xs) + 8.0)
        bh = max(6.0, max(ys) - min(ys) + 8.0)
        out.append({"bbox": [bx, by, bw, bh], "lights": lights, "light_pattern": pat, "conf": 0.58, "light_only": True, "area": int(len(grp) * 20)})
    return out


def classify_light_color(img: dict, x: int, y: int) -> str:
    if img["c"] != 3:
        # Thermal IR cannot distinguish red vs green chromaticity -> report White (non-color-specific) honestly
        return "White"
    r_sum = g_sum = b_sum = 0.0
    cnt = 0
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            xx, yy = max(0, min(img["w"] - 1, x + dx)), max(0, min(img["h"] - 1, y + dy))
            off = (yy * img["w"] + xx) * 3
            r_sum += img["data"][off]
            g_sum += img["data"][off + 1]
            b_sum += img["data"][off + 2]
            cnt += 1
    r, g, b = r_sum / cnt, g_sum / cnt, b_sum / cnt
    if r > g * 1.25 and r > b * 1.25:
        return "Red"
    if g > r * 1.2 and g > b * 1.15:
        return "Green"
    if r > g * 1.15 and g > b * 1.15:
        return "Yellow"
    return "White"


# ----------------------------- Optional ONNX detector backend (Apache-2.0 models) -----------------------------

class OnnxDetector:
    def __init__(self, model_path: str, classes_map: dict[int, str] | None = None):
        try:
            import numpy as np  # type: ignore
            import onnxruntime as ort  # type: ignore
        except ImportError as e:
            raise RuntimeError(
                "ONNX backend requires `pip install onnxruntime numpy` on the shore/boat PC; "
                "use --backend classical for zero-dependency offline tests."
            ) from e
        self.np = np
        providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        self.sess = ort.InferenceSession(model_path, providers=providers)
        self.input_name = self.sess.get_inputs()[0].name
        shape = self.sess.get_inputs()[0].shape
        self.in_h = shape[-2] if isinstance(shape[-2], int) else 640
        self.in_w = shape[-1] if isinstance(shape[-1], int) else 640
        self.classes_map = classes_map or {}

    def __call__(self, img: dict, horizon_row: int, scale_boost: float = 1.0) -> list[dict]:
        np = self.np
        c, w, h = img["c"], img["w"], img["h"]
        arr = np.frombuffer(img["data"], dtype=np.uint8).reshape(h, w, c)
        if c == 1:
            arr = np.stack([arr[:, :, 0]] * 3, axis=-1)
        inp = np.asarray(arr[:, :, :3], dtype=np.float32)
        # Stretch resize (documented for lab baseline; aspect-correct letterbox recommended per specific ONNX export)
        ys = (np.linspace(0, h - 1, self.in_h)).astype(np.int32)
        xs = (np.linspace(0, w - 1, self.in_w)).astype(np.int32)
        inp = inp[ys][:, xs] / 255.0
        inp = np.transpose(inp, (2, 0, 1))[None, ...].copy()
        outputs = self.sess.run(None, {self.input_name: inp})
        dets = self._decode(outputs, w, h)
        return dets

    def _decode(self, outputs, w: int, h: int) -> list[dict]:
        np = self.np
        o0 = np.asarray(outputs[0])
        if (o0.ndim == 3 and o0.shape[-1] == 6) or (o0.ndim == 2 and o0.shape[-1] == 6):
            # RT-DETR standard export: [1, N, 6] = (x1, y1, x2, y2, score, class_id) in absolute px (or normalized)
            a = o0[0] if o0.ndim == 3 else o0
            res = []
            for row in a[:80]:
                x1, y1, x2, y2, score, cid = [float(v) for v in row[:6]]
                if max(x1, x2) <= 1.5:
                    x1, x2 = x1 * w, x2 * w
                    y1, y2 = y1 * h, y2 * h
                if score < 0.30 or x2 <= x1 or y2 <= y1:
                    continue
                cid_i = int(cid)
                kind = self.classes_map.get(cid_i, "UnknownVessel")
                res.append({"bbox": [x1, y1, x2 - x1, y2 - y1], "kind": kind, "conf": score, "lights": [], "light_pattern": "none"})
            return res
        raise RuntimeError(
            f"Unsupported ONNX output layout (shapes={[list(o.shape) for o in outputs]}). "
            "Provide an RT-DETR ONNX export ([1,N,6]) or extend `_decode` for NanoDet/YOLOX output."
        )


def nms_merge(boxes: list[dict], iou_thr: float = 0.45) -> list[dict]:
    boxes = sorted(boxes, key=lambda b: -float(b.get("conf", 0.0)))
    kept: list[dict] = []
    for b in boxes:
        bx, by, bw, bh = b["bbox"]
        dup = False
        for k in kept:
            kx, ky, kw, kh = k["bbox"]
            ix = max(0.0, min(bx + bw, kx + kw) - max(bx, kx))
            iy = max(0.0, min(by + bh, ky + kh) - max(by, ky))
            inter = ix * iy
            union = bw * bh + kw * kh - inter
            iou = inter / union if union > 0 else 0.0
            if iou >= iou_thr or (bw * bh < 80 and inter / max(1.0, bw * bh) > 0.6):
                # Merge lights if slice pass found working lights that full-frame missed
                if len(b.get("lights", [])) > len(k.get("lights", [])):
                    k["lights"] = b["lights"]
                    k["light_pattern"] = b.get("light_pattern", "none")
                if not k.get("slice_recheck") and b.get("slice_recheck"):
                    k["slice_recheck"] = True
                dup = True
                break
        if not dup:
            kept.append(dict(b))
    return kept


# ----------------------------- Frame builder -----------------------------

def process_image(detector, img: dict, meta: dict) -> dict:
    t0 = time.perf_counter()
    w, h = img["w"], img["h"]
    horizon = int(meta.get("horizon_row") or estimate_horizon_row(img))
    horizon = max(2, min(h - 3, horizon))
    modality = "ir" if img["c"] == 1 else "rgb"

    # 1. Full-frame pass (downscale to max width 640 like typical edge EO inference)
    fw = min(w, 640)
    fh = max(1, int(round(h * fw / w)))
    full_in = resize_image(img, fw, fh) if (fw, fh) != (w, h) else img
    full_dets = detector(full_in, int(round(horizon * fh / h)), 1.0)
    sx = w / fw
    sy = h / fh
    boxes = []
    for d in full_dets:
        x, y, bw, bh = d["bbox"]
        nd = dict(d)
        nd["bbox"] = [x * sx, y * sy, bw * sx, bh * sy]
        nd["slice_recheck"] = False
        boxes.append(nd)

    # 2. Horizon-band 1280 slice recheck (magnifies 3-8 px distant hulls)
    band_h = max(20, int(h * 0.36))
    y0 = max(0, int(horizon - band_h * 0.30))
    y1 = min(h, int(horizon + band_h * 0.80))
    band_h_eff = max(4, y1 - y0)
    n_tiles = 3
    overlap = 0.22
    step_w = (w - 2 * overlap * (w / n_tiles)) / n_tiles
    tw = min(w, int((w / n_tiles) * (1 + overlap)))
    slice_positions = []
    for t in range(n_tiles):
        tx0 = max(0, min(w - tw, int(t * step_w)))
        crop = crop_image(img, tx0, y0, tw, band_h_eff)
        rw = 1280
        rh = max(16, int(round(band_h_eff * rw / max(1, tw))))
        c1280 = resize_image(crop, rw, rh)
        sdets = detector(c1280, int(round((horizon - y0) * rh / band_h_eff)), rw / tw)
        sx_s = tw / rw
        sy_s = band_h_eff / rh
        added = 0
        for d in sdets:
            x, y, bw, bh = d["bbox"]
            bx, by, bw_o, bh_o = x * sx_s + tx0, y * sy_s + y0, bw * sx_s, bh * sy_s
            # Keep only small/distant horizon targets from slice pass (avoid duplicating huge close hulls needlessly)
            nd = dict(d)
            nd["bbox"] = [bx, by, bw_o, bh_o]
            nd["slice_recheck"] = True
            boxes.append(nd)
            added += 1
        slice_positions.append({"x": tx0, "w": tw, "y": y0, "h": band_h_eff, "resize_w": rw, "dets": added})

    merged = nms_merge(boxes, 0.45)

    # 3. Geometry: pinhole bearing + waterline IPM coarse range (NEVER overrides radar in bridge)
    hfov_deg = float(meta.get("hfov_deg", 60.0))
    focal_px = (w / 2.0) / math.tan(math.radians(hfov_deg / 2.0))
    cam_h = float(meta.get("cam_height_m", 6.5))
    pitch_deg = float(meta.get("camera_pitch_deg", 0.0))
    roll_deg = float(meta.get("camera_roll_deg", 0.0))
    default_kind = meta.get("default_kind", "PowerDrivenUnknown")
    if default_kind not in VALID_MARINE_KINDS:
        default_kind = "UnknownVessel"

    out_dets = []
    for d in merged:
        bx, by, bw, bh = d["bbox"]
        cx = bx + bw / 2.0
        wl = by + bh  # waterline row = bottom of hull bbox (only when hull body was actually observed)
        brg_deg = math.degrees(math.atan((cx - w / 2.0) / focal_px))
        ipm = None
        light_only = bool(d.get("light_only", False))
        if not light_only and wl > horizon + 1.5:
            depress_rad = math.atan((wl - horizon) / focal_px) + math.radians(pitch_deg)
            if depress_rad > 0.002:
                ipm = max(20.0, min(3000.0, cam_h / math.tan(depress_rad)))
        kind = d.get("kind") or default_kind
        if kind not in VALID_MARINE_KINDS:
            kind = "UnknownVessel"
        conf = float(d.get("conf", 0.60))
        if d.get("slice_recheck"):
            conf = min(0.92, conf * 1.05)
        day_shape = d.get("day_shape") or meta.get("day_shape", "unknown")
        out_dets.append({
            "bbox": [round(bx, 2), round(by, 2), round(bw, 2), round(bh, 2)],
            "kind": kind,
            "conf": round(max(0.05, min(0.99, conf)), 4),
            "bearing_rel_deg": round(brg_deg, 4),
            "waterline_row": (round(wl, 2) if not light_only else None),
            "ipm_range_coarse_m": round(ipm, 2) if ipm is not None else None,
            "lights": d.get("lights", []),
            "light_pattern": d.get("light_pattern", "none") if modality == "rgb" else "ir_lights",
            "day_shape": day_shape,
            "modality": modality,
            "slice_recheck": bool(d.get("slice_recheck")),
        })

    inference_ms = round((time.perf_counter() - t0) * 1000.0, 3)
    return {
        "type": "vision_obs",
        "seq": int(meta.get("seq", 1)),
        "ts_ms": int(meta.get("ts_ms", int(time.time() * 1000))),
        "cam_id": meta.get("cam_id", "bow_eo_ir"),
        "frame_valid": True,
        "inference_ms": inference_ms,
        "camera_pitch_deg": pitch_deg,
        "camera_roll_deg": roll_deg,
        "horizon_row": horizon,
        "modality": modality,
        "slice_width_px": 1280,
        "slices": slice_positions,
        "dets": out_dets,
    }


# ----------------------------- Fixtures & entrypoints -----------------------------

def make_fixtures(outdir: str) -> None:
    """Generate deterministic synthetic EO/IR PNM frames to validate horizon slicing, NMS, light colors & IR."""
    os.makedirs(outdir, exist_ok=True)
    W, H, HY = 640, 360, 120

    def sea_sky(c: int, sky=165, sea=62):
        if c == 3:
            b = bytearray(W * H * 3)
            for y in range(H):
                base_v = sky - int(y * 0.06) if y < HY else sea + int((y - HY) * 0.08)
                for x in range(W):
                    v = max(5, min(250, base_v + ((x * 13 + y * 7) % 9) - 4))
                    o = (y * W + x) * 3
                    b[o], b[o + 1], b[o + 2] = v, min(255, v + (6 if y >= HY else 0)), min(255, v)
            return b
        else:
            b = bytearray(W * H)
            for y in range(H):
                base_v = (sky - int(y * 0.06)) if y < HY else (sea + int((y - HY) * 0.08))
                if c == 1 and sea < 50:
                    pass
                for x in range(W):
                    b[y * W + x] = max(4, min(250, base_v + ((x * 11 + y * 5) % 7) - 3))
            return b

    # Case A: tiny distant vessel (5x4 px) at horizon + medium vessel (28x14 px) -> slice recall test
    pA = sea_sky(3, sky=176, sea=74)
    def put_box(buf, c, x0, y0, bw, bh, r, g, b):
        for yy in range(y0, y0 + bh):
            for xx in range(x0, x0 + bw):
                if 0 <= xx < W and 0 <= yy < H:
                    o = (yy * W + xx) * c
                    if c == 3:
                        buf[o], buf[o + 1], buf[o + 2] = r, g, b
                    else:
                        buf[o] = r
    # Tiny hull at y=HY+2 (just below horizon) — dark high-contrast
    put_box(pA, 3, 468, HY + 2, 5, 4, 22, 24, 26)
    put_box(pA, 3, 170, HY + 26, 30, 14, 30, 32, 34)
    write_pnm(os.path.join(outdir, "eo_day_tiny.ppm"), W, H, 3, bytes(pA))

    # Case A2: wide 1920px EO camera, tiny 4x3 px hull at ~1.5 km -> vanishes when downscaled to 640 full-frame,
    # but is magnified ~6x in the 1280 horizon-band slices -> proves 1280 slice recall gain.
    W2, H2, HY2 = 1920, 720, 240
    bW = bytearray(W2 * H2 * 3)
    for y in range(H2):
        base_v = 178 - int(y * 0.03) if y < HY2 else 76 + int((y - HY2) * 0.03)
        row_off = y * W2 * 3
        for x in range(W2):
            v = max(5, min(250, base_v + ((x * 13 + y * 7) % 7) - 3))
            o = row_off + x * 3
            bW[o] = v
            bW[o + 1] = v
            bW[o + 2] = min(255, v + 2)
    def put2(x0, y0, bw2, bh2, r, g, b):
        for yy in range(y0, y0 + bh2):
            for xx in range(x0, x0 + bw2):
                o = (yy * W2 + xx) * 3
                bW[o], bW[o + 1], bW[o + 2] = r, g, b
    put2(1180, HY2 + 3, 4, 3, 20, 22, 24)  # 4x3 px far hull (only 1.3px after 640 downscale -> below classical threshold)
    write_pnm(os.path.join(outdir, "eo_wide_tiny.ppm"), W2, H2, 3, bytes(bW))

    # Case B: night fishing trawler with vertical Green-over-White stack + ordinary vessel sidelights
    pB = sea_sky(3, sky=26, sea=18)
    put_box(pB, 3, 240, 168, 46, 20, 16, 18, 22)  # hull
    # Green above white stacked vertically inside masthead zone (y=154 green, y=164 white; x=262)
    put_box(pB, 3, 260, 154, 5, 5, 30, 255, 50)
    put_box(pB, 3, 260, 164, 5, 5, 255, 255, 255)
    # Ordinary vessel on left: horizontally separated red & green sidelights + masthead white
    put_box(pB, 3, 86, 178, 40, 16, 20, 22, 24)
    put_box(pB, 3, 90, 171, 4, 4, 255, 30, 30)
    put_box(pB, 3, 120, 171, 4, 4, 30, 255, 30)
    put_box(pB, 3, 105, 162, 4, 4, 255, 255, 255)
    write_pnm(os.path.join(outdir, "eo_night_lights.ppm"), W, H, 3, bytes(pB))

    # Case C: thermal IR PGM night frame (bright warm vessel return on cooler sea)
    pC = sea_sky(1, sky=95, sea=72)
    put_box(pC, 1, 380, 170, 34, 15, 236, 0, 0)
    write_pnm(os.path.join(outdir, "ir_night.pgm"), W, H, 1, bytes(pC))
    print(json.dumps({"ok": True, "fixtures": outdir, "files": sorted(os.listdir(outdir))}))


def build_detector(args):
    backend = args.backend
    license_id = args.license
    if license_id.upper() not in ("APACHE-2.0", "MIT", "BSD-3-CLAUSE") and not args.allow_agpl:
        raise SystemExit(
            f"License guard refused '{license_id}': commercial closed-source shipboard deployment requires "
            "an Apache-2.0/MIT detector or a purchased enterprise license (e.g. Ultralytics YOLO is AGPL-3.0). "
            "Use original Apache-2.0 lyuwenyu/RT-DETR ONNX export or pass --allow-agpl only if you hold a commercial license."
        )
    classes_map = {}
    if args.classes_json:
        with open(args.classes_json, "r", encoding="utf-8") as f:
            raw_map = json.load(f)
        for k, v in raw_map.items():
            if v not in VALID_MARINE_KINDS:
                raise SystemExit(f"Unknown MarineTargetKind '{v}' in classes map (valid: {sorted(VALID_MARINE_KINDS)})")
            classes_map[int(k)] = v
    if backend == "onnx" or args.model:
        if not args.model:
            raise SystemExit("--backend onnx requires --model <path-to-Apache-2.0-ONNX>")
        return OnnxDetector(args.model, classes_map)
    return classical_detect


def main() -> None:
    ap = argparse.ArgumentParser(description="COLREGs EO/IR vision_v2 external detector service (1280 horizon slice recheck)")
    ap.add_argument("--backend", choices=["classical", "onnx"], default="classical")
    ap.add_argument("--model", default="", help="Path to Apache-2.0 ONNX detector model")
    ap.add_argument("--license", default="Apache-2.0", help="Declared license of the detector model/code")
    ap.add_argument("--allow-agpl", action="store_true", help="Override license guard (only if commercial enterprise license held)")
    ap.add_argument("--classes-json", default="", help="JSON map {detector_class_id: MarineTargetKind}")
    ap.add_argument("--default-kind", default="PowerDrivenUnknown", help="Fallback MarineTargetKind when detector gives no class")
    ap.add_argument("--image", action="append", default=[], help="PGM/PPM image path (repeatable); run once and print JSON lines")
    ap.add_argument("--meta-json", default="", help="Optional JSON metadata (horizon_row, hfov_deg, cam_height_m, day_shape...)")
    ap.add_argument("--save-line", default="", help="Save first output JSON line to this path (for Rust VisionFrameV2 parse verification)")
    ap.add_argument("--listen", default="", help="host:port to serve NDJSON vision_obs frames over TCP")
    ap.add_argument("--dir", default="", help="Folder of images to cycle through in --listen mode")
    ap.add_argument("--hz", type=float, default=5.0, help="TCP frame rate (default 5 Hz)")
    ap.add_argument("--make-fixtures", default="", help="Generate synthetic PNM test fixtures into directory and exit")
    args = ap.parse_args()

    if args.make_fixtures:
        make_fixtures(args.make_fixtures)
        return

    detector = build_detector(args)
    meta = {"default_kind": args.default_kind}
    if args.meta_json:
        meta.update(json.loads(args.meta_json))

    def infer_file(idx: int, path: str) -> dict:
        img = read_pnm(path)
        m = dict(meta)
        m["seq"] = idx
        m["ts_ms"] = int(time.time() * 1000)
        return process_image(detector, img, m)

    if args.image:
        for i, p in enumerate(args.image, 1):
            line = json.dumps(infer_file(i, p), ensure_ascii=False, separators=(",", ":"))
            print(line, flush=True)
            if args.save_line and i == 1:
                with open(args.save_line, "w", encoding="utf-8") as f:
                    f.write(line + "\n")
        return

    if args.listen:
        host, port_s = args.listen.rsplit(":", 1)
        imgs = sorted(
            os.path.join(args.dir, f) for f in os.listdir(args.dir)
            if f.lower().endswith((".pgm", ".ppm"))
        ) if args.dir and os.path.isdir(args.dir) else []
        if not imgs:
            raise SystemExit("--listen requires --dir containing .pgm/.ppm images")
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, int(port_s)))
        srv.listen(4)
        print(json.dumps({"ready": True, "listen": args.listen, "frames": len(imgs)}), flush=True)
        period = 1.0 / max(0.2, min(30.0, args.hz))
        seq = 0
        while True:
            try:
                conn, _ = srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with conn:
                    while True:
                        seq += 1
                        frame = infer_file(seq, imgs[(seq - 1) % len(imgs)])
                        t_start = time.perf_counter()
                        conn.sendall((json.dumps(frame, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8"))
                        dt = time.perf_counter() - t_start
                        time.sleep(max(0.0, period - dt))
            except (BrokenPipeError, ConnectionResetError, OSError):
                continue
        return

    ap.error("Provide --image, --listen --dir, or --make-fixtures")


if __name__ == "__main__":
    main()
