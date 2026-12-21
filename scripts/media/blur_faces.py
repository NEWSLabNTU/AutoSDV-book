#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["opencv-python-headless>=4.8", "numpy"]
# ///
"""Blur faces in a photo or a video before it goes into the book.

The book's rule: any picture that shows students has their faces blurred. This
does the detection with OpenCV's YuNet face detector and blurs each face with a
generous margin; it never decides on its own that a picture is clean.

    scripts/media/blur_faces.py IN OUT [--box x,y,w,h ...] [--sheet SHEET.jpg]

IN/OUT are images (jpg/png/webp) or videos (mp4/mov/webm). For a video, OUT
must be a lossless intermediate the encoder reads next (`.mkv`, FFV1), so the
blur is applied before the one lossy encode that video.sh does.

--box adds a region to blur in every frame, in IN's pixel coordinates; use it
for a face the detector misses (a profile, a face far away, a mask). Detection
misses are expected: always look at --sheet, a contact sheet with every blurred
region outlined, before publishing.

ffmpeg on hosts with Lucid's ArenaSDK: /etc/ld.so.conf.d/Arena_SDK.conf puts an
older libavutil ahead of the system one and ffmpeg dies with "undefined symbol
av_timecode_make_smpte_tc_string2". Export LD_LIBRARY_PATH=/lib/aarch64-linux-gnu
(or the x86_64 equivalent) before running.
"""
import argparse
import os
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path

import cv2
import numpy as np

MODEL_URL = ("https://github.com/opencv/opencv_zoo/raw/main/models/"
             "face_detection_yunet/face_detection_yunet_2023mar.onnx")
MODEL = Path(__file__).resolve().parents[2] / "tmp" / "models" / "face_detection_yunet_2023mar.onnx"
VIDEO_EXT = {".mp4", ".mov", ".webm", ".mkv", ".avi"}


def model_path() -> Path:
    if not MODEL.exists():
        MODEL.parent.mkdir(parents=True, exist_ok=True)
        print(f"downloading {MODEL.name}", file=sys.stderr)
        urllib.request.urlretrieve(MODEL_URL, MODEL)
    return MODEL


class Detector:
    """YuNet at a working width of 1280 px, so a small face in a wide frame survives."""

    def __init__(self, score: float):
        self.net = cv2.FaceDetectorYN.create(str(model_path()), "", (320, 320), score, 0.3, 5000)

    def __call__(self, img: np.ndarray) -> list[tuple[int, int, int, int]]:
        h, w = img.shape[:2]
        s = min(1.0, 1280 / max(w, h))
        small = cv2.resize(img, (round(w * s), round(h * s))) if s < 1 else img
        self.net.setInputSize((small.shape[1], small.shape[0]))
        _, faces = self.net.detect(small)
        out = []
        for f in faces if faces is not None else []:
            x0, y0, x1, y1 = grow((f[:4] / s).astype(int), w, h)
            out.append((x0, y0, x1 - x0, y1 - y0))
        return out


def grow(box, w, h, k=0.6):
    """A detected face enlarged by k of its size on every side (hair, ears, a turned head).

    Only detections grow; a --box is blurred exactly as given."""
    x, y, bw, bh = box
    x0, y0 = max(0, int(x - k * bw)), max(0, int(y - k * bh))
    x1, y1 = min(w, int(x + bw * (1 + k))), min(h, int(y + bh * (1 + k)))
    return x0, y0, x1, y1


def clip(box, w, h):
    x, y, bw, bh = box
    return max(0, x), max(0, y), min(w, x + bw), min(h, y + bh)


def blur(img: np.ndarray, boxes) -> np.ndarray:
    h, w = img.shape[:2]
    for b in boxes:
        x0, y0, x1, y1 = clip(b, w, h)
        if x1 <= x0 or y1 <= y0:
            continue
        roi = img[y0:y1, x0:x1]
        # Pixelate, then smooth: a plain Gaussian on a large face can stay recognisable.
        small = cv2.resize(roi, (max(1, (x1 - x0) // 12), max(1, (y1 - y0) // 12)), interpolation=cv2.INTER_LINEAR)
        roi[:] = cv2.GaussianBlur(cv2.resize(small, (x1 - x0, y1 - y0), interpolation=cv2.INTER_NEAREST), (0, 0), 6)
    return img


def outline(img: np.ndarray, boxes) -> np.ndarray:
    h, w = img.shape[:2]
    for b in boxes:
        x0, y0, x1, y1 = clip(b, w, h)
        cv2.rectangle(img, (x0, y0), (x1, y1), (0, 0, 255), max(2, w // 400))
    return img


def sheet(frames, path):
    tiles = []
    for f in frames:
        t = f.copy()
        t = cv2.resize(t, (480, round(480 * t.shape[0] / t.shape[1])))
        tiles.append(t)
    hmax = max(t.shape[0] for t in tiles)
    tiles = [cv2.copyMakeBorder(t, 0, hmax - t.shape[0], 0, 0, cv2.BORDER_CONSTANT) for t in tiles]
    rows = [np.hstack(tiles[i:i + 4] + [np.zeros_like(tiles[0])] * (4 - len(tiles[i:i + 4])))
            for i in range(0, len(tiles), 4)]
    cv2.imwrite(str(path), np.vstack(rows))


def do_image(a, det, manual):
    img = cv2.imread(a.input)
    if img is None:
        sys.exit(f"cannot read {a.input}")
    boxes = det(img) + manual
    print(f"{a.input}: {len(boxes)} region(s) blurred ({len(manual)} given)")
    if a.sheet:
        sheet([outline(img.copy(), boxes)], a.sheet)
    cv2.imwrite(a.output, blur(img, boxes))


def do_video(a, det, manual):
    cap = cv2.VideoCapture(a.input)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    w, h = int(cap.get(3)), int(cap.get(4))
    if not a.output.endswith(".mkv"):
        sys.exit("a video's OUT must be .mkv (lossless FFV1); video.sh encodes it")
    ff = shutil.which("ffmpeg") or sys.exit("ffmpeg not found")
    enc = subprocess.Popen([ff, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24",
                            "-s", f"{w}x{h}", "-r", f"{fps}", "-i", "-",
                            "-c:v", "ffv1", a.output], stdin=subprocess.PIPE)
    # Detect on every frame, then blur each frame with the boxes of its
    # neighbours too (+-hold frames): a face the detector loses for a few
    # frames as the head turns stays covered.
    hold = max(1, round(fps * a.hold))
    frames, dets = [], []
    picks, i, total = [], 0, 0
    pick_every = max(1, n // 12)

    def flush(upto):
        nonlocal i, total
        while i < upto:
            lo, hi = max(0, i - hold), min(len(dets), i + hold + 1)
            boxes = [b for d in dets[lo:hi] for b in d] + manual
            total += len(dets[i])
            f = frames[i]
            if frames[i] is not None:
                if i % pick_every == 0:
                    picks.append(outline(f.copy(), boxes))
                enc.stdin.write(blur(f, boxes).tobytes())
                frames[i] = None
            i += 1

    while True:
        ok, f = cap.read()
        if not ok:
            break
        frames.append(f)
        dets.append(det(f))
        flush(len(frames) - hold - 1)
    flush(len(frames))
    enc.stdin.close()
    enc.wait()
    print(f"{a.input}: {len(frames)} frames, {total} face detections, {len(manual)} fixed region(s)")
    if a.sheet and picks:
        sheet(picks, a.sheet)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("input")
    p.add_argument("output")
    p.add_argument("--box", action="append", default=[], help="x,y,w,h to blur always")
    p.add_argument("--score", type=float, default=0.6, help="detector threshold (lower finds more)")
    p.add_argument("--hold", type=float, default=0.5, help="seconds a video detection is held")
    p.add_argument("--sheet", help="contact sheet with the blurred regions outlined")
    a = p.parse_args()
    manual = [tuple(int(v) for v in b.split(",")) for b in a.box]
    det = Detector(a.score)
    (do_video if Path(a.input).suffix.lower() in VIDEO_EXT else do_image)(a, det, manual)


if __name__ == "__main__":
    main()
