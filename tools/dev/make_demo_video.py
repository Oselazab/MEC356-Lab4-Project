#!/usr/bin/env python3
"""Generate the synthetic demo video used by default by image_publisher.

Three cardboard boxes slide and turn over a desk; one comes towards the camera
(grows) so the range estimate changes, and a round coaster is a distractor that
the box detector must ignore. Deterministic (fixed seed).

    python3 tools/dev/make_demo_video.py src/mec356_vision/media/boxes_demo.mp4
"""
import argparse
import math

import cv2
import numpy as np

W, H, FPS, SECONDS = 640, 480, 30, 12


def desk(rng):
    base = np.zeros((H, W, 3), np.float32)
    base[:] = (150, 170, 185)                        # light grey-beige (BGR)
    grain = cv2.GaussianBlur(rng.normal(0, 1, (H, W)).astype(np.float32), (0, 0), 6)
    stripes = np.sin(np.linspace(0, 18 * math.pi, W))[None, :] * 4
    base += (grain * 10 + stripes)[..., None]
    return np.clip(base, 0, 255).astype(np.uint8)


def draw_box(img, center, size, angle_deg, color):
    rect = (center, size, angle_deg)
    pts = cv2.boxPoints(rect).astype(np.int32)
    shadow = cv2.boxPoints(((center[0] + 6, center[1] + 8), size, angle_deg)).astype(np.int32)
    overlay = img.copy()
    cv2.fillConvexPoly(overlay, shadow, (90, 100, 110), cv2.LINE_AA)
    cv2.addWeighted(overlay, 0.5, img, 0.5, 0, img)
    cv2.fillConvexPoly(img, pts, color, cv2.LINE_AA)
    # packing tape along the long axis
    tape_size = (size[0], max(6.0, size[1] * 0.16)) if size[0] >= size[1] else \
                (max(6.0, size[0] * 0.16), size[1])
    tape = cv2.boxPoints((center, tape_size, angle_deg)).astype(np.int32)
    cv2.fillConvexPoly(img, tape, tuple(min(255, c + 45) for c in color), cv2.LINE_AA)
    cv2.polylines(img, [pts], True, tuple(max(0, c - 50) for c in color), 2, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    args = ap.parse_args()
    rng = np.random.default_rng(356)
    background = desk(rng)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H))
    if not writer.isOpened():
        raise SystemExit(f'cannot write {args.out}')
    n = FPS * SECONDS
    for i in range(n):
        t = i / FPS
        img = background.copy()
        # distractor: round coaster (not a box)
        cv2.circle(img, (int(370 - 15 * math.sin(t)), 428), 35, (60, 60, 160), -1, cv2.LINE_AA)
        # box A: slides left-right and turns slowly
        draw_box(img, (320 + 200 * math.sin(0.5 * t), 130), (120, 80), 15 * math.sin(0.7 * t),
                 (70, 125, 175))
        # box B: comes towards the camera and back (grows/shrinks)
        s = 1.0 + 0.6 * (0.5 - 0.5 * math.cos(2 * math.pi * t / SECONDS))
        draw_box(img, (170, 330), (90 * s, 90 * s), 30 * t % 360, (60, 110, 160))
        # box C: enters from the right half-way through
        if t > SECONDS / 3:
            x = W + 80 - 60 * (t - SECONDS / 3)
            draw_box(img, (max(x, 500), 290), (100, 70), -20, (80, 140, 190))
        noise = rng.normal(0, 3, img.shape)
        writer.write(np.clip(img + noise, 0, 255).astype(np.uint8))
    writer.release()
    print(f'wrote {args.out}: {n} frames, {W}x{H} @ {FPS} fps')


if __name__ == '__main__':
    main()
