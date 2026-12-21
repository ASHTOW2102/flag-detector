"""
Flag detector (shape-based) for a RoboCup-style "capture the flag" robot.

Detects a FLAG SHAPE held up to the webcam (e.g. a flag shown on a phone),
in any colour. A "flag" here is:
  - a 4-cornered (rectangular) outline,
  - with flag proportions (width:height between ~1:1 and 2.2:1),
  - colourful inside (rejects white walls, windows, doors, picture frames),
  - fully inside the picture (rejects clothing / furniture running off the edge),
  - seen for several frames in a row (no flicker).

Signal: green box + "FLAG DETECTED", beep, and LEFT/CENTER/RIGHT + distance.

Run:   python flag_detector.py
Keys:  q = quit   d = show/hide debug view (edges + rejected shapes)
"""
import argparse
import time
from collections import deque

import cv2
import numpy as np

try:
    import winsound  # Windows-only beep
except ImportError:
    winsound = None

MIN_AREA_FRAC = 0.01      # flag must cover at least 1% of the picture
ASPECT_RANGE = (1.0, 2.2) # long side / short side
MIN_COLOUR_FRAC = 0.12    # at least 12% of pixels inside must be colourful
SAT_THRESH = 90           # HSV saturation that counts as "colourful"
CONFIRM_FRAMES = 4        # frames in a row before we signal
BEEP_COOLDOWN = 1.5
WIN = "Flag Detector"


def find_flags(frame):
    """Return (flags, rejected, edges). Each flag is (quad_points, score)."""
    h, w = frame.shape[:2]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.bilateralFilter(gray, 7, 50, 50)
    edges = cv2.Canny(gray, 40, 120)
    edges = cv2.dilate(edges, np.ones((3, 3), np.uint8), iterations=1)

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    colourful = ((hsv[:, :, 1] > SAT_THRESH) & (hsv[:, :, 2] > 50)).astype(np.uint8)

    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    flags, rejected = [], []
    for c in contours:
        area = cv2.contourArea(c)
        if area < MIN_AREA_FRAC * w * h or area > 0.6 * w * h:
            continue
        hull = cv2.convexHull(c)
        rect = cv2.minAreaRect(hull)
        (_, _), (rw, rh), _ = rect
        if min(rw, rh) == 0:
            continue
        quad = cv2.boxPoints(rect).astype(np.int32)
        # rectangular? the shape must fill >=85% of its tightest (rotated) box
        if cv2.contourArea(hull) / (rw * rh) < 0.85 or area / (rw * rh) < 0.6:
            continue
        x, y, bw, bh = cv2.boundingRect(quad)
        if x <= 3 or y <= 3 or x + bw >= w - 3 or y + bh >= h - 3:
            rejected.append(quad)          # runs off the picture
            continue
        aspect = max(rw, rh) / min(rw, rh)
        if not ASPECT_RANGE[0] <= aspect <= ASPECT_RANGE[1]:
            rejected.append(quad)          # wrong proportions
            continue
        inside = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(inside, quad, 1)
        colour_frac = (colourful & inside).sum() / max(inside.sum(), 1)
        if colour_frac < MIN_COLOUR_FRAC:
            rejected.append(quad)          # plain/white (wall, window, door)
            continue
        flags.append((quad, area))

    # the same flag gives several nested outlines; keep the biggest
    flags.sort(key=lambda f: -f[1])
    return flags, rejected, edges


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--snapshots", help="folder to save an annotated frame every second (for debugging)")
    args = ap.parse_args()

    cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise SystemExit("Could not open the camera. Is another app using it?")

    debug = False
    streak = 0
    last_beep = 0.0
    was_detected = False
    last_snap, snap_i = 0.0, -1
    trail = deque(maxlen=40)   # recent flag centres -> tracking line

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame = cv2.flip(frame, 1)
        raw = frame.copy()
        h, w = frame.shape[:2]

        flags, rejected, edges = find_flags(frame)
        streak = streak + 1 if flags else 0
        detected = streak >= CONFIRM_FRAMES

        if debug or args.snapshots:
            cv2.drawContours(frame, rejected, -1, (0, 0, 255), 1)

        if flags:
            quad = flags[0][0]
            colour = (0, 255, 0) if detected else (0, 200, 255)  # orange = confirming
            cv2.drawContours(frame, [quad], -1, colour, 3)

        if detected:
            x, y, bw, bh = cv2.boundingRect(quad)
            cx = x + bw // 2
            area_pct = 100 * cv2.contourArea(quad) / (w * h)
            side = "LEFT" if cx < w / 3 else "RIGHT" if cx > 2 * w / 3 else "CENTER"
            dist = "CLOSE - GRAB IT" if area_pct > 20 else "MEDIUM" if area_pct > 6 else "FAR"
            cy = y + bh // 2
            # smooth the centre a little so the line isn't jittery
            if trail:
                px, py = trail[-1]
                cx, cy = int(0.6 * cx + 0.4 * px), int(0.6 * cy + 0.4 * py)
            trail.append((cx, cy))
            # crosshair on the flag
            cv2.line(frame, (cx - 15, cy), (cx + 15, cy), (0, 255, 0), 2)
            cv2.line(frame, (cx, cy - 15), (cx, cy + 15), (0, 255, 0), 2)
            # line from the robot's view centre to the flag (steering direction)
            cv2.arrowedLine(frame, (w // 2, h - 40), (cx, cy), (255, 200, 0), 2, tipLength=0.05)
            cv2.putText(frame, "FLAG DETECTED", (20, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
            cv2.putText(frame, f"{side} | {dist} | {area_pct:.1f}% of view", (20, 85),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            if not was_detected:
                print(f"[{time.strftime('%H:%M:%S')}] FLAG DETECTED -> {side}, {dist}", flush=True)
            now = time.time()
            if winsound and now - last_beep > BEEP_COOLDOWN:
                winsound.Beep(1200, 120)
                last_beep = now
        else:
            cv2.putText(frame, "Searching for flag...", (20, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
            if was_detected:
                print(f"[{time.strftime('%H:%M:%S')}] flag lost", flush=True)
        was_detected = detected
        if not flags and trail:
            trail.popleft()        # trail fades away when the flag is gone

        # tracking line: where the flag has moved (thicker = more recent)
        pts = list(trail)
        for i in range(1, len(pts)):
            cv2.line(frame, pts[i - 1], pts[i], (255, 0, 255), max(1, int(6 * i / len(pts))))

        for gx in (w // 3, 2 * w // 3):
            cv2.line(frame, (gx, 0), (gx, h), (200, 200, 200), 1)

        cv2.imshow(WIN, frame)
        if args.snapshots and time.time() - last_snap > 0.5 and snap_i < 600:
            last_snap = time.time()
            snap_i += 1
            cv2.imwrite(f"{args.snapshots}/snap_{snap_i:04d}.jpg", frame)
            cv2.imwrite(f"{args.snapshots}/raw_{snap_i:04d}.jpg", raw)
        if debug:
            cv2.imshow("Edges", edges)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q") or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            break
        if key == ord("d"):
            debug = not debug
            if not debug:
                cv2.destroyWindow("Edges")

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
