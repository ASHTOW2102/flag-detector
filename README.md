# Flag Detector

Live webcam flag detection and tracking with OpenCV, as a first step towards a
RoboCup-style "capture the flag" robot. Show a flag to the camera and it draws
a box around it, tracks it as it moves, and says where it is so a robot could
steer towards it.

## How it works

Classic computer vision, no trained model:

1. **Edges**: each frame is converted to grayscale, smoothed with a bilateral
   filter, and passed through the Canny edge detector.
2. **Shapes**: the edges are turned into contours. For each one, the tightest
   rotated rectangle is fitted (`minAreaRect`), so tilted flags still count.
3. **Flag filter**: a shape is kept only if it
   - fills at least 85% of its rotated rectangle (it is rectangular),
   - has flag proportions (long side / short side between 1.0 and 2.2),
   - has some real colour inside (rejects white walls, windows, doors),
   - does not touch the edge of the picture (rejects clothing and furniture).
4. **Confirmation**: a candidate must appear in 4 frames in a row before it is
   reported, which stops flicker.
5. **Signal and tracking**:
   - a green box and crosshair on the flag,
   - a purple trail of recent positions,
   - an arrow from the bottom centre of the view to the flag (steering direction),
   - LEFT / CENTER / RIGHT from the flag's horizontal position,
   - FAR / MEDIUM / CLOSE from how much of the view it fills,
   - a beep (Windows) and a log line in the terminal.

## Run it

```
pip install -r requirements.txt
python flag_detector.py
```

Keys: `q` quit, `d` debug view (edge image and rejected shapes in red).

`python make_flag.py` writes simple test flags (`flag_red.png` and others) that
you can open on a phone and hold up to the camera.

Options:
- `--camera N` to use another camera
- `--snapshots DIR` to save annotated and raw frames twice a second, for debugging

## Limits

- It looks for flag-shaped, coloured rectangles, so a coloured book or poster
  held up in view can also count as a flag.
- Detection is strongest when the flag is held flat towards the camera.
