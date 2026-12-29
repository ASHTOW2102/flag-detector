"""Top-down simulated robot. It only moves the way the ESP32 tells it to.

The arena matches the webcam picture: hold the flag top left and it stands top
left in the arena. Each frame the simulator tells the ESP32 what the robot "sees"
(flag or home to its left / ahead / right) and carries out the ESP32's reply.
"""
import math
import time

import cv2
import numpy as np

SPEED = 0.30              # arena widths per second
TURN_RATE = 110           # degrees per second
AHEAD_DEG = 14            # target counts as straight ahead within this angle
REACH = 0.07              # close enough to grab / deliver (arena widths)
HOME = (0.5, 0.88)        # fractions of the arena width / height
START_HEADING = -90.0     # degrees, -90 = up the screen


class RobotSim:
    def __init__(self, w, h):
        self.w, self.h = w, h
        self.home = (HOME[0] * w, HOME[1] * h)
        self.x, self.y = self.home
        self.heading = START_HEADING
        self.phase = "seek"           # seek -> home -> done -> seek
        self.score = 0
        self.flag = None
        self.path = []
        self.wheels = [0.0, 0.0]      # rolled distance, animates the tyres
        self.last_step = time.time()

    def _look(self, target, left, ahead, right, reached):
        dx, dy = target[0] - self.x, target[1] - self.y
        if math.hypot(dx, dy) < REACH * self.w:
            return reached
        err = (math.degrees(math.atan2(dy, dx)) - self.heading + 180) % 360 - 180
        return ahead if abs(err) <= AHEAD_DEG else left if err < 0 else right

    def sense(self, flag):
        """flag = (x, y) in the picture or None. Returns the letters for the ESP32."""
        self.flag = flag
        if self.phase == "done" and flag is None:
            self.phase = "seek"       # flag was taken away, ready for the next one
        if self.phase == "seek":
            return ("0" if flag is None else self._look(flag, "L", "C", "R", "G")) + "x"
        seen = "0" if flag is None else "C"     # keeps the controller vibrating
        return seen + ("H" if self.phase == "done" else self._look(self.home, "<", "^", ">", "H"))

    def step(self, drive):
        """Carry out the ESP32's command ('' = no ESP32, so stand still)."""
        now = time.time()
        dt, self.last_step = min(now - self.last_step, 0.1), now
        if "grab" in drive and self.phase == "seek" and self.flag is not None:
            self.phase = "home"
        elif "delivered" in drive and self.phase == "home":
            self.phase = "done"
            self.score += 1
            self.path.clear()
        turn = -1 if "turn left" in drive else 1 if "turn right" in drive else 0
        move = 1 if "forward" in drive else -1 if "backward" in drive else 0
        self.heading = (self.heading + turn * TURN_RATE * dt) % 360
        dist = move * SPEED * self.w * dt
        margin = 0.04 * self.w
        self.x = min(max(self.x + dist * math.cos(math.radians(self.heading)), margin), self.w - margin)
        self.y = min(max(self.y + dist * math.sin(math.radians(self.heading)), margin), self.h - margin)
        self.wheels[0] += dist + turn * 60 * dt
        self.wheels[1] += dist - turn * 60 * dt
        if move and (not self.path or math.dist(self.path[-1], (self.x, self.y)) > 6):
            self.path = (self.path + [(self.x, self.y)])[-300:]

    def _flag_icon(self, img, x, y, s, colour):
        x, y, s = int(x), int(y), int(s)
        cv2.line(img, (x, y), (x, y - 2 * s), (240, 240, 240), 2, cv2.LINE_AA)
        pts = np.array([(x, y - 2 * s), (x + int(1.5 * s), y - int(1.5 * s)), (x, y - s)])
        cv2.fillPoly(img, [pts], colour, cv2.LINE_AA)

    def draw(self, drive):
        w, h, u = self.w, self.h, self.w / 640
        img = np.full((h, w, 3), (52, 70, 48), np.uint8)
        for g in range(0, max(w, h), int(40 * u)):
            cv2.line(img, (g, 0), (g, h), (60, 80, 56), 1)
            cv2.line(img, (0, g), (w, g), (60, 80, 56), 1)
        hx, hy = map(int, self.home)
        cv2.circle(img, (hx, hy), int(REACH * w), (200, 150, 60), 2, cv2.LINE_AA)
        cv2.putText(img, "HOME", (hx + int(50 * u), hy + int(8 * u)), cv2.FONT_HERSHEY_SIMPLEX, 0.55 * u, (230, 190, 110), 1, cv2.LINE_AA)
        if len(self.path) > 1:
            cv2.polylines(img, [np.array(self.path, np.int32)], False, (150, 170, 140), 2, cv2.LINE_AA)
        if self.flag is not None and self.phase == "seek":
            cv2.circle(img, (int(self.flag[0]), int(self.flag[1])), int(REACH * w), (90, 90, 230), 1, cv2.LINE_AA)
            self._flag_icon(img, *self.flag, 16 * u, (60, 60, 240))

        a = math.radians(self.heading)
        def body(points):                 # robot coordinates: x forward, y to its right
            return np.array([(self.x + u * (px * math.cos(a) - py * math.sin(a)),
                              self.y + u * (px * math.sin(a) + py * math.cos(a))) for px, py in points], np.int32)
        for side, roll in zip((-1, 1), self.wheels):
            cv2.fillPoly(img, [body([(-15, side * 15), (15, side * 15), (15, side * 23), (-15, side * 23)])], (20, 20, 20), cv2.LINE_AA)
            for k in range(3):            # moving treads
                t = (k * 10 + roll / u) % 30 - 15
                p, q = body([(t, side * 15), (t, side * 23)])
                cv2.line(img, tuple(map(int, p)), tuple(map(int, q)), (130, 130, 130), 2)
        cv2.fillPoly(img, [body([(-20, -14), (18, -14), (24, 0), (18, 14), (-20, 14)])], (230, 160, 40), cv2.LINE_AA)
        cv2.circle(img, tuple(map(int, body([(14, 0)])[0])), int(4 * u), (255, 255, 255), -1, cv2.LINE_AA)
        if self.phase == "home":
            self._flag_icon(img, self.x, self.y, 14 * u, (60, 60, 240))

        status = {"seek": "Chasing the flag" if self.flag is not None else "Waiting for a flag",
                  "home": "Got it! Bringing it home",
                  "done": "Delivered! Hide the flag, then show it again"}[self.phase]
        cv2.putText(img, status, (int(15 * u), int(30 * u)), cv2.FONT_HERSHEY_SIMPLEX, 0.65 * u, (255, 255, 255), 2, cv2.LINE_AA)
        text, colour = (f"ESP32: {drive}", (120, 255, 120)) if drive else ("ESP32 not connected", (80, 80, 255))
        cv2.putText(img, text, (int(15 * u), int(56 * u)), cv2.FONT_HERSHEY_SIMPLEX, 0.55 * u, colour, 1, cv2.LINE_AA)
        cv2.putText(img, f"Flags: {self.score}", (int(530 * u), int(30 * u)), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * u, (255, 255, 255), 2, cv2.LINE_AA)
        return img
