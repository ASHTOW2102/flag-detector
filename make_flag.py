"""
Creates a simple test flag image (flag_red.png etc.) you can open on your
phone or print, then hold up to the webcam.

Run:  python make_flag.py           (makes red, green, blue, yellow flags)
"""
import cv2
import numpy as np

BGR = {"red": (0, 0, 230), "green": (0, 200, 0), "blue": (230, 80, 0), "yellow": (0, 230, 255)}

for name, col in BGR.items():
    img = np.full((600, 800, 3), 255, np.uint8)
    cv2.rectangle(img, (100, 50), (115, 560), (60, 60, 60), -1)  # pole
    cv2.rectangle(img, (115, 60), (600, 340), col, -1)            # flag cloth
    cv2.putText(img, "TEAM A", (230, 220), cv2.FONT_HERSHEY_SIMPLEX, 2.2, (255, 255, 255), 5)
    cv2.imwrite(f"flag_{name}.png", img)
    print(f"saved flag_{name}.png")
