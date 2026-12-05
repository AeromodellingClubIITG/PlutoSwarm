#!/usr/bin/env python3
"""
Generate the ArUco marker textures that are mounted on top of the simulated Pluto drones.

Each PNG is a square plate: a white quiet zone around the marker (OpenCV's black-bordered ArUco square).
Default: DICT_4X4_50, marker 5 cm on a 6 cm plate (0.5 cm white margin per side) -> marker = 5/6 of the
image side. Marker ID n is used for drone pluto_n (ids 1..10 generated).

  python3 generate_aruco_textures.py [--dict DICT_4X4_50] [--ids 1-10] [--marker-cm 5] [--plate-cm 6]
"""
import argparse
import os

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "models", "aruco_markers", "materials", "textures")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dict", default="DICT_4X4_50")
    ap.add_argument("--ids", default="1-10")
    ap.add_argument("--marker-cm", type=float, default=5.0)
    ap.add_argument("--plate-cm", type=float, default=6.0)
    ap.add_argument("--px", type=int, default=600, help="image side in pixels")
    a = ap.parse_args()
    lo, hi = (int(v) for v in a.ids.split("-"))
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, a.dict))
    marker_px = int(round(a.px * a.marker_cm / a.plate_cm))
    margin = (a.px - marker_px) // 2
    os.makedirs(OUT, exist_ok=True)
    for i in range(lo, hi + 1):
        m = cv2.aruco.drawMarker(d, i, marker_px)            # OpenCV 4.6 API
        img = cv2.copyMakeBorder(m, margin, a.px - marker_px - margin, margin, a.px - marker_px - margin,
                                 cv2.BORDER_CONSTANT, value=255)
        path = os.path.join(OUT, f"{a.dict.lower()}_id{i}.png")
        cv2.imwrite(path, cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
        print(path)


if __name__ == "__main__":
    main()
