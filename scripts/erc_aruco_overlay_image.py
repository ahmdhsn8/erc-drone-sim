#!/usr/bin/env python3
"""
erc_aruco_overlay_image.py
--------------------------
Detect ArUco IDs 101/102 in a saved camera screenshot and draw bounding boxes.
This is useful for documentation when you capture the Gazebo /camera Image Display.

Example:
  python3 erc_aruco_overlay_image.py input.png --output output_detected.png
"""

from pathlib import Path
import argparse


def main():
    parser = argparse.ArgumentParser(description="Draw ArUco marker bounding boxes on a saved image")
    parser.add_argument("image")
    parser.add_argument("--output", default=None)
    args = parser.parse_args()

    try:
        import cv2
    except ImportError:
        raise SystemExit("Install OpenCV first: pip3 install opencv-contrib-python")

    image_path = Path(args.image).expanduser()
    img = cv2.imread(str(image_path))
    if img is None:
        raise SystemExit(f"Could not read image: {image_path}")

    aruco = cv2.aruco
    aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)
    try:
        params = aruco.DetectorParameters()
        detector = aruco.ArucoDetector(aruco_dict, params)
        corners, ids, rejected = detector.detectMarkers(img)
    except AttributeError:
        params = aruco.DetectorParameters_create()
        corners, ids, rejected = aruco.detectMarkers(img, aruco_dict, parameters=params)

    if ids is not None and len(ids):
        aruco.drawDetectedMarkers(img, corners, ids)
        for marker_id in ids.flatten().tolist():
            print(f"detected ArUco ID: {marker_id}")
    else:
        print("No ArUco markers detected. Try a closer/lower-altitude camera shot or brighter lighting.")

    out = Path(args.output).expanduser() if args.output else image_path.with_name(image_path.stem + "_aruco_detected.png")
    cv2.imwrite(str(out), img)
    print(f"saved: {out}")


if __name__ == "__main__":
    main()
