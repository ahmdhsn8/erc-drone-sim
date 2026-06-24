#!/usr/bin/env python3
"""
generate_aruco_textures_fixed.py
--------------------------------
Generate real OpenCV ArUco marker textures for Gazebo/PX4 documentation worlds.

Default output:
  ./textures/aruco_101.png
  ./textures/aruco_102.png
  ./textures/landing_target_101.png
  ./textures/landing_target_102.png

Typical use inside WSL2:
  python3 generate_aruco_textures_fixed.py --copy-to-px4
"""

from pathlib import Path
import argparse
import shutil
import sys


def _get_aruco_dict(cv2):
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("Your OpenCV build does not include cv2.aruco. Install opencv-contrib-python.")
    try:
        return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    except AttributeError:
        return cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_250)


def _draw_marker(cv2, aruco_dict, marker_id: int, size_px: int):
    try:
        return cv2.aruco.generateImageMarker(aruco_dict, marker_id, size_px)
    except AttributeError:
        img = __import__("numpy").zeros((size_px, size_px), dtype="uint8")
        cv2.aruco.drawMarker(aruco_dict, marker_id, size_px, img, 1)
        return img


def generate_markers(output_dir: Path, size_px: int = 700, border_px: int = 70) -> Path:
    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        raise SystemExit("Install dependencies first: pip3 install opencv-contrib-python numpy") from exc

    output_dir.mkdir(parents=True, exist_ok=True)
    aruco_dict = _get_aruco_dict(cv2)

    ring_colours_bgr = {
        101: (255, 90, 0),    # blue-ish in BGR
        102: (0, 140, 255),   # orange in BGR
    }

    for marker_id in (101, 102):
        marker = _draw_marker(cv2, aruco_dict, marker_id, size_px)
        cv2.imwrite(str(output_dir / f"aruco_{marker_id}.png"), marker)

        padded = np.full((size_px + 2 * border_px, size_px + 2 * border_px), 255, dtype=np.uint8)
        padded[border_px:border_px + size_px, border_px:border_px + size_px] = marker
        colour = cv2.cvtColor(padded, cv2.COLOR_GRAY2BGR)
        cv2.rectangle(colour, (8, 8), (colour.shape[1] - 9, colour.shape[0] - 9), ring_colours_bgr[marker_id], 12)
        cv2.imwrite(str(output_dir / f"landing_target_{marker_id}.png"), colour)
        print(f"generated marker {marker_id}: {output_dir / f'landing_target_{marker_id}.png'}")

    return output_dir


def copy_to_px4(output_dir: Path, px4_root: Path) -> Path:
    target = px4_root / "Tools" / "simulation" / "gz" / "worlds" / "media" / "textures"
    target.mkdir(parents=True, exist_ok=True)
    for png in output_dir.glob("*.png"):
        shutil.copy2(png, target / png.name)
    print(f"copied textures to: {target}")
    return target


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate ArUco textures for ERC Gazebo world")
    parser.add_argument("--output-dir", default=str(Path(__file__).resolve().parent / "textures"), help="Folder to write PNGs")
    parser.add_argument("--copy-to-px4", action="store_true", help="Also copy PNGs to ~/PX4-Autopilot/Tools/simulation/gz/worlds/media/textures")
    parser.add_argument("--px4-root", default=str(Path.home() / "PX4-Autopilot"), help="PX4-Autopilot root path")
    args = parser.parse_args()

    out = generate_markers(Path(args.output_dir).expanduser())
    if args.copy_to_px4:
        copy_to_px4(out, Path(args.px4_root).expanduser())

    print("\nSDF texture paths expected by erc_cage_improved.sdf:")
    print("  media/textures/landing_target_101.png")
    print("  media/textures/landing_target_102.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
