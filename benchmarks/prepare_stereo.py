"""Prepare a real photographic stereo pair for C++ visual-odometry testing."""

from pathlib import Path

import cv2
from skimage.data import stereo_motorcycle


def main():
    left, right, _ = stereo_motorcycle()
    output = Path("benchmark_images")
    output.mkdir(exist_ok=True)

    cv2.imwrite(
        str(output / "frame_000.png"),
        cv2.cvtColor(left, cv2.COLOR_RGB2BGR),
    )
    cv2.imwrite(
        str(output / "frame_001.png"),
        cv2.cvtColor(right, cv2.COLOR_RGB2BGR),
    )

    print("Saved 2 real stereo photographs to benchmark_images/")


if __name__ == "__main__":
    main()
