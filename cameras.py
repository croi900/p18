#!/usr/bin/env python3
"""
List USB camera devices and the OpenCV index to use.
Works on Linux by scanning /dev/video* and reading device names from sysfs.
"""

from __future__ import annotations

import glob
import os
import re
from typing import List, Tuple

import cv2


def _video_devices() -> List[Tuple[int, str]]:
    """Return (index, /dev/videoX path) sorted by index."""
    devices = []
    for path in glob.glob("/dev/video*"):
        m = re.match(r"/dev/video(\d+)$", path)
        if not m:
            continue
        devices.append((int(m.group(1)), path))
    devices.sort(key=lambda t: t[0])
    return devices


def _device_name(idx: int) -> str:
    """Read the kernel-reported device name from sysfs, if available."""
    sysfs_path = f"/sys/class/video4linux/video{idx}/name"
    try:
        with open(sysfs_path, "r", encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return "Unknown"


def _probe_opencv(idx: int) -> bool:
    """Check if OpenCV can open the device index."""
    cap = cv2.VideoCapture(idx)
    try:
        return cap.isOpened()
    finally:
        cap.release()


def main() -> None:
    devices = _video_devices()
    if not devices:
        print("No /dev/video* devices found.")
        return

    print(f"Found {len(devices)} video device(s):\n")
    for idx, path in devices:
        name = _device_name(idx)
        usable = _probe_opencv(idx)
        status = "OK" if usable else "Unavailable (cannot open with OpenCV)"
        print(f"Index: {idx:<2}  Device: {path:<12}  Name: {name}  [{status}]")


if __name__ == "__main__":
    main()
