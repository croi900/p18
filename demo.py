#!/usr/bin/env python3
"""
Demo: start the robot with a forward move (F150) over serial, monitor camera 0
for a human obstacle, stop the robot and beep when something is detected in the
center band closer than ~1.5 m. Also writes shared state to ./obstace (true/false).
"""

from __future__ import annotations

import math
import sys
import time
import subprocess
from pathlib import Path

import cv2
import mediapipe as mp
from serial import Serial, SerialException  # type: ignore

# --- Serial configuration ---
SERIAL_PORTS = ["/dev/ttyACM0", "/dev/ttyUSB0"]
BAUD_RATE = 9600
MOVE_COMMAND = "G1 F80\n"
STOP_COMMAND = "STOP\n"
RESUME_COMMAND = "RESUME\n"

# --- Camera / detection configuration ---
CAM_INDEX = 0
WIDTH = 320
HEIGHT = 240

# Heuristic distance estimate (single camera)
KNOWN_HEIGHT_CM = 170.0  # assume human height
VERTICAL_FOV_DEG = 50.0  # common USB cam FOV
FOCAL_PIX = (HEIGHT / 2) / math.tan(math.radians(VERTICAL_FOV_DEG) / 2)

LEFT_SCALE = 1.25
# Tighten the center band to ~25% of width (37.5% to 62.5%)
BAND_LEFT = 0.375
BAND_RIGHT = 0.625
BAND_INTERSECT_RATIO = 0.25
DISTANCE_THRESHOLD_CM = 150
DEBOUNCE_FRAMES = 5
STATE_FILE = Path("./obstace")

# --- MediaPipe setup ---
mp_pose = mp.solutions.pose
pose = mp_pose.Pose(min_detection_confidence=0.5, min_tracking_confidence=0.5, model_complexity=0)

# Simple continuous alarm controller
class Alarm:
    def __init__(self):
        self._playing = False
        self._proc = None

    def start(self):
        if self._playing:
            return
        for cmd in (
            ["paplay", "/usr/share/sounds/freedesktop/stereo/alarm-clock-elapsed.oga", "--loop"],
            ["aplay", "/usr/share/sounds/alsa/Front_Center.wav"],
        ):
            try:
                self._proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self._playing = True
                return
            except FileNotFoundError:
                continue
        # fallback to terminal bell; repeat via simple flag
        sys.stdout.write("\a")
        sys.stdout.flush()
        self._playing = True

    def stop(self):
        if self._proc is not None:
            self._proc.terminate()
            self._proc = None
        self._playing = False


def beep():
    """Play a short alert; tries system sound first, falls back to terminal bell."""
    for cmd in (
        ["paplay", "/usr/share/sounds/freedesktop/stereo/message.oga"],
        ["aplay", "/usr/share/sounds/alsa/Front_Center.wav"],
    ):
        try:
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
        except FileNotFoundError:
            continue
    sys.stdout.write("\a")
    sys.stdout.flush()


def write_state(value: bool) -> None:
    try:
        STATE_FILE.write_text("true" if value else "false", encoding="utf-8")
    except OSError:
        pass


def preprocess(frame):
    if frame is None:
        return None
    new_w = int(WIDTH * LEFT_SCALE)
    new_h = int(HEIGHT * LEFT_SCALE)
    resized = cv2.resize(frame, (new_w, new_h))
    start_x = (new_w - WIDTH) // 2
    start_y = (new_h - HEIGHT) // 2
    cropped = resized[start_y:start_y + HEIGHT, start_x:start_x + WIDTH]
    return cropped


def get_bbox_from_landmarks(landmarks, w, h):
    x_coords = [lm.x for lm in landmarks]
    y_coords = [lm.y for lm in landmarks]

    min_x = min(x_coords) * w
    max_x = max(x_coords) * w
    min_y = min(y_coords) * h
    max_y = max(y_coords) * h

    padding = 20
    start_x = int(max(0, min_x - padding))
    start_y = int(max(0, min_y - padding))
    end_x = int(min(w, max_x + padding))
    end_y = int(min(h, max_y + padding))

    return (start_x, start_y, end_x - start_x, end_y - start_y)


def open_serial():
    last_exc = None
    for port in SERIAL_PORTS:
        try:
            ser = Serial(port, BAUD_RATE, timeout=1)
            print(f"Connected to {port}")
            time.sleep(2)  # allow Arduino reset
            ser.reset_input_buffer()
            return ser
        except SerialException as exc:
            last_exc = exc
    raise SerialException(f"Could not open any serial port from {SERIAL_PORTS}: {last_exc}")


def main():
    ser = open_serial()

    # Kick off motion
    ser.write(MOVE_COMMAND.encode("utf-8"))
    ser.flush()
    print(f"Sent move: {MOVE_COMMAND.strip()}")

    cap = cv2.VideoCapture(CAM_INDEX)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)

    obstacle_state = False
    debounce_count = 0
    sent_stop = False
    pending_resume = False
    alarm = Alarm()

    print("Monitoring for obstacles... Press 'q' to quit.")

    while True:
        ret, frame_raw = cap.read()
        if not ret:
            print("Camera error.")
            break

        frame = preprocess(frame_raw)
        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        results = pose.process(frame_rgb)

        display_frame = frame.copy()
        obstacle_raw = False
        approx_distance = None
        detection_conf = 0.0

        cx_min, cx_max = int(WIDTH * BAND_LEFT), int(WIDTH * BAND_RIGHT)
        cy_min, cy_max = 0, HEIGHT

        if results.pose_landmarks:
            (x, y, w, h) = get_bbox_from_landmarks(results.pose_landmarks.landmark, WIDTH, HEIGHT)
            cv2.rectangle(display_frame, (x, y), (x + w, y + h), (255, 165, 0), 2)

            bx0, by0, bx1, by1 = x, y, x + w, y + h
            ix0, iy0 = max(bx0, cx_min), max(by0, cy_min)
            ix1, iy1 = min(bx1, cx_max), min(by1, cy_max)
            inter_w = max(0, ix1 - ix0)
            inter_h = max(0, iy1 - iy0)
            inter_area = inter_w * inter_h
            box_area = w * h
            overlap = inter_area / box_area if box_area > 0 else 0
            intersects_robot = inter_area > 0  # any contact with robot footprint band
            in_center = overlap >= BAND_INTERSECT_RATIO

            if h > 0:
                approx_distance = (KNOWN_HEIGHT_CM * FOCAL_PIX) / h
            # Require stronger confidence (use visibility of key landmarks as proxy)
            # Using nose visibility as a simple confidence heuristic
            detection_conf = results.pose_landmarks.landmark[0].visibility if results.pose_landmarks.landmark else 0.0

            if detection_conf >= 0.75:
                # Stop if the detected person intersects the robot footprint band,
                # or if they are well within the center band and close.
                if intersects_robot:
                    obstacle_raw = True
                elif in_center and approx_distance is not None and approx_distance < DISTANCE_THRESHOLD_CM:
                    obstacle_raw = True

            status_text = "OBSTACLE" if obstacle_raw else "clear"
            status_color = (0, 0, 255) if obstacle_raw else (0, 255, 0)
            cv2.putText(display_frame, f"Pose: {status_text}", (x, y - 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, status_color, 2)

            if approx_distance is not None:
                cv2.putText(display_frame, f"~{int(approx_distance)} cm", (x, y - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        if obstacle_raw != obstacle_state:
            debounce_count += 1
            if debounce_count >= DEBOUNCE_FRAMES:
                obstacle_state = obstacle_raw
                debounce_count = 0
        else:
            debounce_count = 0

        write_state(obstacle_state)

        if obstacle_state and not sent_stop:
            try:
                ser.write(STOP_COMMAND.encode("utf-8"))
                ser.flush()
                print("Obstacle detected. Sent STOP.")
            except SerialException as exc:
                print(f"Failed to send STOP: {exc}")
            alarm.start()
            sent_stop = True
            pending_resume = True

        if not obstacle_state and pending_resume:
            try:
                ser.write(RESUME_COMMAND.encode("utf-8"))
                ser.flush()
                # Reissue the move to continue the halted action.
                ser.write(MOVE_COMMAND.encode("utf-8"))
                ser.flush()
                print("Clear. Sent RESUME and reissued move.")
            except SerialException as exc:
                print(f"Failed to send RESUME/move: {exc}")
            alarm.stop()
            pending_resume = False
            sent_stop = False

        cv2.rectangle(display_frame, (cx_min, cy_min), (cx_max, cy_max), (255, 255, 0), 1)
        if obstacle_state:
            cv2.putText(display_frame, "OBSTACLE AHEAD", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        else:
            cv2.putText(display_frame, "CENTER CLEAR", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.imshow("Demo Obstacle Monitor", display_frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    ser.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nExiting.")
