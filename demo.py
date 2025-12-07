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
import threading
import wave
from pathlib import Path

import numpy as np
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
ALARM_WAV = Path("/tmp/demo_alarm.wav")

# --- MediaPipe setup ---
mp_pose = mp.solutions.pose
pose = mp_pose.Pose(min_detection_confidence=0.5, min_tracking_confidence=0.5, model_complexity=0)

def ensure_alarm_wav():
    """Create a simple generated alarm tone wav if not present."""
    if ALARM_WAV.exists():
        return
    rate = 16000
    duration = 0.4
    freq = 1000
    t = np.linspace(0, duration, int(rate * duration), endpoint=False)
    samples = (0.5 * np.sign(np.sin(2 * np.pi * freq * t)) * 32767).astype(np.int16)
    with wave.open(str(ALARM_WAV), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(rate)
        wf.writeframes(samples.tobytes())


# Simple continuous alarm controller (loops the generated tone)
class Alarm:
    def __init__(self, wav_path: Path):
        self._wav_path = wav_path
        self._playing = False
        self._thread = None

    def _loop(self):
        while self._playing:
            try:
                subprocess.run(["aplay", "-q", str(self._wav_path)],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except FileNotFoundError:
                sys.stdout.write("\a")
                sys.stdout.flush()
                time.sleep(0.5)

    def start(self):
        if self._playing:
            return
        self._playing = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        if not self._playing:
            return
        self._playing = False
        if self._thread is not None:
            self._thread.join(timeout=0.1)
            self._thread = None


def beep():
    """Play a single generated alert tone."""
    ensure_alarm_wav()
    try:
        subprocess.Popen(["aplay", "-q", str(ALARM_WAV)],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except FileNotFoundError:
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
    ensure_alarm_wav()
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
    alarm = Alarm(ALARM_WAV)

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
            landmarks = results.pose_landmarks.landmark
            (x, y, w, h) = get_bbox_from_landmarks(landmarks, WIDTH, HEIGHT)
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
            key_idxs = [0, 11, 12, 23, 24]  # nose, shoulders, hips
            vis = [landmarks[i].visibility for i in key_idxs if i < len(landmarks)]
            detection_conf = max(vis) if vis else 0.0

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
            cv2.putText(display_frame, "OBSTACLE", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        else:
            cv2.putText(display_frame, "CLEAR", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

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
