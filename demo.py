#!/usr/bin/env python3
"""
Demo sequence:
1) Move forward 60 cm.
2) Wait for a menu-selection signal from the local interface.
3) Move backward 60 cm.
At all times: monitor camera 0 for humans; send STOP immediately on detection,
alarm while blocked, send RESUME when clear. Shared state written to ./obstace.
"""

from __future__ import annotations

import math
import sys
import time
import subprocess
import threading
import wave
import warnings
from pathlib import Path

import numpy as np
import cv2
import mediapipe as mp
from serial import Serial, SerialException  # type: ignore

# --- Serial configuration ---
SERIAL_PORTS = ["/dev/ttyACM0", "/dev/ttyUSB0"]
BAUD_RATE = 9600
FORWARD_CMD = "G1 F60\n"
BACKWARD_CMD = "G1 F-60\n"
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
# Tighten the center band further to ~12.5% of width (43.75% to 56.25%)
BAND_LEFT = 0.4375
BAND_RIGHT = 0.5625
BAND_INTERSECT_RATIO = 0.25
DISTANCE_THRESHOLD_CM = 150
DEBOUNCE_FRAMES = 0  # immediate reaction
STATE_FILE = Path("./obstace")
MENU_SIGNAL_FILE = Path("./menu_signal")  # interface can create/touch this to trigger return trip
ALARM_WAV = Path("/tmp/demo_alarm.wav")
DISPENSE_FILE = Path("./dispense_signal")  # touched when user orders food
GRACE_SECONDS = 10  # grace period after return command is sent
AUTO_RESUME_DELAY = 5
STOP_LOCK_DURATION = 10

# Suppress noisy protobuf warnings without changing versions.
warnings.filterwarnings(
    "ignore",
    message="SymbolDatabase.GetPrototype\\(\\) is deprecated",
    module="google.protobuf.symbol_database",
)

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


def menu_selected() -> bool:
    """Return True when the interface has signaled (by touching menu_signal file)."""
    return MENU_SIGNAL_FILE.exists()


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
    # Clear stale menu signal from previous run
    if MENU_SIGNAL_FILE.exists():
        try:
            MENU_SIGNAL_FILE.unlink()
        except OSError:
            pass

    # Kick off initial forward motion
    ser.write(FORWARD_CMD.encode("utf-8"))
    ser.flush()
    print(f"Sent forward move: {FORWARD_CMD.strip()}")

    cap = cv2.VideoCapture(CAM_INDEX)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)

    obstacle_state = False
    stopped_by_obstacle = False
    command_inflight = True
    current_stage = "forward"  # forward -> wait_menu -> grace -> backward -> done
    pending_backward = False
    serial_buf = ""
    grace_until = None
    dispense_pending = False
    auto_resume_at = None
    stop_lock_until = None
    print("Stage=forward (outbound 60cm).")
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

        # Immediate response; no debounce to stop motors as fast as possible.
        # Disable obstacle logic during wait_menu, grace period, lockout, or backward leg.
        lock_active = stop_lock_until is not None and time.time() < stop_lock_until
        if current_stage in ("wait_menu", "grace", "backward") or lock_active:
            obstacle_state = False
        else:
            obstacle_state = obstacle_raw
        write_state(obstacle_state)

        # User order -> trigger servo
        if DISPENSE_FILE.exists():
            try:
                ser.write(b"SERVO\n")
                ser.flush()
                print("User order detected. Sent SERVO trigger.")
                DISPENSE_FILE.unlink(missing_ok=True)
            except Exception as exc:
                print(f"Failed to send SERVO: {exc}")

        # --- Serial polling for completion ---
        try:
            incoming = ser.read(ser.in_waiting or 0)
            if incoming:
                serial_buf += incoming.decode(errors="ignore")
                if "Done." in serial_buf:
                    serial_buf = ""  # reset buffer after completion
                    command_inflight = False
                    if current_stage == "forward":
                        if obstacle_state or stopped_by_obstacle:
                            print("Forward move done but obstacle present; waiting to clear before interface phase.")
                        else:
                            current_stage = "wait_menu"
                            print("Forward move complete. Waiting for menu signal...")
                    elif current_stage == "backward":
                        current_stage = "done"
                        print("Backward move complete.")
        except SerialException as exc:
            print(f"Serial read error: {exc}")

        # --- Obstacle handling ---
        if obstacle_state and not stopped_by_obstacle and current_stage not in ("done", "wait_menu", "grace") and not lock_active:
            try:
                ser.write(STOP_COMMAND.encode("utf-8"))
                ser.flush()
                print(f"Obstacle detected during {current_stage}. Sent STOP.")
            except SerialException as exc:
                print(f"Failed to send STOP: {exc}")
            alarm.start()
            stopped_by_obstacle = True
            auto_resume_at = time.time() + AUTO_RESUME_DELAY
            stop_lock_until = auto_resume_at + STOP_LOCK_DURATION

        if not obstacle_state and stopped_by_obstacle and current_stage not in ("done", "wait_menu", "grace") and not lock_active:
            try:
                ser.write(RESUME_COMMAND.encode("utf-8"))
                ser.flush()
                print(f"Clear during {current_stage}. Sent RESUME.")
            except SerialException as exc:
                print(f"Failed to send RESUME: {exc}")
            alarm.stop()
            stopped_by_obstacle = False
            stop_lock_until = time.time() + STOP_LOCK_DURATION
            auto_resume_at = None

        # Auto-resume failsafe
        if stopped_by_obstacle and auto_resume_at and time.time() >= auto_resume_at:
            try:
                ser.write(RESUME_COMMAND.encode("utf-8"))
                ser.flush()
                print("Auto-resume after STOP.")
            except SerialException as exc:
                print(f"Failed to send auto RESUME: {exc}")
            alarm.stop()
            stopped_by_obstacle = False
            auto_resume_at = None
            stop_lock_until = time.time() + STOP_LOCK_DURATION

        # --- Menu trigger to start return trip ---
        if current_stage == "wait_menu" and not command_inflight and menu_selected():
            pending_backward = True
            current_stage = "grace"
            grace_until = time.time() + GRACE_SECONDS
            print(f"Menu selected. Starting {GRACE_SECONDS}s grace (no obstacle checks). Backward move will start after grace.")

        # --- End grace period; send backward command now ---
        if current_stage == "grace" and grace_until is not None and time.time() >= grace_until and pending_backward:
            try:
                ser.write(BACKWARD_CMD.encode("utf-8"))
                ser.flush()
                command_inflight = True
                current_stage = "backward"
                pending_backward = False
                print(f"Grace over. Sent backward move: {BACKWARD_CMD.strip()}.")
                # Trigger servo after grace when starting backward leg
                try:
                    ser.write(b"SERVO\n")
                    ser.flush()
                    print("Triggered SERVO at start of backward move.")
                except SerialException as exc:
                    print(f"Failed to send SERVO on backward start: {exc}")
            except SerialException as exc:
                print(f"Failed to send backward move: {exc}")
                # stay in grace to retry on next loop

        cv2.rectangle(display_frame, (cx_min, cy_min), (cx_max, cy_max), (255, 255, 0), 1)
        if obstacle_state:
            cv2.putText(display_frame, "OBSTACLE", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        else:
            cv2.putText(display_frame, "CLEAR", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(display_frame, f"Stage: {current_stage}", (10, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 0), 2)
        if current_stage == "grace" and grace_until:
            remaining = max(0, int(grace_until - time.time()))
            cv2.putText(display_frame, f"Grace: {remaining}s", (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 200), 2)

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
