import cv2
import numpy as np
import mediapipe as mp
import math
from pathlib import Path

# --- Configuration ---
CAM_INDEX = 0
WIDTH = 320
HEIGHT = 240

# Distance approximation assumptions (single camera, heuristic):
# - Typical human height ~170 cm.
# - Typical USB cam vertical FOV ~50 degrees.
KNOWN_HEIGHT_CM = 170.0
VERTICAL_FOV_DEG = 50.0
FOCAL_PIX = (HEIGHT / 2) / math.tan(math.radians(VERTICAL_FOV_DEG) / 2)

LEFT_SCALE = 1.25
BAND_LEFT = 0.30  # fraction of width for left bound of center band
BAND_RIGHT = 0.70  # fraction of width for right bound of center band
BAND_INTERSECT_RATIO = 0.25  # fraction of box area that must overlap band to count
DISTANCE_THRESHOLD_CM = 150  # treat as obstacle if closer than this and in band
DEBOUNCE_FRAMES = 5
STATE_FILE = Path("./obstace")

# --- MediaPipe Setup ---
mp_pose = mp.solutions.pose
# model_complexity=0 is the fastest (Lite model), 1 is Medium, 2 is Heavy
pose = mp_pose.Pose(min_detection_confidence=0.5, min_tracking_confidence=0.5, model_complexity=0)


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
    """Converts skeletal landmarks into a bounding box (x, y, w, h)."""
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


def write_state(value: bool) -> None:
    """Write obstacle state to shared file."""
    try:
        STATE_FILE.write_text("true" if value else "false", encoding="utf-8")
    except OSError:
        pass


def main():
    cap = cv2.VideoCapture(CAM_INDEX)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)

    print("Running single-camera obstacle check... Press 'q' to quit.")

    obstacle_state = False
    debounce_count = 0

    while True:
        ret, frame_raw = cap.read()
        if not ret:
            print("Camera Error")
            break

        frame = preprocess(frame_raw)
        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        results = pose.process(frame_rgb)

        display_frame = frame.copy()
        obstacle_raw = False
        approx_distance = None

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
            in_center = overlap >= BAND_INTERSECT_RATIO

            if h > 0:
                approx_distance = (KNOWN_HEIGHT_CM * FOCAL_PIX) / h

            if in_center and approx_distance is not None and approx_distance < DISTANCE_THRESHOLD_CM:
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

        cv2.rectangle(display_frame, (cx_min, cy_min), (cx_max, cy_max), (255, 255, 0), 1)
        if obstacle_state:
            cv2.putText(display_frame, "OBSTACLE AHEAD", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        else:
            cv2.putText(display_frame, "CENTER CLEAR", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.imshow('Single Cam Obstacle', display_frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
