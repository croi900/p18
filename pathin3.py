import cv2
import numpy as np
import mediapipe as mp

# --- Configuration ---
LEFT_CAM_INDEX = 0
RIGHT_CAM_INDEX = 1

WIDTH = 320
HEIGHT = 240
BASELINE = 9.5  # cm
FOCAL_LENGTH = 715  # Reference
LEFT_SCALE = 1.25
MIN_ROI_SIZE = 20
BAND_LEFT = 0.30  # fraction of width for left bound of center band
BAND_RIGHT = 0.70  # fraction of width for right bound of center band
BAND_INTERSECT_RATIO = 0.25  # fraction of box area that must overlap band to count
DEBOUNCE_FRAMES = 5

# --- MediaPipe Setup ---
mp_pose = mp.solutions.pose
# model_complexity=0 is the fastest (Lite model), 1 is Medium, 2 is Heavy
pose = mp_pose.Pose(min_detection_confidence=0.5, min_tracking_confidence=0.5, model_complexity=0)

def preprocess_left(frame):
    if frame is None: return None
    new_w = int(WIDTH * LEFT_SCALE)
    new_h = int(HEIGHT * LEFT_SCALE)
    resized = cv2.resize(frame, (new_w, new_h))
    start_x = (new_w - WIDTH) // 2
    start_y = (new_h - HEIGHT) // 2
    cropped = resized[start_y:start_y+HEIGHT, start_x:start_x+WIDTH]
    return cropped

def preprocess_right(frame):
    if frame is None: return None
    return cv2.rotate(frame, cv2.ROTATE_180)

def get_bbox_from_landmarks(landmarks, w, h):
    """
    Converts skeletal landmarks into a bounding box (x, y, w, h).
    """
    x_coords = [lm.x for lm in landmarks]
    y_coords = [lm.y for lm in landmarks]
    
    # Get min/max
    min_x = min(x_coords) * w
    max_x = max(x_coords) * w
    min_y = min(y_coords) * h
    max_y = max(y_coords) * h
    
    # Add some padding so the box isn't too tight
    padding = 20
    start_x = int(max(0, min_x - padding))
    start_y = int(max(0, min_y - padding))
    end_x = int(min(w, max_x + padding))
    end_y = int(min(h, max_y + padding))
    
    return (start_x, start_y, end_x - start_x, end_y - start_y)

def main():
    cap_left = cv2.VideoCapture(LEFT_CAM_INDEX)
    cap_right = cv2.VideoCapture(RIGHT_CAM_INDEX)

    for cap in [cap_left, cap_right]:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)

    # Stereo Matcher (Low disparities for speed/small ROIs)
    stereo = cv2.StereoBM_create(numDisparities=16, blockSize=15)

    print("Running MediaPipe Pose + Stereo Depth... Press 'q' to quit.")

    obstacle_state = False
    debounce_count = 0

    while True:
        ret_l, frame_left_raw = cap_left.read()
        ret_r, frame_right_raw = cap_right.read()

        if not ret_l or not ret_r:
            print("Camera Error")
            break

        # Preprocessing
        frame_left = preprocess_left(frame_left_raw)
        frame_right = preprocess_right(frame_right_raw)

        # MediaPipe requires RGB
        frame_rgb = cv2.cvtColor(frame_left, cv2.COLOR_BGR2RGB)
        
        # --- 1. Detect Human (Pose) ---
        # This inference is fast on Pi 4 with complexity=0
        results = pose.process(frame_rgb)

        display_frame = frame_left.copy()
        obstacle_raw = False

        # Define center band (full height, configurable width)
        cx_min, cx_max = int(WIDTH * BAND_LEFT), int(WIDTH * BAND_RIGHT)
        cy_min, cy_max = 0, HEIGHT

        if results.pose_landmarks:
            # --- 2. Calculate Bounding Box ---
            # We convert the skeleton points into a square box for stereo matching
            (x, y, w, h) = get_bbox_from_landmarks(results.pose_landmarks.landmark, WIDTH, HEIGHT)
            
            # Draw the box
            cv2.rectangle(display_frame, (x, y), (x+w, y+h), (255, 165, 0), 2)

            # Intersection-over-area with center band
            bx0, by0, bx1, by1 = x, y, x + w, y + h
            ix0, iy0 = max(bx0, cx_min), max(by0, cy_min)
            ix1, iy1 = min(bx1, cx_max), min(by1, cy_max)
            inter_w = max(0, ix1 - ix0)
            inter_h = max(0, iy1 - iy0)
            inter_area = inter_w * inter_h
            box_area = w * h
            overlap = inter_area / box_area if box_area > 0 else 0
            in_center = overlap >= BAND_INTERSECT_RATIO
            obstacle_raw = obstacle_raw or in_center

            # --- 3. (Optional) Run Stereo ONLY in a small patch for rough depth ---
            if w > MIN_ROI_SIZE and h > MIN_ROI_SIZE:
                gray_left = cv2.cvtColor(frame_left, cv2.COLOR_BGR2GRAY)
                gray_right = cv2.cvtColor(frame_right, cv2.COLOR_BGR2GRAY)

                patch = max(MIN_ROI_SIZE, min(w, h) // 3)
                patch = min(patch, w, h)

                roi_l = gray_left[y:y+patch, x:x+patch]
                roi_r = gray_right[y:y+patch, x:x+patch]

                # Stereo Calculation
                roi_disp = stereo.compute(roi_l, roi_r).astype(np.float32) / 16.0
                valid_pixels = roi_disp[roi_disp > 0]

                if valid_pixels.size > 0:
                    avg_disp = np.median(valid_pixels)
                    if avg_disp > 0.5:
                        distance = (FOCAL_LENGTH * BASELINE) / avg_disp
                        
                        # Display Text
                        cv2.putText(display_frame, f"Dist: {int(distance)} cm", (x, y - 10),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

            # Label for center band status
            status_text = "OBSTACLE" if in_center else "clear"
            status_color = (0, 0, 255) if in_center else (0, 255, 0)
            cv2.putText(display_frame, f"Pose: {status_text}", (x, y - 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, status_color, 2)

        # Debounce obstacle flag
        if obstacle_raw != obstacle_state:
            debounce_count += 1
            if debounce_count >= DEBOUNCE_FRAMES:
                obstacle_state = obstacle_raw
                debounce_count = 0
        else:
            debounce_count = 0

        # Overlay center band and global status
        cv2.rectangle(display_frame, (cx_min, cy_min), (cx_max, cy_max), (255, 255, 0), 1)
        if obstacle_state:
            cv2.putText(display_frame, "OBSTACLE AHEAD", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        else:
            cv2.putText(display_frame, "CENTER CLEAR", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.imshow('MediaPipe Stereo Tracker', display_frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap_left.release()
    cap_right.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
