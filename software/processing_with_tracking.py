import math
import queue
import threading
import time
import traceback
import urllib.request
from pathlib import Path

import cv2
import numpy as np
import mediapipe as mp
import paho.mqtt.client as mqtt
from mediapipe.tasks import python
from mediapipe.tasks.python import vision
from rfdetr import RFDETR
if __package__:
    from .gimbal_kinematics import GimbalKinematics
else:
    from gimbal_kinematics import GimbalKinematics


# Model paths and detection settings
BASE_DIR = Path(__file__).resolve().parent
MODEL_PATH = BASE_DIR / 'Arnavrfdetr_2.pth'
HAND_MODEL_PATH = BASE_DIR / 'hand_landmarker.task'

PERSON_CLASS_ID = 0
DETECTION_THRESHOLD = 0.25
ROI_W = ROI_H = 385
MAX_OCCLUSION_S = 1.2
FULL_FRAME_AFTER_S = 0.35
MAX_VELOCITY_SAMPLE_GAP_S = 0.25
REACQUIRE_RADIUS_PX = 100

# Set these to the FOV of the camera stream used for detection.
CAMERA_HORIZONTAL_FOV_DEG = 90.0  # Example value. Replace with your camera's FOV.
CAMERA_VERTICAL_FOV_DEG = 45.0  # Infer from square pixels unless measured.
kinematics = GimbalKinematics(CAMERA_HORIZONTAL_FOV_DEG, CAMERA_VERTICAL_FOV_DEG)


# MQTT settings for sending target coordinates to the gimbal
BROKER = 'broker.emqx.io'
PORT = 1883
TOPIC = 'gimbal/commands'

# Load RF-DETR once instead of reloading it for every frame
model = RFDETR.from_checkpoint(str(MODEL_PATH))
SETTLE_WINDOW_S = 0.150
MAX_FRAME_AGE_S = 0.30
CORRECTION_GAIN = 0.5
YAW_DEADBAND_DEG = 5.0
PITCH_DEADBAND_DEG = 2.0
MAX_STEP_DEG = 5.0


# Open-loop response assumptions. Adjust from measured camera motion.
COMMAND_START_DELAY_S = 0.010
COMMAND_TRAVEL_S = 0.140


class CommandHistory:
    def __init__(self):
        self.commands = []

    def record(self, sent_at, yaw, pitch):
        self.commands.append((sent_at, yaw, pitch))

    def displacement(self, start, end):
        # Only the fraction executed between the two captures matters.
        def fraction(t, sent):
            return min(1.0, max(0.0, (t - sent - COMMAND_START_DELAY_S) / COMMAND_TRAVEL_S))

        delta = np.zeros(2)
        for sent, yaw, pitch in self.commands:
            weight = fraction(end, sent) - fraction(start, sent)
            delta += np.array((yaw, pitch)) * weight
        return delta

    def prune(self, now):
        cutoff = now - MAX_OCCLUSION_S - COMMAND_START_DELAY_S - COMMAND_TRAVEL_S
        self.commands = [cmd for cmd in self.commands if cmd[0] >= cutoff]


def send_kin(client, center, width, height, captured_at, settle_until, history):
    if captured_at <= settle_until or time.monotonic() - captured_at > MAX_FRAME_AGE_S:
        return settle_until
    if not client.is_connected():
        return settle_until

    # def adjustment(error):
    #     if abs(error) <= DEADBAND_DEG:
    #         print(f'[PROCESSING] Gimbal error {error:.3f}° within deadband. No command sent.')
    #         return 0.0
    #     return max(-MAX_STEP_DEG, min(MAX_STEP_DEG, CORRECTION_GAIN * error))

    # yaw, pitch = map(adjustment, kinematics.angles_for_pixel(center, width, height))
    yaw, pitch = kinematics.angles_for_pixel(center, width, height)
    if yaw or pitch:
        # yaw = max(-MAX_STEP_DEG, min(MAX_STEP_DEG, CORRECTION_GAIN * yaw))
        # pitch = max(-MAX_STEP_DEG, min(MAX_STEP_DEG, CORRECTION_GAIN * pitch))
        if abs(yaw) >= YAW_DEADBAND_DEG and abs(pitch) >= PITCH_DEADBAND_DEG:
            payload = f'{yaw:.3f},{pitch:.3f}'
            print(f'[PROCESSING] Sending gimbal command: {payload}')
            result = client.publish(TOPIC, payload, qos=0, retain=False)
            if result.rc == mqtt.MQTT_ERR_SUCCESS:
                sent_at = time.monotonic()
                history.record(sent_at, round(yaw, 3), round(pitch, 3))
                return sent_at + SETTLE_WINDOW_S
        elif abs(yaw) >= YAW_DEADBAND_DEG:
            payload = f'{yaw:.3f},0.000'
            print(f'[PROCESSING] Sending gimbal command: {payload}')
            result = client.publish(TOPIC, payload, qos=0, retain=False)
            print(f"[PROCESSING] Gimbal error pitch={pitch:.3f}° exceeds deadband. No command sent.")
            if result.rc == mqtt.MQTT_ERR_SUCCESS:
                sent_at = time.monotonic()
                history.record(sent_at, round(yaw, 3), 0.0)
                return sent_at + SETTLE_WINDOW_S
        elif abs(pitch) >= PITCH_DEADBAND_DEG:
            payload = f'0.000,{pitch:.3f}'
            print(f'[PROCESSING] Sending gimbal command: {payload}')
            result = client.publish(TOPIC, payload, qos=0, retain=False)
            print(f"[PROCESSING] Gimbal error yaw={yaw:.3f}° exceeds deadband. No command sent.")
            if result.rc == mqtt.MQTT_ERR_SUCCESS:
                sent_at = time.monotonic()
                history.record(sent_at, 0.0, round(pitch, 3))
                return sent_at + SETTLE_WINDOW_S
        else:
            print(f'[PROCESSING] Gimbal error yaw={yaw:.3f}°, pitch={pitch:.3f}° exceeds deadband. No command sent.')
    return settle_until


def is_open_raised_hand(lm):
    # Check that all four fingers are extended upward
    fingers = ((5, 6, 7, 8), (9, 10, 11, 12),
               (13, 14, 15, 16), (17, 18, 19, 20))
    extended = all(lm[t].y < lm[d].y < lm[p].y < lm[m].y
                   for m, p, d, t in fingers)

    # Check that the thumb is extended away from the palm
    thumb = math.dist((lm[4].x, lm[4].y), (lm[17].x, lm[17].y)) > \
            math.dist((lm[2].x, lm[2].y), (lm[17].x, lm[17].y))
    return extended and thumb


def get_palm_center(lm, width, height):
    # Average the wrist and finger base positions to find the palm center
    points = (0, 5, 9, 13, 17)
    return (int(sum(lm[i].x for i in points) * width / 5),
            int(sum(lm[i].y for i in points) * height / 5))


def download_hand_model():
    # Only download the MediaPipe model if it isn't already saved
    if not HAND_MODEL_PATH.exists():
        urllib.request.urlretrieve(
            'https://storage.googleapis.com/mediapipe-models/'
            'hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task',
            str(HAND_MODEL_PATH)
        )


def make_roi(box, width, height):
    # Center a fixed 385x385 ROI around the tracked person
    x1, y1, x2, y2 = box

    # Keep the ROI inside the camera frame
    x = int(max(0, min((x1 + x2) / 2 - ROI_W / 2, width - ROI_W)))
    y = int(max(0, min((y1 + y2) / 2 - ROI_H / 2, height - ROI_H)))
    return x, y, ROI_W, ROI_H


def draw_detections(frame, detections, detected_box=None):
    # The worker draws on RGB frames, so these colors are in RGB order.
    target_coords = None if detected_box is None else tuple(detected_box)
    for box, conf in zip(detections.xyxy, detections.confidence):
        x1, y1, x2, y2 = map(int, box)
        if tuple(box) == target_coords:
            yellow = (255, 255, 0)
            cv2.rectangle(frame, (x1, y1), (x2, y2), yellow, 3)
            cv2.circle(frame, box_center(box), 7, (255, 0, 0), -1)
            cv2.putText(frame, 'TARGET LOCKED', (x1, max(y1 - 30, 20)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, yellow, 2)


def box_center(box):
    x1, y1, x2, y2 = box
    # return (float(x1 + x2) / 2, float(y1 + y2) / 2)
    h = y2 - y1
    return round((float(x1 + x2) / 2)), round(-h*0.25 + float(y1 + y2) / 2)


class TargetMotion:
    def __init__(self):
        self.last_box = None
        self.last_seen_at = None
        self.velocity = None
        self.last_roi = None

        self.pending = None

    def observe(self, box, captured_at, history, width, height, recovered=False):
        angle = np.array(kinematics.angles_for_pixel(box_center(box), width, height))
        dt = 0 if self.last_seen_at is None else captured_at - self.last_seen_at
        if not recovered and 0 < dt <= MAX_VELOCITY_SAMPLE_GAP_S:
            turn = history.displacement(self.last_seen_at, captured_at)
            sample = (angle - self.angle + turn) / dt
            self.velocity = sample if self.velocity is None else .6*self.velocity + .4*sample
        else:
            self.velocity = None
        self.angle = angle
        self.last_box = tuple(map(float, box))
        self.last_seen_at = captured_at
        self.pending = None

    def predict(self, captured_at, history, width, height):
        # Local yaw/pitch approximation for small relative corrections.
        angle = self.angle - history.displacement(self.last_seen_at, captured_at)

        if self.velocity is not None:
            angle += self.velocity * (captured_at - self.last_seen_at)

        if np.max(np.abs(angle)) >= 85:
            return None
        
        yaw, pitch = np.radians(angle)
        fx = width / (2 * kinematics.horizontal_half_fov_tan)
        ty = kinematics.vertical_half_fov_tan
        fy = fx if ty is None else height / (2 * ty)

        x = width/2 + fx * math.tan(yaw)
        y = height/2 - fy * math.tan(pitch) / math.cos(yaw)

        dx, dy = np.subtract((x,y), box_center(self.last_box))

        return np.array(self.last_box) + (dx,dy,dx,dy)

    def predict_roi(self, captured_at, history, width, height):
        # elapsed = captured_at - self.last_seen_at
        # vx, vy = self.velocity or (0.0, 0.0)
        # dx, dy = vx * elapsed, vy * elapsed
        # x1, y1, x2, y2 = self.last_roi
        # return x1 + dx, y1 + dy, x2 + dx, y2 + dy
        # Local yaw/pitch approximation for small relative corrections.
        angle = self.angle - history.displacement(self.last_seen_at, captured_at)

        if self.velocity is not None:
            angle += self.velocity * (captured_at - self.last_seen_at)

        if np.max(np.abs(angle)) >= 85:
            return None
        
        yaw, pitch = np.radians(angle)
        fx = width / (2 * kinematics.horizontal_half_fov_tan)
        ty = kinematics.vertical_half_fov_tan
        fy = fx if ty is None else height / (2 * ty)

        x = width/2 + fx * math.tan(yaw)
        y = height/2 - fy * math.tan(pitch) / math.cos(yaw)

        dx, dy = np.subtract((x,y), box_center(self.last_roi))

        return np.array(self.last_roi) + (dx,dy,dx,dy)

    def select(self, boxes, anchor, radius, confirm=False):
        candidates = []
        for box in boxes:
            distance = math.dist(box_center(box), box_center(anchor))
            if distance > radius:
                continue
            ratio = (box[3]-box[1]) / (anchor[3]-anchor[1])
            if not .65 <= ratio <= 1.55:
                continue
            candidates.append((distance, box))
        candidates.sort(key=lambda pair: pair[0])
        if not candidates or (len(candidates)>1 and candidates[1][0]-candidates[0][0]<15):
            self.pending = None
            return None
        box = candidates[0][1]
        center = box_center(box)
        previous = self.pending
        self.pending = center
        if confirm and (previous is None or math.dist(previous, center)>35):
            return None
        return box


def open_hand_landmarker():
    download_hand_model()
    return vision.HandLandmarker.create_from_options(
        vision.HandLandmarkerOptions(
            base_options=python.BaseOptions(model_asset_path=str(HAND_MODEL_PATH)),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=2,
            min_hand_detection_confidence=0.5,
            min_hand_presence_confidence=0.5,
            min_tracking_confidence=0.5,
        )
    )


def threadTarget(global_state):
    motion = None
    recovering = False
    history = CommandHistory()
    hands = None
    last_timestamp = -1
    settle_until = -math.inf
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.connect_async(BROKER, PORT, keepalive=60)
    client.loop_start()

    try:        
        while global_state.running or not global_state.input_stack.empty():
            try:
                packet = global_state.input_stack.get(timeout=0.1)
                global_state.input_stack.task_done()
            except queue.Empty:
                continue

            try:
                while True:
                    candidate = global_state.input_stack.get_nowait()
                    if candidate[0] > packet[0]:
                        packet = candidate
                    global_state.input_stack.task_done()
            except queue.Empty:
                pass

            if len(packet) == 3:
                frame_number, captured_at, frame = packet
            else:
                frame_number, frame = packet
                captured_at = time.monotonic()

            height, width = frame.shape[:2]
            elapsed = 0.0 if motion is None else captured_at - motion.last_seen_at

            history.prune(captured_at)
            expired = motion is not None and elapsed >= MAX_OCCLUSION_S
            # predicted_box = (motion.predict(captured_at, history, width, height)
            #                  if motion is not None and recovering and not expired else None)

            # predicted_box = (motion.predict(captured_at, history, width, height)
            #                  if motion is not None and not expired else None)


            input_frame = frame
            rx = ry = 0
            roi = None
            can_crop = width >= ROI_W and height >= ROI_H
            if motion is not None and elapsed < FULL_FRAME_AFTER_S and can_crop:
                # Visible tracking anchors the crop to the previous raw detection.
                # crop_box = predicted_box if recovering else motion.last_box
                # crop_box = predicted_box if motion is not None else motion.last_box

                # crop_box = (motion.predict_roi(captured_at, history, width, height)
                #              if motion is not None and not expired else None)
                crop_box = motion.last_box
                if crop_box is not None:
                    motion.last_roi = make_roi(crop_box, width, height)
                    rx, ry, rw, rh = motion.last_roi
                    input_frame = frame[ry:ry + rh, rx:rx + rw]

            detections = model.predict(input_frame, threshold=DETECTION_THRESHOLD)
            detections = detections[detections.class_id == PERSON_CLASS_ID]
            if rx or ry:
                detections.xyxy[:, [0, 2]] += rx
                detections.xyxy[:, [1, 3]] += ry

            detected_box = None
            was_recovering = recovering
            if motion is not None:
                # if recovering or expired:
                if expired:
                    # anchor = motion.last_box if predicted_box is None else predicted_box
                    anchor = motion.last_box
                    turn = history.displacement(motion.last_seen_at, captured_at)
                    radius = 100 if expired else min(75, 40 + 20*elapsed + 4*np.linalg.norm(turn))
                    detected_box = motion.select(detections.xyxy, anchor, radius, confirm=True)
                else:
                    detected_box = motion.select(detections.xyxy, motion.last_box,
                                                 REACQUIRE_RADIUS_PX)
                # recovering = detected_box is None
            else:
                if hands is None:
                    hands = open_hand_landmarker()

                timestamp = max(int(captured_at * 1000), last_timestamp + 1)
                last_timestamp = timestamp
                result = hands.detect_for_video(
                    mp.Image(image_format=mp.ImageFormat.SRGB, data=frame),
                    timestamp,
                )
                for landmarks in result.hand_landmarks:
                    if not is_open_raised_hand(landmarks):
                        continue

                    px, py = get_palm_center(landmarks, width, height)
                    containing = [
                        box for box in detections.xyxy
                        if box[2] > box[0] and box[3] > box[1]
                        and box[0] <= px <= box[2] and box[1] <= py <= box[3]
                    ]
                    if len(containing) == 1:
                        detected_box = containing[0]
                        motion = TargetMotion()
                        hands.close()
                        hands = None
                        print('[PROCESSING] Target locked. MediaPipe stopped.')
                        break

            if detected_box is not None:
                motion.observe(detected_box, captured_at, history, width, height, recovered=was_recovering)
                center = box_center(detected_box)
                global_state.center_point = center
                if len(packet) == 3:
                    settle_until = send_kin(client, center, width, height, captured_at, settle_until, history)
                if can_crop:
                    motion.last_roi = make_roi(detected_box, width, height)
            else:
                global_state.center_point = None

            # if detected_box is None and motion is not None:
            #     if predicted_box is None and not was_recovering and not expired:
            #         predicted_box = motion.predict(captured_at, history, width, height)
            #     if predicted_box is not None:
            #         x1, y1, x2, y2 = map(round, predicted_box)
            #         cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 0, 255), 2)
            #         cv2.circle(frame, box_center(predicted_box), 5, (255, 0, 0), -1)
            #         cv2.putText(frame, 'PREDICTED', (max(0, x1), max(15, y1 - 8)),
            #                     cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
            # else:

            draw_detections(frame, detections, detected_box)

            if motion is not None:
                if motion.last_roi is not None:
                    x, y, rw, rh = motion.last_roi
                    cv2.rectangle(frame, (x, y), (x + rw - 1, y + rh - 1), (0, 0, 255), 1)

            global_state.output_stack.put((frame_number, frame))

    except Exception:
        # Report errors and stop the processing loop
        print('[PROCESSING] Thread crashed:')
        traceback.print_exc()
        global_state.running = False

    finally:
        client.disconnect()
        client.loop_stop()
        # Release MediaPipe resources and clear the shared target center
        if hands is not None:
            hands.close()
        global_state.center_point = None
        print('[PROCESSING] Thread exited.')


def start_process_thread(global_state):
    # Run processing separately from camera capture and display
    thread = threading.Thread(target=threadTarget, args=(global_state,), daemon=False)
    thread.start()
    return thread
