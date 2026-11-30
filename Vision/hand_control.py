"""
WallBot hand-gesture driver  (works with wallbot_6dc_sides.ino)

How it fits together
  - Run this script on a laptop connected to the "WallBot" Wi-Fi. No internet is needed while it runs.
  - It connects to the robot as a second WebSocket client:  ws://192.168.4.1/ws
  - On the web page: press ARM, then VISION. The robot tells this script "V,1" and the camera takes over the wheels.
  - While VISION is on, this script sends   H,<left>,<right>   ~20 times a second (side speeds, 0..255).
  - If the packets stop for 300 ms the ESP stops the wheels by itself.
  - Safety gate: after VISION turns on, show a closed fist (or no hand) for about 0.2 s before the robot can move.

Gestures (the camera image is mirrored, like a mirror: lean your hand toward YOUR right = TURN RIGHT)
  Closed fist / no hand / anything unclear ......... STOP
  Open hand, upright ............................... MOVE FORWARD
  Open hand, leaning right ......................... TURN RIGHT  (left side drives, right side stops)
  Open hand, leaning left .......................... TURN LEFT   (right side drives, left side stops)
  Works with the left or right hand, palm or back of the hand.

Install once:   pip install opencv-python mediapipe websocket-client
Put hand_landmarker.task in the same folder as this script.   Press  q  in the video window to quit.
"""
import math
import os
import sys
import threading
import time

# ------------------------------- settings -------------------------------
ESP_URL      = "ws://192.168.4.1/ws"
CAMERA_INDEX = 0
MODEL_PATH   = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hand_landmarker.task")

FORWARD_SPEED = 255     # side speed when driving (0..255). The ESP caps it at VISION_MAX_SPEED (160)
INNER_SPEED   = 0       # speed of the inside side during a turn: 0 = stopped, negative = pivot turn

TURN_ON_DEG   = 25.0    # lean more than this to start a turn
TURN_OFF_DEG  = 15.0    # ...and lean less than this to stop turning (hysteresis, avoids flicker)
MIN_HAND_PX   = 40      # wrist-to-knuckle length below this = hand pointing at the camera -> STOP
EXTEND_RATIO  = 1.10    # finger counts as extended if the tip is this much farther from the wrist than its middle joint
CONFIRM_FRAMES = 3      # a NEW command must be seen this many frames in a row (STOP is immediate)
GATE_STOP_FRAMES = 6    # after VISION turns on, show a fist (or no hand) for this many frames before the robot may move
SEND_HZ       = 20

# MediaPipe landmark numbers
WRIST, MIDDLE_MCP = 0, 9
FINGER_TIPS = [8, 12, 16, 20]
FINGER_PIPS = [6, 10, 14, 18]

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20), (0, 17),
]


# ------------------------------- gesture logic (no camera needed) -------------------------------
def _px(lm, w, h):
    """Normalised landmark -> pixel coordinates (angles must be measured in pixels, not 0..1 units)."""
    return lm.x * w, lm.y * h


def hand_tilt(landmarks, w, h):
    """Lean of the hand from vertical, in degrees: 0 = upright, + = leaning right on screen, - = left.
    Uses wrist -> middle-finger knuckle, which points 'up the hand' no matter which hand it is
    or whether you show the palm or the back."""
    wx, wy = _px(landmarks[WRIST], w, h)
    mx, my = _px(landmarks[MIDDLE_MCP], w, h)
    dx, dy = mx - wx, wy - my                      # dy > 0 when the knuckle is above the wrist
    return math.degrees(math.atan2(dx, dy)), math.hypot(dx, dy)


def count_extended(landmarks, w, h):
    """Number of extended fingers (not thumb). Orientation independent: compares distances to the wrist."""
    wrist = _px(landmarks[WRIST], w, h)
    n = 0
    for tip, pip in zip(FINGER_TIPS, FINGER_PIPS):
        d_tip = math.dist(_px(landmarks[tip], w, h), wrist)
        d_pip = math.dist(_px(landmarks[pip], w, h), wrist)
        if d_tip > d_pip * EXTEND_RATIO:
            n += 1
    return n


def tilt_to_command(angle, prev):
    if angle > TURN_ON_DEG or (prev == "TURN RIGHT" and angle > TURN_OFF_DEG):
        return "TURN RIGHT"
    if angle < -TURN_ON_DEG or (prev == "TURN LEFT" and angle < -TURN_OFF_DEG):
        return "TURN LEFT"
    return "MOVE FORWARD"


def classify_hand(landmarks, w, h, prev="STOP"):
    """Returns (gesture name, command, tilt angle or None)."""
    extended = count_extended(landmarks, w, h)
    if extended == 0:
        return "CLOSED FIST", "STOP", None
    if extended == 4:
        angle, length = hand_tilt(landmarks, w, h)
        if length < MIN_HAND_PX:
            return "HAND TOO SMALL / POINTING AT CAMERA", "STOP", angle
        return "OPEN HAND", tilt_to_command(angle, prev), angle
    return "UNKNOWN", "STOP", None


def command_to_sides(cmd):
    """Command -> (left side speed, right side speed)."""
    if cmd == "MOVE FORWARD":
        return FORWARD_SPEED, FORWARD_SPEED
    if cmd == "TURN LEFT":                          # left side slow/stopped, right side drives -> robot turns left
        return INNER_SPEED, FORWARD_SPEED
    if cmd == "TURN RIGHT":                         # right side slow/stopped, left side drives -> robot turns right
        return FORWARD_SPEED, INNER_SPEED
    return 0, 0


class CommandFilter:
    """STOP happens at once. Any other new command must be seen CONFIRM_FRAMES times in a row."""
    def __init__(self, confirm=CONFIRM_FRAMES):
        self.confirm, self.current, self.pending, self.count = confirm, "STOP", None, 0

    def update(self, raw):
        if raw == "STOP":
            self.current, self.pending, self.count = "STOP", None, 0
        elif raw == self.current:
            self.pending, self.count = None, 0
        else:
            self.count = self.count + 1 if raw == self.pending else 1
            self.pending = raw
            if self.count >= self.confirm:
                self.current, self.pending, self.count = raw, None, 0
        return self.current


class VisionGate:
    """When the camera takes over (V,1), the wheels stay stopped until a real STOP (fist / no hand) has been seen
    for GATE_STOP_FRAMES frames in a row, so the robot never lurches because your hand happened to be open."""
    def __init__(self, stop_frames=GATE_STOP_FRAMES):
        self.stop_frames = stop_frames
        self.active_before, self.waiting_for_stop, self.stop_count = False, True, 0

    def sides(self, vision_on, cmd, raw_cmd):
        """cmd = filtered command, raw_cmd = this frame's unfiltered command.
        Returns (left, right) to send, or None when vision is off (send nothing)."""
        if vision_on and not self.active_before:
            self.waiting_for_stop, self.stop_count = True, 0
        self.active_before = vision_on
        if not vision_on:
            return None
        if self.waiting_for_stop:
            self.stop_count = self.stop_count + 1 if raw_cmd == "STOP" else 0
            if self.stop_count >= self.stop_frames:
                self.waiting_for_stop = False
            return 0, 0
        return command_to_sides(cmd)


# ------------------------------- robot link -------------------------------
class RobotLink:
    """WebSocket client with automatic reconnect. Tracks the robot's vision on/off state (V,1 / V,0)."""
    def __init__(self, url):
        import websocket                              # pip install websocket-client
        self._websocket = websocket
        self.url, self.ws = url, None
        self.connected, self.vision_on, self._closing = False, False, False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self._closing:
            self.ws = self._websocket.WebSocketApp(
                self.url,
                on_open=self._on_open, on_message=self._on_message,
                on_close=self._on_close, on_error=lambda ws, e: None)
            self.ws.run_forever()
            self.connected, self.vision_on = False, False
            if not self._closing:
                time.sleep(1.0)

    def _on_open(self, ws):
        self.connected = True

    def _on_close(self, ws, *args):
        self.connected, self.vision_on = False, False

    def _on_message(self, ws, message):
        if isinstance(message, str) and message.startswith("V,"):
            self.vision_on = message.strip().endswith("1")

    def send(self, text):
        if self.connected and self.ws is not None:
            try:
                self.ws.send(text)
            except Exception:
                pass

    def close(self):
        self._closing = True
        try:
            if self.ws is not None:
                self.ws.close()
        except Exception:
            pass


# ------------------------------- camera loop -------------------------------
def draw_hand_landmarks(cv2, frame, landmarks):
    h, w, _ = frame.shape
    pts = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], (0, 255, 0), 2)
    for x, y in pts:
        cv2.circle(frame, (x, y), 4, (0, 0, 255), -1)


def main():
    import cv2
    import mediapipe as mp
    from mediapipe.tasks import python as mp_python
    from mediapipe.tasks.python import vision

    if not os.path.exists(MODEL_PATH):
        sys.exit(f"hand_landmarker.task not found. Put it next to this script:\n  {MODEL_PATH}")

    backend = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY
    camera = cv2.VideoCapture(CAMERA_INDEX, backend)
    if not camera.isOpened():
        sys.exit("Could not open the camera (try CAMERA_INDEX = 1)")

    detector = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=MODEL_PATH),
        num_hands=1,
        min_hand_detection_confidence=0.7,
        min_hand_presence_confidence=0.7,
        min_tracking_confidence=0.7))

    link = RobotLink(ESP_URL)
    cmd_filter, gate = CommandFilter(), VisionGate()
    sent_text, last_send, last_ping, last_cmd = "-", 0.0, 0.0, "STOP"

    try:
        while True:
            ok, frame = camera.read()
            if not ok:
                print("Could not read camera")
                break

            frame = cv2.flip(frame, 1)                       # mirror view: lean toward YOUR right = right
            h, w = frame.shape[:2]
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            result = detector.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb))

            gesture, raw_cmd, angle = "NO HAND", "STOP", None
            if result.hand_landmarks:
                lms = result.hand_landmarks[0]
                draw_hand_landmarks(cv2, frame, lms)
                gesture, raw_cmd, angle = classify_hand(lms, w, h, prev=last_cmd)

            cmd = cmd_filter.update(raw_cmd)
            last_cmd = cmd

            now = time.time()
            sides = gate.sides(link.vision_on, cmd, raw_cmd)
            if sides is not None and now - last_send >= 1.0 / SEND_HZ:
                last_send = now
                sent_text = f"H,{sides[0]},{sides[1]}"
                link.send(sent_text)
            if now - last_ping >= 1.0:                       # keep-alive, like the web page does
                last_ping = now
                link.send("P,0")

            lines = [
                (f"Gesture: {gesture}", (0, 255, 0)),
                (f"Command: {cmd}", (0, 255, 0)),
                ("Angle: " + (f"{angle:.1f}" if angle is not None else "-"), (255, 255, 0)),
                ("ESP: " + ("connected" if link.connected else "NOT connected"),
                 (0, 255, 0) if link.connected else (0, 0, 255)),
                ("VISION: " + ("ON" if link.vision_on else "OFF (press ARM, then VISION on the page)"),
                 (0, 255, 0) if link.vision_on else (0, 165, 255)),
                (("Show a FIST (or no hand) to start" if (link.vision_on and gate.waiting_for_stop)
                  else f"Sending: {sent_text if link.vision_on else '-'}"), (255, 255, 0)),
            ]
            for i, (text, color) in enumerate(lines):
                cv2.putText(frame, text, (20, 35 + 32 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

            cv2.imshow("Robot Hand Control", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        for _ in range(3):                                   # make sure the wheels are told to stop
            link.send("H,0,0")
            time.sleep(0.03)
        link.close()
        camera.release()
        detector.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()